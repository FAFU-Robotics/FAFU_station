"""Web process client for the motion TCP (127.0.0.1).

Commands are JSON lines. Pose telemetry is 88-byte binary frames; a fat JSON
snapshot still arrives about 20 Hz for HUD fields. Stream arm/teach commands
are coalesced latest-wins. Keyboard cart deltas are summed so a slow USB tick
cannot drop the motion that already happened.
"""

from __future__ import annotations

import json
import logging
import socket
import threading
import time
from typing import Any

from robot_station.telem import overlay_telem, take_motion_frames
from robot_station.feedback_view import received_snapshot
from robot_station.connection import MAX_MESSAGE_BYTES, compatible_control, emergency_message, is_stream, loopback, rejected
from robot_station.control_data import number, vector
from robot_station.control_json import loads

logger = logging.getLogger("station.bridge")

_CART_FLUSH_MAX_M = 0.025
_CART_FLUSH_MAX_DEG = 10.0


def coalesce_stream(prev: dict[str, Any] | None, msg: dict[str, Any]) -> dict[str, Any]:
    """Latest-wins for arm/teach; sum keyboard cart increments."""
    out = dict(msg)
    if msg.get("t") != "cart":
        return out
    if prev and any(prev.get(k) != msg.get(k) for k in ("cid", "session", "t")):
        prev = None
    for key, cap in (("dxyz", _CART_FLUSH_MAX_M), ("drpy", _CART_FLUSH_MAX_DEG)):
        old = vector((prev or {}).get(key, [0]*3), 3, key)
        cur = vector(msg.get(key, [0]*3), 3, key)
        out[key] = [max(-cap, min(cap, number(a+b, key))) for a, b in zip(old, cur)]
    return out


def _matches_ack(packet, expected):
    operation, request_id, action = expected
    return (packet.get("t") == "ack" and packet.get("op") == operation
            and type(packet.get("ok")) is bool and type(packet.get("req")) is int
            and type(packet.get("request_id")) is type(request_id) and packet.get("request_id") == request_id
            and (operation != "workbench" or packet.get("action") == action)
            and (operation != "e" or packet["ok"] is False or packet.get("accepted") is True))


class MotionIdentityError(RuntimeError):
    """对端可达但协议、代码或本次启动配置不一致。"""


class MotionClient:
    def __init__(self, host: str, port: int, *, boot_rev: str | None = None,
                 motion_config_rev: str | None = None) -> None:
        if not loopback(host):
            raise ValueError("运动服务仅支持本机回环地址")
        self.host = host
        self.port = int(port)
        self._boot_rev = boot_rev
        self._config_rev = motion_config_rev
        if motion_config_rev is not None and not boot_rev:
            raise ValueError("运动配置校验还需指定启动代码版本")
        self._sock: socket.socket | None = None
        self._lock = threading.Lock()
        self._send_lock = threading.Lock()
        self._opening = threading.Lock()
        self._closing = threading.Lock()
        self._snap: dict[str, Any] = {}
        self._ready: dict[str, Any] = {}
        self._stop = threading.Event()
        self._rx: threading.Thread | None = None
        self._tx: threading.Thread | None = None
        self._pending: dict[int, tuple[threading.Event, dict | None, tuple]] = {}
        self._req = 0
        self._snap_cv = threading.Condition()
        self._snap_seq = 0
        self._stream_lock = threading.Lock()
        self._stream_latest = {}
        self._stream_tokens = {}
        self._generation = 0
        self._clients = set()
        self._stream_ev = threading.Event()
        self.connected = False

    def _verify_ready(self, sock) -> dict:
        """先验证站控身份，再登记窗口。只消费首行，保留同包中的首个姿态帧。"""
        payload = bytearray()
        deadline = time.monotonic() + 1.5
        while not self._stop.is_set() and time.monotonic() < deadline and len(payload) < 2048:
            part = sock.recv(1)
            if not part:
                raise ConnectionError("运动进程在握手期间断开")
            if part == b"\n":
                break
            payload.extend(part)
        else:
            raise MotionIdentityError("运动握手超时、已取消或应答过长")
        try:
            ready = loads(payload)
        except (ValueError, RecursionError) as exc:
            raise MotionIdentityError("无法解析运动握手") from exc
        if not isinstance(ready, dict) or ready.get("t") != "ready" or not compatible_control(ready):
            raise MotionIdentityError("运动进程未确认当前控制协议")
        config = ready.get("motion_config_rev")
        if (ready.get("boot_rev") != self._boot_rev or not isinstance(config, str)
                or len(config) != 64 or any(c not in "0123456789abcdef" for c in config)
                or (self._config_rev is not None and config != self._config_rev)):
            raise MotionIdentityError("运动进程的启动版本、设备配置或许可与当前站控不符")
        return ready

    def _open_socket(self) -> None:
        with self._lock:
            generation = self._generation
            if self._stop.is_set() or self._sock is not None:
                raise ConnectionError("连接已关闭或被替换")
        sock = socket.socket(socket.AF_INET6 if ":" in self.host else socket.AF_INET, socket.SOCK_STREAM)
        try:
            sock.settimeout(1.0)
            sock.connect((self.host, self.port))
            sock.settimeout(0.5)
            try:
                sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            except OSError:
                pass
            ready = self._verify_ready(sock) if self._boot_rev is not None else None
            # 连接未正式发布前只同步客户端集合，不重发任何旧动作。
            # 增删和最终发布共用短锁，不能在 drop 之后重新登记旧客户端。
            sent = set()
            with self._send_lock:
                while True:
                    with self._lock:
                        if self._stop.is_set() or generation != self._generation or self._sock is not None:
                            raise ConnectionError("连接期间已经关闭或重新连接")
                        current = set(self._clients)
                        if sent == current:
                            if ready is not None:
                                # 手动 --web-only 可以首次使用已有运动配置，此后仍只认同一配置。
                                self._ready = ready
                                self._config_rev = ready["motion_config_rev"]
                            self._sock = sock
                            self._generation += 1
                            self.connected = True
                            return
                    for cid in sent - current:
                        sock.sendall(self._encoded({"t": "drop", "cid": cid}))
                    for cid in current - sent:
                        sock.sendall(self._encoded({"t": "add", "cid": cid}))
                    sent = current
        except Exception:
            sock.close()
            raise

    def connect(self, timeout_s: float = 8.0, *, cancel: threading.Event | None = None) -> None:
        if self._closing.locked() or not self._opening.acquire(blocking=False):
            raise ConnectionError("已有一个运动连接正在建立")
        try:
            self._connect(timeout_s, cancel)
        finally:
            self._opening.release()

    def _connect(self, timeout_s: float, cancel: threading.Event | None) -> None:
        deadline = time.monotonic() + timeout_s
        last_err: Exception | None = None
        with self._lock:
            if self._closing.locked() or (cancel is not None and cancel.is_set()):
                raise ConnectionError("已取消运动连接")
            if self.connected:
                return
            if any(th and th.is_alive() for th in (self._rx, self._tx)):
                raise ConnectionError("旧的运动连接线程未结束")
            self._stop.clear()
        while not self._stop.is_set() and time.monotonic() < deadline:
            try:
                self._open_socket()
                with self._lock:
                    if self._stop.is_set() or not self.connected:
                        raise ConnectionError("运动连接已关闭")
                    self._rx = threading.Thread(target=self._read_loop, name="motion-rx", daemon=True)
                    self._tx = threading.Thread(target=self._stream_loop, name="motion-tx", daemon=True)
                    self._rx.start()
                    self._tx.start()
                logger.info("已连运动进程 %s:%s", self.host, self.port)
                return
            except OSError as exc:
                last_err = exc
                self._stop.wait(0.15)
        raise ConnectionError(f"连不上运动进程 {self.host}:{self.port}: {last_err}")

    def close(self) -> None:
        with self._closing:
            self._close()

    def _close(self) -> None:
        with self._lock:
            self._stop.set()
        self._stream_ev.set()
        with self._snap_cv:
            self._snap_cv.notify_all()
        sock = self._disconnected()
        if sock is not None:
            try:
                sock.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
            try:
                sock.close()
            except OSError:
                pass
        for worker in (self._rx, self._tx):
            if worker and worker.is_alive() and worker is not threading.current_thread():
                worker.join(timeout=1.5)
        if any(worker and worker.is_alive() for worker in (self._rx, self._tx)):
            raise RuntimeError("运动连接线程尚未退出")
        self._rx = self._tx = None

    def supports_control(self) -> bool:
        # 首帧状态可能迟于握手。若握手和状态都已收到，两者都必须匹配当前协议。
        with self._lock:
            ready = self._ready
            with self._snap_cv:
                capabilities = self._snap.get("capabilities")
            return ((bool(ready) or capabilities is not None)
                    and (not ready or compatible_control(ready))
                    and (capabilities is None or compatible_control(capabilities)))

    def latest(self) -> dict[str, Any]:
        with self._snap_cv:
            data = dict(self._snap)
        return received_snapshot(data, time.time())

    def wait_snap(self, last_seq: int, timeout_s: float = 0.25) -> tuple[int, dict[str, Any]]:
        deadline = time.monotonic() + max(0.0, float(timeout_s))
        with self._snap_cv:
            while self._snap_seq == last_seq and not self._stop.is_set():
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    break
                self._snap_cv.wait(remaining)
            seq = self._snap_seq
            data = dict(self._snap)
        return seq, received_snapshot(data, time.time())

    def backend(self) -> str:
        with self._snap_cv:
            snap = dict(self._snap)
        with self._lock:
            ready = dict(self._ready)
        return str((snap.get("arm") or {}).get("backend") or ready.get("arm") or "?")

    @staticmethod
    def _encoded(msg):
        payload = (json.dumps(msg, ensure_ascii=False, separators=(",", ":"), allow_nan=False) + "\n").encode("utf-8")
        if len(payload) > MAX_MESSAGE_BYTES:
            raise ValueError("命令超出 TCP 长度上限")
        return payload

    def _disconnected(self, expected=None):
        with self._lock:
            sock = self._sock
            if expected is not None and sock is not expected:
                return None
            self._sock = None
            self.connected = False
            self._generation += 1
            self._ready = {}
            for event, _, _ in self._pending.values():
                event.set()
            self._pending.clear()
            self._publish({"arm": {"online": False, "enabled": False, "command_enabled": False},
                           "connection": {"status": "error", "session": "", "error": "运动进程连接已断开"}})
            with self._stream_lock:
                self._stream_latest.clear()
                self._stream_tokens.clear()
        return sock

    def emergency_stop(self, reason="operator"):
        """单独的本机短连接，不等普通发送锁或正在等待的 RPC。只确认运动进程收到。"""
        with self._stream_lock:
            self._stream_latest.clear()
            self._stream_tokens.clear()
        msg = {"t": "e", "reason": str(reason)[:128], "req": 1}
        try:
            with socket.create_connection((self.host, self.port), timeout=.5) as urgent:
                urgent.sendall(self._encoded(msg))
                buf = b""
                deadline = time.monotonic() + 1.
                while time.monotonic() < deadline:
                    data = urgent.recv(16384)
                    if not data:
                        break
                    buf, events = take_motion_frames(buf + data)
                    for kind, response in events:
                        if (kind == "json" and _matches_ack(response, ("e", None, None))
                                and response["req"] == 1):
                            return response
        except (OSError, ValueError, RecursionError):
            logger.warning("急停专用连接或应答无效，尝试现有连接")
        return self.call({"t": "e", "reason": reason}, timeout_s=.5, _urgent=True)

    def send(self, msg: dict[str, Any]) -> bool:
        """仅表示进入发送通道，动作仍需运动进程和设备分别确认。"""
        if emergency_message(msg):
            return bool(self.emergency_stop(msg.get("reason", "operator")).get("ok"))
        cid = msg.get("cid")
        kind = msg.get("t")
        with self._lock:
            if kind == "add":
                self._clients.add(cid)
            elif kind == "drop":
                self._clients.discard(cid)
            generation = self._generation
            if not self.connected:
                return False
        if is_stream(msg):
            key = (cid, msg.get("session"), kind)
            with self._stream_lock:
                previous = self._stream_latest.get(key)
                if previous is None and len(self._stream_latest) >= 128:
                    return False
                now = time.monotonic()
                if previous and (previous[0] != generation or now - previous[1] >= .25):
                    previous = None
                data = coalesce_stream(previous[2] if previous else None, msg)
                token = self._stream_tokens.setdefault(cid, object())
                # 累积增量的首个输入不能被后续帧续期。
                received = previous[1] if previous and kind == "cart" else now
                self._stream_latest[key] = (generation, received, data, token)
                self._stream_ev.set()
            return True
        if kind not in ("touch", "rtt", "add"):
            self._discard_stream(cid)
        return self._send_now(msg, generation)

    def _discard_stream(self, cid):
        with self._stream_lock:
            self._stream_latest = {k: v for k, v in self._stream_latest.items() if k[0] != cid}
            self._stream_tokens.pop(cid, None)

    def _send_now(self, msg, generation=None, *, stream=None):
        data = self._encoded(msg)
        with self._send_lock:
            if stream is not None:
                # 队列已取走的批次仍可在编码或等锁时被撤销。与 park 的发送按此锁排序。
                token, when = stream
                with self._stream_lock:
                    if self._stream_tokens.get(msg.get("cid")) is not token or time.monotonic() - when >= .25:
                        return False
            with self._lock:
                sock = self._sock
                if generation is not None and self._generation != generation:
                    return False
            if sock is None:
                return False
            try:
                sock.sendall(data)
                return True
            except OSError:
                with self._lock:
                    if self._sock is sock:
                        self.connected = False
                try:
                    sock.shutdown(socket.SHUT_RDWR)
                except OSError:
                    pass
                return False

    def _stream_loop(self) -> None:
        while not self._stop.is_set():
            self._stream_ev.wait(.008)
            if self._stop.is_set():
                return
            with self._stream_lock:
                batch = self._stream_latest
                self._stream_latest = {}
                self._stream_ev.clear()
            for generation, when, data, token in batch.values():
                if time.monotonic() - when < .25:
                    try:
                        self._send_now(data, generation, stream=(token, when))
                    except (ValueError, TypeError):
                        logger.warning("拒绝非法跟随数据")

    def call(self, msg: dict[str, Any], timeout_s: float = 1.0, *, _urgent=False) -> dict[str, Any]:
        if not _urgent and emergency_message(msg):
            return self.emergency_stop(msg.get("reason", "operator"))
        if msg.get("t") not in ("touch", "rtt"):
            self._discard_stream(msg.get("cid"))
        ev = threading.Event()
        with self._lock:
            if not self.connected:
                return rejected(msg, "运动进程未连接")
            self._req += 1
            req = self._req
            generation = self._generation
            self._pending[req] = (ev, None, (msg.get("t"), msg.get("request_id"), msg.get("action")))
        try:
            if not self._send_now({**msg, "req": req}, generation):
                return rejected(msg, "发送失败或运动连接已变化")
            if not ev.wait(timeout_s):
                return rejected(msg, "运动进程无应答，操作状态未知")
            with self._lock:
                pair = self._pending.get(req)
                if generation != self._generation or not pair or pair[1] is None:
                    return rejected(msg, "运动进程已断开，操作状态未知")
                return pair[1]
        finally:
            with self._lock:
                self._pending.pop(req, None)

    def _publish(self, data, *, pose=False):
        # 唤醒编号属于网页进程，同一设备序号的二进制姿态和完整状态都要唤醒订阅者。
        with self._snap_cv:
            self._snap = overlay_telem(self._snap, data) if pose else data
            self._snap_seq += 1
            self._snap_cv.notify_all()

    def _apply_telem(self, pose: dict[str, Any], expected=None) -> None:
        with self._lock:
            if expected is not None and (self._stop.is_set() or self._sock is not expected):
                return
            self._publish(pose, pose=True)

    def _apply_json(self, msg: dict[str, Any], expected=None) -> None:
        kind = msg.get("t")
        with self._lock:
            if expected is not None and (self._stop.is_set() or self._sock is not expected):
                return
            if kind == "snap":
                data = msg.get("d")
                if not isinstance(data, dict):
                    raise ValueError("运动进程返回空快照")
                self._publish(data)
            elif kind == "ready":
                if self._boot_rev is not None:
                    raise ValueError("运动进程重复握手，连接身份已失效")
                self._ready = msg
            elif kind == "ack":
                req = msg.get("req")
                pair = self._pending.get(req) if type(req) is int else None
                if pair is not None and pair[1] is None and _matches_ack(msg, pair[2]):
                    self._pending[req] = (pair[0], msg, pair[2])
                    pair[0].set()

    def _read_loop(self) -> None:
        while not self._stop.is_set():
            sock = self._sock
            if sock is None:
                try:
                    self._open_socket()
                    logger.info("已重连运动进程 %s:%s", self.host, self.port)
                except MotionIdentityError as exc:
                    logger.warning("拒绝重连 %s", exc)
                    self._stop.wait(2.0)
                    continue
                except OSError:
                    self._stop.wait(0.4)
                    continue
                sock = self._sock
                if sock is None:
                    self._stop.wait(0.4)
                    continue
            try:
                buf = b""
                while not self._stop.is_set():
                    try:
                        chunk = sock.recv(16384)
                    except socket.timeout:
                        continue
                    except OSError:
                        break
                    if not chunk:
                        break
                    buf += chunk
                    buf, events = take_motion_frames(buf)
                    if len(buf) > MAX_MESSAGE_BYTES or self._sock is not sock:
                        break
                    for kind, payload in events:
                        if kind == "telem":
                            self._apply_telem(payload, sock)
                        else:
                            self._apply_json(payload, sock)
            except (ValueError, TypeError, OverflowError, RecursionError, KeyError, IndexError):
                logger.warning("运动进程返回了无效状态，连接已撤销", exc_info=True)
            old = self._disconnected(expected=sock)
            if old is not None:
                try:
                    old.close()
                except OSError:
                    pass
            if not self._stop.is_set():
                logger.warning("运动 TCP 断开，重连 %s:%s", self.host, self.port)
