"""运动进程的本机 TCP。窗口登记、普通队列、优先急停和遥测均以连接为界。"""
from __future__ import annotations

import json
import logging
import socket
import threading
from typing import TYPE_CHECKING

from robot_station.connection import (
    CONTROL_PROTOCOL, MAX_MESSAGE_BYTES, PROTOCOL_ERROR, CommandQueue, compatible_control,
    decode_command, emergency_message, expired,
    loopback, needs_session, rejected,
)
from robot_station.control_clock import now as control_now
from robot_station.telem import pack_telem

if TYPE_CHECKING:
    from robot_station.motion import MotionCore

logger = logging.getLogger("station.motion.transport")


def encode_line(obj: dict) -> bytes:
    return (json.dumps(obj, ensure_ascii=False, allow_nan=False, separators=(",", ":")) + "\n").encode("utf-8")


def motion_socket(host: str, port: int) -> socket.socket:
    if not loopback(host):
        raise ValueError("运动服务仅支持本机回环地址")
    family = socket.AF_INET6 if ":" in host else socket.AF_INET
    sock = socket.socket(family, socket.SOCK_STREAM)
    try:
        # Windows 的 REUSEADDR 允许多个进程同时绑定一个地址。
        if hasattr(socket, "SO_EXCLUSIVEADDRUSE"):
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_EXCLUSIVEADDRUSE, 1)
        else:
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        sock.bind((host, int(port)))
        sock.listen(8)
        return sock
    except BaseException:
        sock.close()
        raise


class _Registry:
    """登记的对象只活到本次 drop，不能凭相同的字符串接管其他连接。"""

    def __init__(self, core: MotionCore):
        self.core = core
        self.lock = threading.Lock()
        self.owners = {}

    def add(self, peer, cid):
        with self.lock:
            if self.owners.get(cid, peer) is not peer:
                # 代理在旧连接尚未退出前就重连，断开触发重新登记，禁止静默漏掉窗口。
                raise ConnectionError("同名窗口的原连接尚未退出")
            registration = self.core.add_client(cid)
            if registration is None:
                raise ConnectionError("运动进程正在退出")
            peer.windows[cid] = registration
            self.owners[cid] = peer

    def drop(self, peer, cid):
        with self.lock:
            if self.owners.get(cid) is peer:
                peer.windows.pop(cid)
                self.owners.pop(cid)
                self.core.drop_client(cid)


class _Peer:
    def __init__(self, sock, registry, stop):
        self.sock = sock
        self.registry = registry
        self.core = registry.core
        self.stop = stop
        self.lock = threading.Lock()
        self.closed = threading.Event()
        self.windows = {}
        self.pending = CommandQueue()

    def active(self):
        return not self.closed.is_set() and not self.stop.is_set()

    def close(self):
        self.closed.set()
        try:
            self.sock.shutdown(socket.SHUT_RDWR)
        except OSError:
            pass
        self.sock.close()

    def send(self, data):
        with self.lock:
            self.sock.sendall(data)

    def reply(self, msg, response):
        if response is None or not self.active() or ("req" not in msg and response.get("ok", True)):
            return
        try:
            data = encode_line({**response, "req": msg.get("req")})
        except (ValueError, TypeError, RecursionError):
            # 不允许坏的应答值导致普通工作线程悄然退出。此时绝不猜测动作结果。
            data = encode_line({**rejected(msg, "应答数据无效，操作结果未知"), "req": msg.get("req")})
        self.send(data)

    def telemetry(self):
        # 慢读端至多阻塞自己的发送，也不会向慢连接积压过期快照。
        last_seq, last_hud = -1, 0.
        try:
            while self.active():
                seq, data = self.core.wait_snap(last_seq, .25)
                if seq == last_seq:
                    continue
                last_seq = seq
                payload = pack_telem(data)
                now = control_now()
                if now - last_hud >= .05:
                    payload += encode_line({"t": "snap", "d": data})
                    last_hud = now
                self.send(payload)
        except OSError:
            self.close()
        except Exception:
            logger.exception("遥测发送失败，撤销连接")
            self.close()

    def ordinary(self):
        try:
            while self.active():
                item = self.pending.take(timeout=.1)
                if item is None or not self.active():
                    continue
                (epoch, registration), received, msg = item
                if self.windows.get(msg["cid"]) is not registration:
                    result = rejected(msg, "窗口已断开或重新登记")
                elif needs_session(msg) and (epoch != self.core.gate.epoch or expired(msg, received, control_now())):
                    result = rejected(msg, "命令已撤销或过期")
                else:
                    result = self.core.handle(msg, registration=registration)
                self.reply(msg, result)
        except OSError:
            self.close()
        except Exception:
            logger.exception("普通请求线程异常，撤销连接")
            self.close()

    def accept_command(self, msg):
        if emergency_message(msg):
            self.reply(msg, self.core.handle(msg))
            return
        kind, cid = msg["t"], msg.get("cid")
        if needs_session(msg) and not compatible_control(msg):
            self.reply(msg, rejected(msg, PROTOCOL_ERROR))
        elif kind == "rtt":
            self.core.handle(msg)
        elif not isinstance(cid, str) or not 1 <= len(cid) <= 128:
            self.reply(msg, rejected(msg, "无效控制客户端"))
        elif kind == "add":
            self.registry.add(self, cid)
        elif cid not in self.windows:
            self.reply(msg, rejected(msg, "客户端未注册或已断开"))
        elif kind == "drop":
            self.registry.drop(self, cid)
        elif kind == "touch":
            self.core.handle(msg, registration=self.windows[cid])
        else:
            ticket = (self.core.gate.epoch, self.windows[cid])
            accepted, cancelled = self.pending.offer(msg, ticket, control_now())
            for previous in cancelled:
                self.reply(previous, rejected(previous, "请求已由松手或释放控制权撤销"))
            if not accepted:
                self.reply(msg, rejected(msg, "运动请求队列已满"))

    def receive(self):
        buf = bytearray()
        while self.active():
            try:
                chunk = self.sock.recv(16384)
            except socket.timeout:
                continue
            if not chunk:
                return
            for i, fragment in enumerate(chunk.split(b"\n")):
                if i:
                    msg = decode_command(buf, tcp=True)
                    buf.clear()
                    if msg is not None and self.active():
                        self.accept_command(msg)
                if len(buf) + len(fragment) > MAX_MESSAGE_BYTES:
                    return
                buf.extend(fragment)

    def run(self):
        workers = []
        try:
            self.send(encode_line({"t": "ready", "control_protocol": CONTROL_PROTOCOL,
                                   "arm": getattr(self.core.arm, "backend", "?"), **self.core.boot_identity()}))
            for target in (self.ordinary, self.telemetry):
                worker = threading.Thread(target=target, name="motion-" + target.__name__, daemon=True)
                worker.start()
                workers.append(worker)
            self.receive()
        except OSError:
            pass
        finally:
            self.close()
            for cid in list(self.windows):
                self.registry.drop(self, cid)
            for worker in workers:
                worker.join(timeout=1.)


def serve_motion(core: MotionCore, host: str, port: int, stop: threading.Event,
                 srv: socket.socket | None = None, *, already_listening: bool = False) -> None:
    if not loopback(host) or (srv is not None and not loopback(srv.getsockname()[0])):
        raise ValueError("运动服务仅支持本机回环地址")
    if srv is None:
        srv = motion_socket(host, port)
    elif not already_listening:
        srv.listen(8)
    srv.settimeout(.3)
    registry = _Registry(core)
    peers = {}
    logger.info("运动进程听 %s:%s", host, port)
    try:
        while not stop.is_set():
            peers = {p: t for p, t in peers.items() if t.is_alive()}
            try:
                sock, _addr = srv.accept()
            except socket.timeout:
                continue
            except OSError:
                break
            sock.settimeout(.5)
            try:
                sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            except OSError:
                pass
            peer = _Peer(sock, registry, stop)
            thread = threading.Thread(target=peer.run, name="motion-cli", daemon=True)
            thread.start()
            peers[peer] = thread
    finally:
        stop.set()
        srv.close()
        for peer in peers:
            peer.close()
        for thread in peers.values():
            thread.join(timeout=1.5)
