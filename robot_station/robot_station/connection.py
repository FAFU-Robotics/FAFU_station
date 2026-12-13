"""Explicit endpoints and command fencing for one robot connection at a time."""
from __future__ import annotations

from collections import deque
import json
import re
import threading
from typing import Any

from robot_station import control_json


def connection_kind(backend: str) -> str:
    return "serial" if backend in ("fafu", "auto") else "simulation"


def target_backend(kind: str) -> str:
    aliases = {"serial": "fafu", "fafu": "fafu", "simulation": "sim", "sim": "sim"}
    try:
        return aliases[str(kind).strip().lower()]
    except KeyError:
        raise ValueError("请选择串口机械臂或本机仿真") from None


def serial_endpoint(port: Any) -> str:
    if not isinstance(port, str):
        raise ValueError("请选择要连接的串口")
    port = port.strip()
    if not port or port.lower() in ("auto", "cfg/auto"):
        raise ValueError("请选择具体串口；不会自动连接其它设备")
    if len(port) > 256 or any(ord(char) < 32 for char in port):
        raise ValueError("串口名称无效")
    if re.fullmatch(r"COM[1-9][0-9]*", port, re.IGNORECASE):
        return port.upper()
    if port.startswith("/dev/") and "\\" not in port and all(
            part not in ("", ".", "..") for part in port[5:].split("/")):
        return port
    if re.fullmatch(r"\\\\\.\\COM[1-9][0-9]*", port, re.IGNORECASE):
        return port
    raise ValueError("串口应为 COM3 等端口，或 /dev/ttyUSB0 等设备路径")


# v2 绑定独立实测、动作编号和暂停检查点。旧版 resume 的语义不能混用。
CONTROL_PROTOCOL = 2
PROTOCOL_ERROR = "网页和运动服务控制协议不匹配，请核对版本、重启服务并刷新页面"


def compatible_control(data):
    value = data.get("control_protocol") if isinstance(data, dict) else None
    return type(value) is int and value == CONTROL_PROTOCOL


def needs_session(msg: dict) -> bool:
    kind = msg.get("t")
    if kind == "workbench":
        return workbench_control(msg)
    return kind in {"release", "link", "arm_src", "arm", "home", "grip", "mode", "grav_urdf", "teach",
                    "cart", "cart_go", "path", "rec_start", "rec_stop", "rec_delete", "rec_rename",
                    "replay", "script", "power", "clear", "touch", "park"}


def rejected(msg: dict, error: str) -> dict:
    reply = {"t":"ack", "ok":False, "op":str(msg.get("t") or ""), "error":error}
    if "request_id" in msg:
        reply["request_id"] = msg["request_id"]
    if msg.get("t") == "workbench":
        reply["action"] = msg.get("action")
    return reply


def emergency_message(msg: dict) -> bool:
    if msg.get("t") == "e":
        return True
    if msg.get("t") == "script":
        from robot_station.adapters.fafu_arm import map_script
        return map_script(str(msg.get("name", ""))) == "estop"
    return False


def _short_text(value):
    if not isinstance(value, str) or len(value) > 128:
        return False
    try:
        value.encode("utf-8")
        return True
    except UnicodeEncodeError:
        return False


def valid_request_id(value):
    """请求须能无损往返 JS 和 Python，整数 0 不能被视为未提供。"""
    return (type(value) is int and abs(value) < 2**53) or (_short_text(value) and bool(value.strip()))


def _emergency_only(raw):
    """坏信封只能触发明确的顶层急停，重复键的先后顺序不能变成一次普通操作。"""
    try:
        if isinstance(raw, (bytes, bytearray)):
            raw = raw.decode("utf-8")
        fields = json.loads(raw, object_pairs_hook=tuple)
    except (ValueError, TypeError, RecursionError):
        return None
    if not isinstance(fields, tuple):
        return None
    kinds = [v for k, v in fields if k == "t" and isinstance(v, str)]
    if "e" in kinds or ("script" in kinds and any(
        emergency_message({"t": "script", "name": v}) for k, v in fields
        if k == "name" and isinstance(v, str)
    )):
        return {"t": "e"}
    return None


def decode_command(raw, *, tcp=False):
    """两段链路共用信封校验。客户端不能指定代理分配的窗口和请求号。"""
    try:
        msg = control_json.loads(raw)
    except (TypeError, ValueError, RecursionError):
        return _emergency_only(raw)
    if not isinstance(msg, dict) or not _short_text(msg.get("t")):
        return None
    if not tcp:
        msg.pop("cid", None)
        msg.pop("req", None)
    elif "req" in msg and (type(msg["req"]) is not int or not 0 < msg["req"] < 2**53):
        # 损坏的关联号不能绕过普通请求校验，也不能阻止软件急停锁存。
        if not emergency_message(msg):
            return None
        msg.pop("req")
    for key in ("request_id", "id"):
        if key in msg and not valid_request_id(msg[key]):
            if key == "request_id" and not emergency_message(msg):
                return None
            msg.pop(key, None)
    if not _short_text(msg.get("session")):
        msg.pop("session", None)
    if msg["t"] == "workbench" and not _short_text(msg.get("action")):
        return None
    return msg


def workbench_control(msg: dict) -> bool:
    return isinstance(msg.get("action"), str) and msg.get("action") in {
        "run", "step", "resume", "pause", "stop", "traj_record", "traj_record_stop",
        "traj_delete", "traj_rename", "traj_execute", "traj_endpoint", "traj_endpoint_touch", "traj_endpoint_stop",
    }


# 普通请求不能无界积压。跟随帧过期即丢弃，慢操作只能从出队时刻起执行。
MAX_PENDING = 32
MAX_MESSAGE_BYTES = 4 * 1024 * 1024


def is_stream(msg):
    return msg.get("t") in {"teach", "cart"} or (
        msg.get("t") in {"arm", "cart_go"} and msg.get("stream") is True)


def expired(msg, received_at, now):
    limit = 0.25 if is_stream(msg) or msg.get("action") == "traj_endpoint_touch" else 2.0
    return now - received_at >= limit


def _release_kind(msg):
    if msg.get("t") in ("park", "release"):
        return msg["t"]
    if msg.get("t") == "workbench" and msg.get("action") == "traj_endpoint_stop":
        return "endpoint"
    return ""


def _supersedes(kind, release, previous):
    if any(previous.get(key) != release.get(key) for key in ("cid", "session")):
        return False
    if kind == "release":
        return needs_session(previous)
    if kind == "park":
        return is_stream(previous)
    return (previous.get("t") == "workbench" and
            previous.get("action") in ("traj_endpoint", "traj_endpoint_touch") and
            previous.get("hold_id") == release.get("hold_id"))


class CommandQueue:
    """网页和运动进程各有一层普通队列。两层在入队时都能撤销尚未执行的跟随。"""

    def __init__(self):
        self._ready = threading.Condition()
        self._items = deque()

    def offer(self, msg, epoch, received):
        kind = _release_kind(msg)
        cancelled = []
        with self._ready:
            if kind:
                kept = deque()
                for item in self._items:
                    if _supersedes(kind, msg, item[2]):
                        cancelled.append(item[2])
                    else:
                        kept.append(item)
                self._items = kept
            # 即使普通队列满，也给松手和释放留出有界的空间。急停不经过此队列。
            capacity = 2 * MAX_PENDING if kind else MAX_PENDING
            if len(self._items) >= capacity:
                return False, cancelled
            self._items.append((epoch, received, msg))
            self._ready.notify()
            return True, cancelled

    def take(self, timeout=0.):
        with self._ready:
            if timeout and not self._items:
                self._ready.wait_for(lambda: bool(self._items), timeout)
            return self._items.popleft() if self._items else None


def loopback(host: str) -> bool:
    import ipaddress
    if host.lower() == "localhost":
        return True
    try:
        return ipaddress.ip_address(host).is_loopback
    except ValueError:
        return False
