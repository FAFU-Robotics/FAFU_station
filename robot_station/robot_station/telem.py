"""Compact binary joint telemetry for the 100 Hz pose loop.

Full JSON snapshots stay on a ~20 Hz HUD channel. The pose loop is an
88-byte little-endian frame so USB-side control is not queued behind
json.dumps / JSON.parse / 3D / fake video.

The same frame is used on the motion TCP (prefixed by MAGIC, no newline)
and on the browser `/ws` socket.
"""
from __future__ import annotations

import math
import struct
from typing import Any

from robot_station import control_json
from robot_station.connection import MAX_MESSAGE_BYTES

MAGIC = 0x314E5453
MAGIC_LE = struct.pack("<I", MAGIC)
TELEM = struct.Struct("<IIHBxd6f6ff3ff")
TELEM_SIZE = TELEM.size

FLAG_ONLINE = 1
FLAG_ENABLED = 2
FLAG_MOVING = 4
FLAG_GRIP = 8
FLAG_IK = 16
FLAG_GRIP_ANGLE_UNKNOWN = 32
FLAG_GRIP_STATE_UNKNOWN = 64
FLAG_TOOL_UNKNOWN = 128
FLAG_FEEDBACK_UNKNOWN = 256
FLAG_COMMAND_BLOCKED = 512
FLAG_MOVING_UNKNOWN = 1024

_SAFETY = {
    "IDLE": 0,
    "OPERATING": 1,
    "ESTOP_LATCHED": 2,
    "WATCHDOG": 3,
    "WATCHDOG_TRIP": 3,
}
# Both names encode as 3. Decode always uses the Safety enum name.
_SAFETY_NAME = {0: "IDLE", 1: "OPERATING", 2: "ESTOP_LATCHED", 3: "WATCHDOG_TRIP"}


def _finite_float(raw: Any) -> float:
    if type(raw) not in (int, float) or not -3.402823466e38 <= raw <= 3.402823466e38:
        return math.nan
    return float(raw)


def _vector(raw: Any, size: int) -> list[float] | None:
    if not isinstance(raw, (list, tuple)) or len(raw) != size:
        return None
    values = [_finite_float(value) for value in raw]
    return values if all(map(math.isfinite, values)) else None


def pack_telem(data: dict[str, Any]) -> bytes:
    arm = data.get("arm") or {}
    # 88 字节的姿态槽优先承载实测。无实测时允许显示缓存，但必须标注失效。
    online = arm.get("online") is True
    actual = _vector(arm.get("feedback_deg"), 6) if online and arm.get("feedback_valid") is not False else None
    q = actual or _vector(arm.get("q_deg"), 6) or [math.nan]*6
    tgt = _vector(arm.get("target_deg"), 6) or [math.nan]*6
    ee = _vector(arm.get("ee_m"), 3) if online else None
    echo_f = _finite_float(data.get("echo_t0"))
    flags = 0
    if online:
        flags |= FLAG_ONLINE
    if online and arm.get("enabled") is True:
        flags |= FLAG_ENABLED
    if not online or type(arm.get("moving")) is not bool:
        flags |= FLAG_MOVING_UNKNOWN
    elif arm["moving"]:
        flags |= FLAG_MOVING
    if arm.get("gripper_open") is True:
        flags |= FLAG_GRIP
    if arm.get("ik_err"):
        flags |= FLAG_IK
    safety = _SAFETY.get(str(data.get("safety")), 255)
    grip = _finite_float(arm.get("gripper_deg")) if online else math.nan
    if not math.isfinite(grip):
        flags |= FLAG_GRIP_ANGLE_UNKNOWN
    if not isinstance(arm.get("gripper_open"), bool) or not math.isfinite(grip):
        flags |= FLAG_GRIP_STATE_UNKNOWN
    if ee is None:
        flags |= FLAG_TOOL_UNKNOWN
        ee = [math.nan]*3
    if actual is None:
        flags |= FLAG_FEEDBACK_UNKNOWN
    if arm.get("command_enabled") is not True or safety in (2, 255) or actual is None:
        flags |= FLAG_COMMAND_BLOCKED
    cmd_hz = _finite_float(data.get("cmd_hz"))
    if not math.isfinite(cmd_hz):
        cmd_hz = 0.0
    seq = int(data.get("seq") or 0) & 0xFFFFFFFF
    return TELEM.pack(MAGIC, seq, flags, safety, echo_f, *q, *tgt, grip, *ee, cmd_hz)


def unpack_telem(blob: bytes) -> dict[str, Any] | None:
    if not blob or len(blob) != TELEM_SIZE:
        return None
    magic, seq, flags, safety, echo_f, *rest = TELEM.unpack(blob)
    if magic != MAGIC:
        return None
    q = _vector(rest[0:6], 6)
    online = bool(flags & FLAG_ONLINE)
    feedback = None if not online or flags & FLAG_FEEDBACK_UNKNOWN else q
    tgt = _vector(rest[6:12], 6)
    grip = rest[12]
    ee = _vector(rest[13:16], 3)
    cmd_hz = rest[16]
    echo = echo_f if math.isfinite(echo_f) else None
    return {
        "seq": int(seq),
        "echo_t0": echo,
        "cmd_hz": cmd_hz if math.isfinite(cmd_hz) else 0.0,
        "safety": _SAFETY_NAME.get(int(safety), "UNKNOWN"),
        "arm": {
            "online": online,
            "enabled": online and bool(flags & FLAG_ENABLED),
            "moving": None if not online or flags & FLAG_MOVING_UNKNOWN else bool(flags & FLAG_MOVING),
            "gripper_open": None if (not online or flags & (FLAG_GRIP_STATE_UNKNOWN | FLAG_GRIP_ANGLE_UNKNOWN)
                                      or not math.isfinite(grip)) else bool(flags & FLAG_GRIP),
            "feedback_valid": feedback is not None,
            "feedback_deg": feedback,
            # 轻量帧可以撤销授权，恢复只能依靠完整设备快照。
            **({"command_enabled": False} if flags & FLAG_COMMAND_BLOCKED else {}),
            "ik_err": "IK" if flags & FLAG_IK else "",
            "q_deg": q,
            "target_deg": tgt,
            "gripper_deg": None if not online or flags & FLAG_GRIP_ANGLE_UNKNOWN or not math.isfinite(grip) else float(grip),
            "ee_m": None if not online or flags & FLAG_TOOL_UNKNOWN else ee,
        },
    }


def overlay_telem(dst: dict[str, Any], pose: dict[str, Any]) -> dict[str, Any]:
    """Fold a compact pose into a full snapshot, keeping HUD-only fields."""
    cur = dict(dst or {})
    arm = dict(cur.get("arm") or {})
    arm.update(pose.get("arm") or {})
    if arm.get("feedback_valid") is False:
        arm["feedback_deg"] = None
    if (not arm.get("online") or not arm.get("enabled") or not arm.get("feedback_valid")
            or pose.get("safety") not in ("IDLE", "OPERATING", "WATCHDOG_TRIP")):
        arm["command_enabled"] = False
    cur.update(pose)
    cur["arm"] = arm
    return cur


def take_motion_frames(buf: bytes) -> tuple[bytes, list[tuple[str, dict[str, Any]]]]:
    """Split a motion-TCP buffer into JSON lines and 88-byte telem frames.

    JSON objects start with ``{`` and end with a newline. Binary pose frames
    start with MAGIC (``STN1``). Incomplete tails stay in the returned remainder.
    """
    events: list[tuple[str, dict[str, Any]]] = []
    while buf:
        if buf[0] == 0x7B:
            nl = buf.find(b"\n")
            if (nl if nl >= 0 else len(buf)) > MAX_MESSAGE_BYTES:
                raise ValueError("运动应答超出长度上限")
            if nl < 0:
                break
            raw, buf = buf[:nl], buf[nl + 1 :]
            msg = control_json.loads(raw)
            if not isinstance(msg, dict):
                raise ValueError("无效的运动应答")
            events.append(("json", msg))
            continue
        # TCP 保序，非法前缀意味着流边界已经不可信，不从后续字节猜测应答。
        if not buf.startswith(MAGIC_LE) and not MAGIC_LE.startswith(buf):
            raise ValueError("运动应答帧头无效")
        if len(buf) < TELEM_SIZE:
            break
        pose = unpack_telem(buf[:TELEM_SIZE])
        buf = buf[TELEM_SIZE:]
        if pose is not None:
            events.append(("telem", pose))
    return buf, events
