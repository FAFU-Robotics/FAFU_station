"""反馈值、接收时间与来源。指令值永远不能补充缺失的实测字段。"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Any

from robot_station.control_data import integer, number
from robot_station.sdk_contract import FEEDBACK_API, matches_version

FIELDS = ("mode", "position", "velocity", "torque", "fault")
MAX_AGE_MS = 250.0
POSITION = 10
MIT = 11
BRAKE = 15
STOP = 0
STILL_DEG_S = 0.005 * 360.0
STABLE_S = 0.05
JOINT_TOL_DEG = 0.75
GRIP_TOL_DEG = 1.5


def native_feedback(device) -> bool:
    """显式声明了原生协议的对象不得因版本错误退回模拟写权限。"""
    version = getattr(device, "feedback_api", None)
    if version is None:
        return False
    if not matches_version(version, FEEDBACK_API):
        raise RuntimeError(f"设备反馈接口不匹配，要求 {FEEDBACK_API}，实际 {version!r}")
    return True


def _finite(value):
    return type(value) in (float, int) and -1e300 <= value <= 1e300


def field_time_problem(ages, lag_ms):
    if not _finite(lag_ms) or lag_ms < 0 or not isinstance(ages, (tuple, list)) or len(ages) != len(FIELDS):
        return "反馈时刻未知"
    failed = []
    for field, age in zip(FIELDS, ages):
        if not _finite(age) or age < 0:
            failed.append(f"{field} 时刻未知")
        elif age + lag_ms > MAX_AGE_MS:
            failed.append(f"{field} 已过期")
    return "，".join(failed)


def grip_endpoint(degrees, limits, speed=0.0) -> bool | None:
    """开合只表达静止的端点。中途、越界、速度未知与相互重叠的端点均不可判定。"""
    if not _finite(degrees) or not _finite(speed) or abs(speed) > STILL_DEG_S:
        return None
    lo, hi = limits
    if not lo - 1e-9 <= degrees <= hi + 1e-9:
        return None
    opened, closed = abs(degrees-hi) <= GRIP_TOL_DEG, abs(degrees-lo) <= GRIP_TOL_DEG
    return opened if opened != closed else None


@dataclass(frozen=True, slots=True)
class MotorSample:
    motor_id: int
    source: str
    observed_s: float
    mode: int | None
    degrees: float | None
    deg_s: float | None
    torque: int | None
    fault: int | None
    seq: tuple[int, ...]
    ages_ms: tuple[float | None, ...]
    reason: str = ""
    limit_error: str = ""

    def __post_init__(self):
        # 原生与内存适配器使用同一契约。畸形样本保留诊断值，不能参与到位判断。
        if self.reason:
            return
        if (type(self.motor_id) is not int or self.motor_id <= 0
                or not isinstance(self.source, str) or not self.source.strip()
                or len(self.seq) != len(FIELDS) or any(type(v) is not int or v <= 0 for v in self.seq)
                or type(self.fault) is not int or not 0 <= self.fault <= 255
                or type(self.mode) is not int or not 0 <= self.mode <= 255
                or not _finite(self.degrees) or not _finite(self.deg_s) or not _finite(self.torque)
                or abs(self.torque) > 2147483647 or int(self.torque) != self.torque):
            object.__setattr__(self, "reason", "设备、来源、字段或序号无效")

    def age(self, now: float) -> float | None:
        if (not _finite(now) or not _finite(self.observed_s) or not 0 <= self.observed_s <= now
                or len(self.ages_ms) != len(FIELDS)
                or any(not _finite(v) or v < 0 for v in self.ages_ms)):
            return None
        return max(self.ages_ms) + (now - self.observed_s) * 1000.0

    def age_problem(self, now: float) -> str:
        """消费时也逐字段判定。保留仅有位置继续刷新与整台设备静默的区别。"""
        if (not _finite(now) or not _finite(self.observed_s) or not 0 <= self.observed_s <= now
                or len(self.ages_ms) != len(FIELDS)):
            return "反馈时刻未知"
        return field_time_problem(self.ages_ms, (now - self.observed_s) * 1000.)

    def problem(self, now: float, modes=(POSITION,)) -> str:
        if self.reason:
            return self.reason
        if self.fault:
            return f"故障 {self.fault}"
        age = self.age(now)
        if age is None or age > MAX_AGE_MS:
            return self.age_problem(now)
        if self.limit_error and self.mode in (POSITION, MIT):
            return self.limit_error
        if self.mode not in modes:
            return f"模式 {self.mode} 不允许当前操作"
        return ""

    def newer(self, previous: MotorSample, fields=(1, 2)) -> bool:
        return (self.motor_id == previous.motor_id and self.source == previous.source
                and all(self.seq[i] > previous.seq[i] for i in fields))

    def wire(self) -> dict:
        return {"source": self.source, "fields": list(FIELDS), "field_seq": list(self.seq),
                "field_age_ms": list(self.ages_ms), "position_deg": self.degrees,
                "velocity_deg_s": self.deg_s, "torque_raw": self.torque,
                "mode_code": self.mode, "reason": self.reason, "limit_error": self.limit_error}


def motor_sample(state: Any, mid: int, source: str, observed_s: float, *, limits=None) -> MotorSample:
    """抓取同一缓存快照内的逐字段年龄。返回值统一用度、度每秒和原始力矩。"""
    values, ages = [None] * 5, [None] * 5
    seq = [0] * 5
    problems = []
    if state is None or getattr(state, "online", True) is not True:
        problems.append("离线或无反馈")
    elif type(getattr(state, "id", None)) is not int or state.id != mid:
        problems.append("电机编号缺失或不匹配")
    else:
        mask = getattr(state, "valid_mask", 0)
        try:
            seqs = state.field_seq
            snapshot = getattr(state, "field_ages_ms", None)
            captured = snapshot() if callable(snapshot) else None
            if (type(mask) is not int or mask < 0 or mask & ~31 or len(seqs) != len(FIELDS)
                    or (callable(snapshot) and len(captured) != len(FIELDS))):
                raise ValueError("字段掩码、序号或年龄维度不匹配")
        except (AttributeError, TypeError, ValueError, RuntimeError) as exc:
            return MotorSample(mid, source, observed_s, *values, tuple(seq), tuple(ages), f"反馈元数据无效 {exc}")
        for i, field in enumerate(FIELDS):
            try:
                bit = 1 << i
                if not mask & bit:
                    raise ValueError("缺失")
                if type(seqs[i]) is not int or not 1 <= seqs[i] < 2**53:
                    raise ValueError("序号无效")
                seq[i] = seqs[i]
                age = number(captured[i] if captured is not None else state.field_age_ms(bit), "接收年龄", lo=0)
                ages[i] = age
                if age > MAX_AGE_MS:
                    raise ValueError("已过期")
                raw = getattr(state, field)
                if i in (1, 2):
                    values[i] = number(number(raw, field) * 360.0, field)
                elif i == 3:
                    values[i] = integer(raw, field, lo=-2147483647, hi=2147483647)
                elif type(raw) is int and 0 <= raw <= 255:
                    values[i] = raw
                else:
                    raise ValueError("状态码无效")
            except (AttributeError, IndexError, TypeError, ValueError, RuntimeError) as exc:
                problems.append(f"{field} {exc}")
    # 超出行程的反馈仍可读，不能用端点容差放宽实际限位，也不应把它标为断线。
    error = ""
    if limits is not None and values[1] is not None:
        lo, hi = limits
        if not lo - 1e-9 <= values[1] <= hi + 1e-9:
            error = f"实测 {values[1]:.6g}° 超出限位 [{lo:.6g}, {hi:.6g}]°"
    return MotorSample(mid, source, observed_s, *values, tuple(seq), tuple(ages), "，".join(problems), error)


def device_problem(snap, now: float, *, gripper=False, modes=(POSITION,)) -> str:
    """准入和运行中共用，不能用整臂 enabled 或总线活跃代替。"""
    if not snap.online:
        return snap.link_err or "机械臂未连接"
    if snap.writer_error:
        return snap.writer_error
    if gripper and not snap.has_gripper:
        return "节点需要夹爪"
    ids = tuple(range(1, 8 if gripper else 7))
    for mid in ids:
        sample = snap.samples.get(mid)
        reason = (sample.problem(now, (POSITION,) if mid == 7 else modes)
                  if sample is not None and sample.motor_id == mid else "无当前反馈")
        if reason:
            return ("夹爪 M7 " if mid == 7 else f"J{mid} ") + reason
    if gripper and not snap.gripper_authorized:
        return "夹爪 M7 未获授权，请核实状态后重新使能"
    if not snap.enabled:
        return "机械臂尚未确认使能"
    return ""


def mode_rows(samples, ids, target, *, now, sent=False, error="", previous=None):
    """模拟与适配器边界同样核验回读。拒绝拿命令前的旧缓存证明已切换。"""
    rows = {}
    for mid in ids:
        sample = samples.get(mid)
        row = {"target": target, "sent": sent, "status": "unknown", "reason": "缺少回读"}
        rows[mid] = row
        if error:
            row.update(status="failed", reason=error)
        elif sample is not None:
            before = (previous or {}).get(mid)
            age = sample.age(now)
            row.update(measured=sample.mode, fault=sample.fault, sequence=list(sample.seq),
                       age_ms=age, checked_at=now)
            if sample.motor_id != mid:
                row.update(reason="回读轴号不匹配")
            elif sample.reason or age is None or age > MAX_AGE_MS:
                row.update(reason=sample.reason or sample.age_problem(now))
            elif sent and before is None:
                row.update(reason="缺少发送前的回读基线")
            elif before is not None and not sample.newer(before, (0, 4)):
                row.update(reason="未收到新的模式与故障反馈")
            elif sample.mode != target or sample.fault:
                row.update(status="failed", reason=f"模式 {sample.mode}，故障 {sample.fault}")
            else:
                row.update(status="confirmed", reason="")
    return rows


def mode_failure(rows):
    return "，".join(f"M{mid} {row.get('reason') or row['status']}"
                    for mid, row in rows.items() if row["status"] != "confirmed")
