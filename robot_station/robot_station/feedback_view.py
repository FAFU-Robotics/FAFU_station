"""从实际采样时刻和各字段年龄生成显示值。重复读取只会缩短有效期。"""
from __future__ import annotations

import math

from robot_station.feedback import BRAKE, MAX_AGE_MS, MIT, POSITION, field_time_problem

_KEYS = ("mode_code", "position_deg", "velocity_deg_s", "torque_raw", "fault")


def _finite(value):
    return type(value) in (float, int) and -1e300 <= value <= 1e300


def motor_rows(arm, anchor):
    """一次快照使用一个时间原点。单独滞后的设备只增加自己的字段年龄。"""
    labels = {row["id"]: row for row in arm.motors}
    rows = []
    for mid, sample in arm.samples.items():
        row = dict(labels.get(mid, {}))
        row.update(sample.wire(), id=mid, fault=sample.fault, online=not sample.reason)
        if (sample.motor_id != mid or anchor is None or not _finite(sample.observed_s)
                or not 0 < sample.observed_s <= anchor):
            row["field_age_ms"] = [None]*5
            row["reason"] = "采样时间或设备编号无效"
        elif sample.observed_s < anchor:
            delay = (anchor - sample.observed_s)*1000
            row["field_age_ms"] = [v + delay if _finite(v) and v >= 0 else None for v in sample.ages_ms]
        rows.append(row)
    return rows


def _mask_row(row, lag):
    ages = row.get("field_age_ms")
    seq = row.get("field_seq")
    valid = (isinstance(ages, (list, tuple)) and len(ages) == len(_KEYS)
             and isinstance(seq, (list, tuple)) and len(seq) == len(_KEYS) and row.get("source"))
    complete = True
    for i, field in enumerate(_KEYS):
        if not (valid and type(seq[i]) is int and seq[i] > 0
                and _finite(ages[i]) and 0 <= ages[i] and ages[i]+lag <= MAX_AGE_MS
                and _finite(row.get(field))):
            row[field] = None
            complete = False
    row["field_valid"] = [row[key] is not None for key in _KEYS]
    if row["mode_code"] is None:
        row["mode"] = "unknown"
    if row["fault"] is None:
        row["fault_text"] = "未知"
    if not complete and not row.get("reason"):
        row["reason"] = field_time_problem(ages, lag) or "反馈字段缺失或无效"
    row["online"] = row.get("online") is True and complete and not row.get("reason")
    row["ok"] = row["online"] and row["fault"] == 0 and not row.get("limit_error")


def mask_feedback(arm, lag_ms):
    """只修改新建的快照及其电机行。动作记录、上次模式切换结果和指令目标单独保留。"""
    online = arm.get("online") is True
    lag = lag_ms if online and _finite(lag_ms) and lag_ms >= 0 else math.inf
    rows = arm.get("motors") or []
    ids = {}
    for row in rows:
        mid = row.get("id")
        _mask_row(row, lag)
        if type(mid) is int:
            ids[mid] = row if mid not in ids else {}
    axes = [ids.get(i, {}) for i in range(1, 7)]
    grip = ids.get(7, {}) if arm.get("has_gripper") is True else {}
    arm["ok"] = [m.get("ok") is True for m in axes]
    arm["tau_raw"] = [m.get("torque_raw") for m in axes]
    arm["enabled"] = (arm.get("enabled") is True and all(arm["ok"]) and
                      all(m["mode_code"] in (POSITION, MIT) for m in axes))
    measured = arm.get("feedback_deg")
    valid = (arm.get("feedback_valid") is True and isinstance(measured, list) and len(measured) == 6
             and all(m.get("position_deg") is not None and _finite(q) for m, q in zip(axes, measured)))
    arm["command_enabled"] = bool(valid and arm["enabled"] and arm.get("command_enabled") is True)
    arm["feedback_valid"] = valid
    if not valid:
        arm.update(feedback_deg=None, ee_m=None, ee_rpy_deg=None)
    if any(m.get("velocity_deg_s") is None for m in axes):
        arm["moving"] = None
    if grip.get("position_deg") is None:
        arm["gripper_deg"] = None
    if grip.get("velocity_deg_s") is None:
        arm["gripper_moving"] = None
    if arm.get("gripper_deg") is None or grip.get("velocity_deg_s") is None:
        arm["gripper_open"] = None
    arm["gripper_tau_raw"] = grip.get("torque_raw")
    arm["gripper_authorized"] = (grip.get("ok") is True and grip.get("mode_code") == POSITION
                                 and arm.get("gripper_authorized") is True)
    if not grip.get("ok"):
        arm["grip_confirmed"] = None
    if arm.get("brake_confirmed") is not None:
        group = axes + ([grip] if arm.get("has_gripper") else [])
        if not all(m.get("online") for m in group):
            arm["brake_confirmed"] = None
        elif not all(m["fault"] == 0 and m["mode_code"] == BRAKE for m in group):
            arm["brake_confirmed"] = False
    return arm


def received_snapshot(data, now):
    """网页进程可能一直没有收到下一包。读取缓存时复核，不能改写原始采样时刻。"""
    arm = data.get("arm")
    if not isinstance(arm, dict):
        return data
    sampled = data.get("sample_time")
    elapsed = (now-sampled)*1000 if _finite(sampled) else math.inf
    # 墙钟有微小量化差异，大幅向后跳时不再声称反馈新鲜。
    lag = max(0.0, elapsed) if elapsed >= -20 else math.inf
    view = {**arm, "motors": [dict(row) for row in arm.get("motors") or []]}
    return {**data, "arm": mask_feedback(view, lag)}
