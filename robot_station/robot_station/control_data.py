"""控制边界使用的数值契约，所有严格检查先于限幅、插值和单位转换。"""
from __future__ import annotations

import math
from collections.abc import Mapping, Set
from numbers import Real
from typing import Any

AXES = 6
DEFAULT_GRIPPER_EFFORT = 300
GRIPPER_EFFORT_MIN = 50
GRIPPER_EFFORT_MAX = 800


def boolean(value: Any, name: str) -> bool:
    if type(value) is not bool:
        raise ValueError(f"{name} 必须是布尔值")
    return value


def number(value: Any, name: str, *, lo: float | None = None, hi: float | None = None) -> float:
    """保留合法零值。拒绝字符串、布尔、无穷和溢出的整数。"""
    try:
        if type(value) not in (int, float) and (isinstance(value, bool) or not isinstance(value, Real)):
            raise TypeError
        result = float(value)
    except (TypeError, ValueError, OverflowError) as exc:
        raise ValueError(f"{name} 必须是有限数") from exc
    if not math.isfinite(result):
        raise ValueError(f"{name} 必须是有限数")
    if lo is not None and result < lo:
        raise ValueError(f"{name} 低于下限 {lo}")
    if hi is not None and result > hi:
        raise ValueError(f"{name} 超过上限 {hi}")
    return result


def integer(value: Any, name: str, *, lo: int, hi: int) -> int:
    result = number(value, name, lo=lo, hi=hi)
    if not result.is_integer():
        raise ValueError(f"{name} 必须为整数")
    return int(result)


def gripper_effort(value: Any, limit: int = GRIPPER_EFFORT_MAX) -> int:
    """文件格式的取值范围独立于当前设备。同一次连接的配置只允许收紧。"""
    bound = integer(limit, "夹爪力矩配置", lo=GRIPPER_EFFORT_MIN, hi=GRIPPER_EFFORT_MAX)
    return integer(value, "夹爪力矩 raw", lo=GRIPPER_EFFORT_MIN, hi=bound)


def vector(values: Any, size: int, name: str) -> list[float]:
    """固定维度的有限数列，包括一维 numpy 数组。始终返回独立副本。"""
    try:
        if isinstance(values, (str, bytes, Mapping, Set)) or len(values) != size:
            raise TypeError
        items = [number(v, name) for v in values]
    except TypeError as exc:
        raise ValueError(f"{name} 需要 {size} 个数") from exc
    if len(items) != size:
        raise ValueError(f"{name} 需要 {size} 个数")
    return items


def six(values: Any, name: str = "六轴关节角") -> list[float]:
    return vector(values, AXES, name)


def bounds(pair: Any, name: str) -> tuple[float, float]:
    lo, hi = vector(pair, 2, name)
    if lo >= hi:
        raise ValueError(f"{name} 必须满足下限小于上限")
    return lo, hi


def joint_limits(values: Any) -> tuple[tuple[float, float], ...]:
    if values is None or len(values) != AXES:
        raise ValueError("关节限位需要完整六轴")
    return tuple(bounds(pair, f"J{i} 限位") for i, pair in enumerate(values, 1))


def checked_degrees(values: Any, limits: Any, name: str = "关节目标") -> list[float]:
    result = six(values, name)
    if len(limits) != AXES:
        raise ValueError("关节限位需要完整六轴")
    for i, (val, (lo, hi)) in enumerate(zip(result, limits), 1):
        # 弧度往返转换只允许浮点尾差，不借用到位容差来放行越界点。
        if not lo - 1e-9 <= val <= hi + 1e-9:
            raise ValueError(f"{name} J{i} {val:.6g}° 超出 [{lo}, {hi}]°")
    return result
