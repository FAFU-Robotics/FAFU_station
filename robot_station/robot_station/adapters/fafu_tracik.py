"""可选的 V1 参考模型离线对照。站控运动使用本次连接选定的模型和限位。"""
from __future__ import annotations

import logging
import math
import threading
from pathlib import Path

from robot_station.adapters.fafu_kin import (
    DEFAULT_LIMITS, as_rotation, forward_pose, orientation_ack_tol_rad, orientation_error_rad,
    position_ack_tol_m,
)
from robot_station.control_data import checked_degrees, six, vector

logger = logging.getLogger("station.arm.tracik")
_BUNDLED_URDF = Path(__file__).resolve().with_name("fafu_baseV1_kin.urdf")
_LOCK = threading.Lock()
_SOLVER = None


def _load_solver():
    """只使用当前解释器安装的库和随代码维护的参考模型。"""
    global _SOLVER
    with _LOCK:
        if _SOLVER is not None:
            return _SOLVER
        if not _BUNDLED_URDF.is_file():
            raise RuntimeError("缺少 V1 参考运动学模型")
        try:
            from trac_ik import TracIK
        except ModuleNotFoundError as exc:
            if exc.name == "trac_ik":
                return None
            raise
        solver = TracIK("base_link", "tool_link", str(_BUNDLED_URDF), timeout=.02,
                        epsilon=1e-5, solver_type="Speed")
        if solver.dof != 6:
            raise RuntimeError(f"Trac-IK 模型轴数错误 {solver.dof}")
        solver.joint_limits = tuple([math.radians(v) for v in row] for row in zip(*DEFAULT_LIMITS))
        _SOLVER = solver
        return solver


def available() -> bool:
    return _load_solver() is not None


def _joints(values):
    q = six(values, "Trac-IK 关节角")
    checked_degrees(list(map(math.degrees, q)), DEFAULT_LIMITS, "Trac-IK 关节角")
    return q


def inverse_tracik(xyz, rot, seed_rad=None) -> list[float] | None:
    """以米、旋转矩阵和弧度为单位。无可用求解器或候选不合格时返回 None。"""
    pos = vector(xyz, 3, "Trac-IK 目标位置")
    goal = as_rotation(rot)
    seed = _joints(seed_rad if seed_rad is not None else [0., math.radians(40.), math.radians(40.), 0., 0., 0.])
    solver = _load_solver()
    if solver is None:
        return None
    import numpy as np

    try:
        with _LOCK:
            raw = solver.ik(np.array(pos), np.array(goal), np.array(seed))
            if raw is None:
                return None
            q = _joints(raw)
    except (ValueError, RuntimeError, TypeError, OverflowError) as exc:
        logger.debug("Trac-IK 逆解不可用 %s", exc)
        return None
    start, initial, _ = forward_pose(seed)
    point, orientation, _ = forward_pose(q)
    if math.dist(pos, point) > position_ack_tol_m(math.dist(start, pos)):
        return None
    if orientation_error_rad(orientation, goal) > orientation_ack_tol_rad(orientation_error_rad(initial, goal)):
        return None
    return q
