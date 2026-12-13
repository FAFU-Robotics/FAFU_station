"""站控的六轴正解、雅可比和阻尼最小二乘逆解。

控制路径显式传入当前连接的模型与限位。无模型的纯数学调用以 V1 参考关节链计算。
计算候选时允许在限位内迭代，外部初值和实际下发目标必须满足完整六轴契约。
"""
from __future__ import annotations

import math
import re
from pathlib import Path
from typing import Any, Sequence

from robot_station.control_data import (
    DEFAULT_GRIPPER_EFFORT, GRIPPER_EFFORT_MAX, GRIPPER_EFFORT_MIN, boolean, bounds, checked_degrees, integer,
    joint_limits, number, six, vector,
)
from robot_station.grav_urdf import UrdfDynamics

# Soft limits in degrees, aligned with fafu_robot_python/robot.cfg joints 1–6.
DEFAULT_LIMITS = (
    (-140.688, 148.140),
    (0.0, 180.0),
    (-0.036, 205.0),
    (-124.956, 90.972),
    (-87.228, 72.972),
    (-95.004, 90.540),
)

DEFAULT_GRIPPER_LIMITS = (8.0, 75.0)
# M7 的 Nm 换算由已加载扩展中的型号表提供，配置和设备动作只传 raw。

# Conservative slider box around the follower workspace (home tool ≈ 0.25, 0, 0.17 m).
CART_XYZ_LIMITS = ((-0.30, 0.75), (-0.55, 0.55), (-0.20, 0.70))
CART_RPY_LIMITS_DEG = ((-180.0, 180.0), (-180.0, 180.0), (-180.0, 180.0))


def checked_cartesian_pose(xyz_m, rpy_deg):
    """用户下发的绝对目标不可改成滑块范围内的另一个位姿。"""
    def triplet(values, limits, name):
        return [number(x, f"{name}第{i}项", lo=lo, hi=hi)
                for i, (x, (lo, hi)) in enumerate(zip(vector(values, 3, name), limits), 1)]

    return (triplet(xyz_m, CART_XYZ_LIMITS, "笛卡尔位置 m"),
            triplet(rpy_deg, CART_RPY_LIMITS_DEG, "姿态角 °"))


def clip_cart_xyz(xyz: Sequence[float]) -> list[float]:
    out: list[float] = []
    for i, raw in enumerate(vector(xyz, 3, "xyz")):
        lo, hi = CART_XYZ_LIMITS[i]
        out.append(max(lo, min(hi, raw)))
    return out


def clip_cart_rpy_deg(rpy_deg: Sequence[float]) -> list[float]:
    out: list[float] = []
    for i, raw in enumerate(vector(rpy_deg, 3, "rpy_deg")):
        lo, hi = CART_RPY_LIMITS_DEG[i]
        out.append(max(lo, min(hi, raw)))
    return out

# (origin xyz metres, axis) for revolute joints 1–6. Keep in sync with arm3d.js.
URDF_JOINTS: tuple[tuple[tuple[float, float, float], tuple[float, float, float]], ...] = (
    ((0.0, 0.0, 0.0584), (0.0, 0.0, 1.0)),
    ((0.018199, 0.0, 0.053), (0.0, 1.0, 0.0)),
    ((-0.26, 0.0, 0.0), (0.0, -1.0, 0.0)),
    ((0.23, 0.0, 0.06), (0.0, -1.0, 0.0)),
    ((0.07, 0.0, 0.036319), (0.0, 0.0, -1.0)),
    ((0.02345, 0.0, -0.039), (1.0, 0.0, 0.0)),
)
URDF_TOOL_XYZ = (0.165, 0.0, 0.0)


Mat3 = list[list[float]]
Vec3 = list[float]


def _clip_deg(i: int, deg: float, limits: tuple[tuple[float, float], ...] = DEFAULT_LIMITS) -> float:
    lo, hi = limits[i]
    return max(lo, min(hi, deg))


def clip_rad(
    q_rad: list[float],
    limits: tuple[tuple[float, float], ...] | list[tuple[float, float]] = DEFAULT_LIMITS,
) -> list[float]:
    valid_limits = joint_limits(limits)
    return [math.radians(_clip_deg(i, math.degrees(raw), valid_limits))
            for i, raw in enumerate(six(q_rad))]


def _eye() -> Mat3:
    return [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]


def _mmul(a: Mat3, b: Mat3) -> Mat3:
    return [
        [
            a[i][0] * b[0][j] + a[i][1] * b[1][j] + a[i][2] * b[2][j]
            for j in range(3)
        ]
        for i in range(3)
    ]


def _mv(r: Mat3, v: Sequence[float]) -> Vec3:
    return [
        r[0][0] * v[0] + r[0][1] * v[1] + r[0][2] * v[2],
        r[1][0] * v[0] + r[1][1] * v[1] + r[1][2] * v[2],
        r[2][0] * v[0] + r[2][1] * v[1] + r[2][2] * v[2],
    ]


def _add(a: Sequence[float], b: Sequence[float]) -> Vec3:
    return [float(a[0]) + float(b[0]), float(a[1]) + float(b[1]), float(a[2]) + float(b[2])]


def _rot_axis(axis: Sequence[float], ang: float) -> Mat3:
    x, y, z = float(axis[0]), float(axis[1]), float(axis[2])
    n = math.sqrt(x * x + y * y + z * z) or 1.0
    x, y, z = x / n, y / n, z / n
    c = math.cos(ang)
    s = math.sin(ang)
    C = 1.0 - c
    return [
        [c + x * x * C, x * y * C - z * s, x * z * C + y * s],
        [y * x * C + z * s, c + y * y * C, y * z * C - x * s],
        [z * x * C - y * s, z * y * C + x * s, c + z * z * C],
    ]


def rpy_to_matrix(rpy: Sequence[float]) -> Mat3:
    """R = Rz(yaw) Ry(pitch) Rx(roll), same convention as pinocchio rpyToMatrix."""
    roll, pitch, yaw = vector(rpy, 3, "欧拉角")
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    rx: Mat3 = [[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]]
    ry: Mat3 = [[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]]
    rz: Mat3 = [[cy, -sy, 0.0], [sy, cy, 0.0], [0.0, 0.0, 1.0]]
    return _mmul(rz, _mmul(ry, rx))


def matrix_to_rpy(r: Mat3) -> Vec3:
    """Match robot_station.adapters.fafu_arm.rotation_to_rpy / pinocchio matrixToRpy."""
    r02 = r[2][0]
    sy = math.hypot(r[2][1], r[2][2])
    if sy > 1e-6:
        roll = math.atan2(r[2][1], r[2][2])
        pitch = math.atan2(-r02, sy)
        yaw = math.atan2(r[1][0], r[0][0])
    else:
        roll = math.atan2(-r[1][2], r[1][1])
        pitch = math.atan2(-r02, sy)
        yaw = 0.0
    return [roll, pitch, yaw]


def as_rotation(ori: Any, *, is_euler: bool = False, is_radians: bool = True) -> Mat3:
    """Accept None, RPY triple, or 3×3 matrix (list / tuple / ndarray)."""
    boolean(is_euler, "欧拉角选项")
    boolean(is_radians, "角度单位")
    if ori is None:
        return _eye()
    if not is_euler:
        try:
            rows = list(ori)
        except TypeError as exc:
            raise ValueError("姿态格式错误") from exc
        if len(rows) == 3 and hasattr(rows[0], "__len__"):
            mat = [vector(row, 3, "旋转矩阵") for row in rows]
            # 禁止缩放、剪切、镜像或无效数据伪装成旋转矩阵。
            if (any(abs(math.hypot(*row) - 1) > 1e-5 for row in mat)
                    or math.dist(_cross(mat[0], mat[1]), mat[2]) > 1e-5
                    or abs(sum(x*y for x, y in zip(mat[0], mat[1]))) > 1e-5):
                raise ValueError("无效旋转矩阵")
            return mat
    seq = vector(ori, 3, "姿态")
    return rpy_to_matrix(seq if is_radians else [math.radians(x) for x in seq])


def forward_pose(q_rad: Sequence[float], *, model: UrdfDynamics | None = None) -> tuple[Vec3, Mat3, Vec3]:
    """Return (xyz metres, 3×3 rotation, rpy radians) of tool_link in base_link."""
    p, r = _fk_raw(q_rad, model=model)[:2]
    return p, r, matrix_to_rpy(r)


def joint_frames(q_rad, joints):
    """按 J1 至 J6 顺序返回基坐标系下的关节原点、旋转轴和子连杆姿态。"""
    q = six(q_rad, "关节角 rad")
    if len(joints) != 6:
        raise ValueError("计算关节变换需要完整六轴")
    r = _eye()
    p = [0., 0., 0.]
    for theta, (xyz, axis) in zip(q, joints):
        p = _add(p, _mv(r, xyz))
        direction = _mv(r, axis)
        r = _mmul(r, _rot_axis(axis, theta))
        yield p, direction, r


def _fk_raw(q_rad: Sequence[float], *, model: UrdfDynamics | None = None) -> tuple[Vec3, Mat3, list[Vec3], list[Vec3]]:
    chain = model.joints if model else URDF_JOINTS
    origins, axes = [], []
    for p, direction, r in joint_frames(q_rad, chain):
        origins.append(p)
        axes.append(direction)
    p = _add(p, _mv(r, model.tool_xyz if model else URDF_TOOL_XYZ))
    if model and any(model.tool_rpy):
        r = _mmul(r, rpy_to_matrix(model.tool_rpy))
    return p, r, origins, axes


def geometric_jacobian(q_rad: Sequence[float], *, model: UrdfDynamics | None = None) -> tuple[list[list[float]], Vec3, Mat3]:
    """World-frame geometric Jacobian of tool_link (6×6)."""
    p_ee, r_ee, origins, axes = _fk_raw(q_rad, model=model)
    jac = [[0.0] * 6 for _ in range(6)]
    for i in range(6):
        vx, vy, vz = _cross(axes[i], [p_ee[0] - origins[i][0], p_ee[1] - origins[i][1], p_ee[2] - origins[i][2]])
        jac[0][i], jac[1][i], jac[2][i] = vx, vy, vz
        jac[3][i], jac[4][i], jac[5][i] = axes[i]
    return jac, p_ee, r_ee


def forward(q_rad: list[float]) -> tuple[list[float], list[float]]:
    """Return (xyz metres, rpy radians) from 6 joint radians (URDF tool_link)."""
    xyz, _rot, rpy = forward_pose(q_rad)
    return xyz, rpy


def apply_delta_pose(
    xyz: Sequence[float],
    rot: Any,
    dxyz: Sequence[float],
    drpy_rad: Sequence[float],
) -> tuple[Vec3, Mat3]:
    """Translate in base frame; right-multiply Rx, Ry, Rz (SDK keyboard convention)."""
    r = as_rotation(rot, is_euler=False, is_radians=True)
    xyz = vector(xyz, 3, "笛卡尔位置")
    dxyz = vector(dxyz, 3, "平移增量")
    drpy_rad = vector(drpy_rad, 3, "旋转增量")
    out = vector([x + dx for x, dx in zip(xyz, dxyz)], 3, "目标位置")
    for i, axis in enumerate(((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))):
        ang = drpy_rad[i]
        if abs(ang) > 1e-12:
            r = _mmul(r, _rot_axis(axis, ang))
    return out, r


def xyz_err(a: Sequence[float], b: Sequence[float]) -> float:
    return math.dist(vector(a, 3, "实测位置"), vector(b, 3, "目标位置"))


# Explicit poses and rotation keys reject an ACK above this residual.
ORI_ACK_TOL_RAD = math.radians(3.0)
# A residual must also be small compared with what was asked for. Without this,
# a 2.9 deg request that solved nothing (seed returned unchanged) passed the
# absolute 3 deg check and looked like success. The floor must stay well below
# the smallest real command: the keyboard sends ~0.17 deg per 100 Hz tick
# (1.7 deg table value * 10 * dt), so a 0.5 deg floor would still hide a no-op.
ORI_MIN_TOL_RAD = math.radians(0.02)
POSE_PROGRESS_RATIO = 0.25
POSITION_TOL_M = .004


def position_ack_tol_m(requested_m: float) -> float:
    """平移目标也需实际取得进展。原地旋转时保留独立的位置漂移上限。"""
    distance = number(requested_m, "请求平移量", lo=0.)
    return min(POSITION_TOL_M, distance * POSE_PROGRESS_RATIO) if distance else POSITION_TOL_M


def orientation_error_rad(r_cur: Any, r_goal: Any) -> float:
    """Geodesic angle in radians between two rotations."""
    a = as_rotation(r_cur, is_euler=False)
    b = as_rotation(r_goal, is_euler=False)
    trace = 0.0
    for i in range(3):
        for k in range(3):
            trace += a[k][i] * b[k][i]
    cosine = max(-1.0, min(1.0, (trace - 1.0) * 0.5))
    return math.acos(cosine)


def interpolate_rotation(start, goal, t: float) -> Mat3:
    """沿两姿态的最短旋转插值。接近半周时用对称部分恢复旋转轴。"""
    a, b = as_rotation(start), as_rotation(goal)
    t = number(t, "插值比例", lo=0., hi=1.)
    if t == 0.:
        return a
    if t == 1.:
        return b
    angle = orientation_error_rad(a, b)
    if angle < 1e-10:
        return a
    relative = _mmul(b, [list(row) for row in zip(*a)])
    axis = [relative[2][1]-relative[1][2], relative[0][2]-relative[2][0], relative[1][0]-relative[0][1]]
    if math.pi - angle < 1e-5:
        i = max(range(3), key=lambda k: relative[k][k])
        # R + R^T - 2 cos(theta) I 的非零列平行于旋转轴。
        col = [relative[j][i] + relative[i][j] for j in range(3)]
        col[i] -= 2 * math.cos(angle)
        axis = [-x for x in col] if sum(x*y for x,y in zip(col, axis)) < 0 else col
    return _mmul(_rot_axis(axis, angle*t), a)


def orientation_ack_tol_rad(requested_rad: float) -> float:
    """Acceptable orientation residual for a solve that requested this angle.

    ``min(3 deg, max(0.02 deg, 25% of the request))``: the tiny floor only
    absorbs solver noise. It must stay below the smallest real command (the
    keyboard's ~0.17 deg tick), otherwise "did not move" would still pass.
    Large requests keep the original 3 deg absolute accuracy.
    """
    requested = number(requested_rad, "请求旋转量", lo=0.)
    return min(ORI_ACK_TOL_RAD, max(ORI_MIN_TOL_RAD, POSE_PROGRESS_RATIO * requested))


def step_cartesian(
    q_rad: Sequence[float],
    dxyz: Sequence[float],
    drpy_rad: Sequence[float],
    *,
    damping: float = 0.05,
    max_dq: float = 0.12,
    model: UrdfDynamics | None = None,
    limits: Sequence[tuple[float, float]] = DEFAULT_LIMITS,
) -> list[float] | None:
    """One damped Jacobian step for keyboard teleop. Fast enough for the 100 Hz writer."""
    q = six(q_rad, "跟随起点")
    checked_degrees(list(map(math.degrees, q)), joint_limits(limits), "跟随起点")
    if min(number(damping, "阻尼"), number(max_dq, "步长")) <= 0:
        raise ValueError("阻尼和步长必须为正")
    jac, p, r = geometric_jacobian(q, model=model)
    xyz_g, r_g = apply_delta_pose(p, r, dxyz, drpy_rad)
    err = _task_error(p, r, xyz_g, r_g, 1.0)
    dq = _dls_step(jac, err, damping)
    if dq is None:
        return None
    nrm = math.sqrt(sum(v * v for v in dq))
    if nrm > max_dq and nrm > 1e-12:
        dq = [v * (max_dq / nrm) for v in dq]
    nxt = clip_rad([q[i] + dq[i] for i in range(6)], limits)
    p2, _r2, _ = forward_pose(nxt, model=model)
    if xyz_err(p2, xyz_g) > xyz_err(p, xyz_g) + 1e-4:
        return None
    return nxt


def _cross(a: Sequence[float], b: Sequence[float]) -> Vec3:
    return [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]


def _rot_err_world(r_cur: Mat3, r_goal: Mat3) -> Vec3:
    rt = [[r_cur[j][i] for j in range(3)] for i in range(3)]
    re = _mmul(r_goal, rt)
    return [
        0.5 * (re[2][1] - re[1][2]),
        0.5 * (re[0][2] - re[2][0]),
        0.5 * (re[1][0] - re[0][1]),
    ]


def _task_error(p: Sequence[float], r: Mat3, p_goal: Sequence[float], r_goal: Mat3, ori_weight: float) -> list[float]:
    err = [float(p_goal[i]) - float(p[i]) for i in range(3)]
    w = _rot_err_world(r, r_goal)
    return err + [ori_weight * w[0], ori_weight * w[1], ori_weight * w[2]]


def _solve6(a: list[list[float]], b: Sequence[float]) -> list[float] | None:
    n = 6
    m = [row[:] + [float(b[i])] for i, row in enumerate(a)]
    for i in range(n):
        piv = i
        best = abs(m[i][i])
        for r in range(i + 1, n):
            val = abs(m[r][i])
            if val > best:
                best = val
                piv = r
        if best < 1e-14:
            return None
        m[i], m[piv] = m[piv], m[i]
        div = m[i][i]
        for c in range(i, n + 1):
            m[i][c] /= div
        for r in range(n):
            if r == i:
                continue
            fac = m[r][i]
            if fac == 0.0:
                continue
            for c in range(i, n + 1):
                m[r][c] -= fac * m[i][c]
    return [m[i][n] for i in range(n)]


def _dls_step(j: list[list[float]], err: Sequence[float], damping: float) -> list[float] | None:
    # dq = J^T (J J^T + λ² I)^{-1} err  (world-frame J; caller adds dq)
    jjt = [[0.0] * 6 for _ in range(6)]
    for r in range(6):
        for c in range(6):
            s = 0.0
            for k in range(6):
                s += j[r][k] * j[c][k]
            jjt[r][c] = s
            if r == c:
                jjt[r][c] += damping * damping
    alpha = _solve6(jjt, err)
    if alpha is None:
        return None
    dq = [0.0] * 6
    for i in range(6):
        s = 0.0
        for r in range(6):
            s += j[r][i] * alpha[r]
        dq[i] = s
    return dq


def inverse(
    xyz: list[float],
    rpy_rad: list[float] | Sequence[Sequence[float]] | None = None,
    seed_rad: list[float] | None = None,
    *,
    rotation: Any = None,
    is_euler: bool = True,
    is_radians: bool = True,
    max_iter: int = 80,
    adaptive_damping: bool = True,
    eps: float = 1e-4,
    damping: float = 1e-2,
    ori_weight: float = 1.0,
    model: UrdfDynamics | None = None,
    limits: Sequence[tuple[float, float]] = DEFAULT_LIMITS,
) -> list[float] | None:
    """Damped least-squares IK on the URDF chain. None if it does not converge.

    ``ori_weight=0`` solves position only (keyboard translations near a
    singularity). Geometric Jacobian is world-frame, matching ``apply_delta_pose``.
    """
    x, y, z = vector(xyz, 3, "目标位置")
    boolean(is_euler, "欧拉角选项")
    boolean(is_radians, "角度单位")
    boolean(adaptive_damping, "自适应阻尼")
    if type(max_iter) is not int or max_iter < 1:
        raise ValueError("逆解迭代次数必须是正整数")
    if number(eps, "误差容限") <= 0:
        raise ValueError("误差容限必须为正")
    damping = number(damping, "阻尼", lo=0)
    ow = number(ori_weight, "姿态权重", lo=0)
    if rotation is not None:
        r_goal = as_rotation(rotation, is_euler=is_euler, is_radians=is_radians)
    else:
        r_goal = as_rotation(rpy_rad, is_euler=True, is_radians=True)
    seed = seed_rad if seed_rad is not None else [0.0, math.radians(40.0), math.radians(40.0), 0.0, 0.0, 0.0]
    if seed_rad is None:
        q = clip_rad(seed, limits)
    else:
        q = six(seed, "逆解初始角")
        checked_degrees(list(map(math.degrees, q)), joint_limits(limits), "逆解初始角")
    q_seed = list(q)
    p_goal = [x, y, z]
    ori_tol = ORI_ACK_TOL_RAD
    if ow >= 1e-9:
        _p_seed, r_seed, _rpy_seed = forward_pose(q_seed, model=model)
        ori_tol = orientation_ack_tol_rad(orientation_error_rad(r_seed, r_goal))
    best_q = list(q)
    best_pos = 1e9
    for _ in range(max_iter):
        jac, p, r = geometric_jacobian(q, model=model)
        err = _task_error(p, r, p_goal, r_goal, ow)
        pos_n = math.sqrt(err[0] * err[0] + err[1] * err[1] + err[2] * err[2])
        nrm = math.sqrt(sum(v * v for v in err))
        if pos_n < best_pos:
            best_pos = pos_n
            best_q = list(q)
        if nrm < eps and (ow < 1e-9 or orientation_error_rad(r, r_goal) <= ori_tol):
            return clip_rad(q, limits)
        if ow < 1e-9:
            for row in range(3, 6):
                for col in range(6):
                    jac[row][col] = 0.0
        else:
            for row in range(3, 6):
                for col in range(6):
                    jac[row][col] *= ow
        lam = damping * (1.0 + 1.0 / (nrm + 0.1)) if adaptive_damping else damping
        dq = _dls_step(jac, err, lam)
        if dq is None:
            break
        step = math.sqrt(sum(v * v for v in dq))
        if step > 0.35:
            dq = [v * (0.35 / step) for v in dq]
        q = clip_rad([q[i] + dq[i] for i in range(6)], limits)
    # Position-only solves may stop on XYZ. A 6D solve that never converged
    # must not report success just because the seed already matches position.
    if best_pos <= 0.001 and ow < 1e-9:
        return clip_rad(best_q, limits)
    if best_pos <= 0.001 and ow >= 1e-9:
        _p_best, r_best, _rpy_best = forward_pose(best_q, model=model)
        if orientation_error_rad(r_best, r_goal) <= ori_tol:
            return clip_rad(best_q, limits)
    return None


def inverse_with_fallback(
    xyz: list[float],
    rpy_rad: list[float] | Sequence[Sequence[float]] | None = None,
    seed_rad: list[float] | None = None,
    **kwargs: Any,
) -> list[float] | None:
    """仅纯平移可用位置解补充候选，仍须满足正解误差上限。"""
    kwargs.pop("ori_weight", None)
    kwargs.pop("use_tracik", None)
    kwargs.setdefault("max_iter", 24)
    solved = inverse(xyz, rpy_rad, seed_rad, ori_weight=1., **kwargs)
    if solved is not None or seed_rad is None:
        return solved
    model = kwargs.get("model")
    origin, initial, _ = forward_pose(seed_rad, model=model)
    rot = kwargs.get("rotation")
    target = (as_rotation(rpy_rad, is_euler=True) if rot is None else
              as_rotation(rot, is_euler=kwargs.get("is_euler", True), is_radians=kwargs.get("is_radians", True)))
    if orientation_error_rad(initial, target) > 1e-7:
        return None
    candidate = inverse(xyz, rpy_rad, seed_rad, ori_weight=0., **kwargs)
    if candidate is None:
        return None
    pos, actual, _ = forward_pose(candidate, model=model)
    if (xyz_err(pos, xyz) > position_ack_tol_m(xyz_err(origin, xyz))
            or orientation_error_rad(actual, target) > ORI_ACK_TOL_RAD):
        return None
    return candidate


def _configuration(path: str | Path | None) -> dict[str, str]:
    """离线展示和仿真无需启动原生扩展，启动真机前再与 SDK 的解析结果比对。"""
    if not path or str(path).startswith("sim:"):
        return {}
    known = {"port", "baudrate", "pos_unit", "motor_ids", "control_rate_hz", "max_torque_raw",
             "gripper_max_torque_raw", "use_async_rx", "trajectory_dt_s"}
    values: dict[str, str] = {}
    for lineno, line in enumerate(Path(path).read_text(encoding="utf-8-sig").splitlines(), 1):
        line = line.split("#", 1)[0].split(";", 1)[0].strip()
        if not line:
            continue
        key, separator, value = line.partition("=")
        key = key.lower().strip()
        if not separator or not key or not value.strip() or key in values or "\0" in line:
            raise ValueError(f"配置第 {lineno} 行格式无效或键重复")
        if key not in known and not re.fullmatch(r"(?:limits|motor_type)\.[1-7]", key):
            raise ValueError(f"配置第 {lineno} 行含未知键 {key}")
        values[key] = value.strip()
    has_m7 = ("limits.7" in values or "motor_type.7" in values
              or any(re.fullmatch(r"\+?0*7", item)
                     for item in re.split(r"[,\s]+", values.get("motor_ids", ""))))
    if has_m7 and "gripper_max_torque_raw" not in values:
        raise ValueError("含 M7 的配置必须明确 gripper_max_torque_raw")
    return values


def load_cfg_limits(
    cfg_path: str | Path | None,
    n: int = 6,
) -> tuple[list[tuple[float, float]], tuple[float, float]]:
    """配置单位与 RobotConfig 一致，未指定 pos_unit 时为圈，站控始终使用度。"""
    if n != 6:
        raise ValueError("配置必须为六轴")
    config = _configuration(cfg_path)
    if not config:
        if cfg_path and not str(cfg_path).startswith("sim:"):
            raise ValueError("配置为空")
        return list(DEFAULT_LIMITS), DEFAULT_GRIPPER_LIMITS
    units = {"turns": 360.0, "turn": 360.0, "degrees": 1.0, "degree": 1.0, "deg": 1.0,
             "radians": 180.0 / math.pi, "radian": 180.0 / math.pi, "rad": 180.0 / math.pi}
    factor = units.get(config.get("pos_unit", "turns").lower())
    if factor is None:
        raise ValueError("配置单位未知")
    found = {}
    for key, raw in config.items():
        if not key.startswith("limits."):
            continue
        parts = re.split(r"\s*,\s*|\s+", raw)
        if not re.fullmatch(r"limits\.[1-7]", key) or len(parts) != 2:
            raise ValueError(f"{key} 限位格式错误")
        found[int(key[-1])] = bounds([float(x) * factor for x in parts], key)
    if not set(range(1, 7)).issubset(found):
        raise ValueError("必须完整配置 J1–J6 限位")
    return [found[i] for i in range(1, 7)], found.get(7, DEFAULT_GRIPPER_LIMITS)


def clip_gripper_effort(raw: Any, default: int = DEFAULT_GRIPPER_EFFORT) -> int:
    try:
        value = int(raw)
    except (TypeError, ValueError):
        value = int(default)
    return max(GRIPPER_EFFORT_MIN, min(GRIPPER_EFFORT_MAX, value))


def load_gripper_effort(
    cfg_path: str | Path | None,
    default: int = DEFAULT_GRIPPER_EFFORT,
) -> int:
    """显式非法配置必须报错，不能改用新的力矩指令。"""
    raw = _configuration(cfg_path).get("gripper_max_torque_raw")
    if raw is not None and not re.fullmatch(r"[+]?[0-9]+", raw):
        raise ValueError("夹爪力矩配置必须为正整数")
    return integer(int(raw) if raw is not None else default, "夹爪力矩配置",
                   lo=GRIPPER_EFFORT_MIN, hi=GRIPPER_EFFORT_MAX)
