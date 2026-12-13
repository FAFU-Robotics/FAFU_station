"""六轴重力载荷、补偿和阻抗计算。

用同一套关节变换计算广义重力。势能梯度 dU/dq 是静态保持所需力矩，
重力在关节上产生的物理载荷则为 -dU/dq。角度使用 rad，力矩使用 N·m。
"""
from __future__ import annotations

import math

from typing import Sequence

from robot_station.adapters.fafu_kin import URDF_JOINTS, _add, _cross, _mv, joint_frames
from robot_station.control_data import boolean, number, six, vector

# Child-link inertial of joint1..joint6 in each link frame (fafu_baseV1.urdf).
# tool_link has no inertial; extra payload belongs on link6.
LINK_MASS: tuple[float, ...] = (
    0.28101551,
    1.5165092,
    0.66917784,
    0.30780516,
    0.23711139,
    0.40,
)
LINK_COM: tuple[tuple[float, float, float], ...] = (
    (0.00278873, -0.00094387, 0.02491842),
    (-0.12936212, -0.00213339, 7.183e-05),
    (0.16343103, -0.00164646, 0.05337427),
    (0.05240131, -0.00055249, 0.04094177),
    (0.00303007, 8.509e-05, -0.03624079),
    (0.06704625, 0.00051731, 1.674e-05),
)

GRAVITY_VEC: tuple[float, float, float] = (0.0, 0.0, -9.81)
TAU_LIMIT_NM: tuple[float, ...] = (15.0, 30.0, 30.0, 15.0, 5.0, 5.0)

# SDK test_fafu_motion_interactive teach Fc / Fv (official 5_record_trajectory).
FRICTION_FC: tuple[float, ...] = (0.15, 0.12, 0.12, 0.12, 0.04, 0.04)
FRICTION_FV: tuple[float, ...] = (0.05, 0.05, 0.05, 0.03, 0.02, 0.02)
FRICTION_VEL_EPS = 0.02
TEACH_RATE_HZ = 100.0
# Brief software Kd at Gravity / Gra+Fri entry. Official apply_compensation_torque
# damping_kd has no firmware effect; subtract kd*v here, then fade to 0.
GRAV_START_DAMP_KD = 1.5
GRAV_START_DAMP_S = 0.50
GRAV_START_DAMP_HOLD_S = 0.12
GRAV_START_DAMP_SETTLE = 0.08

# SDK start_gravity_compensation 6-DoF impedance net (Nm/rad, Nm·s/rad, Nm/(rad·s)).
IMPEDANCE_K: tuple[float, ...] = (1.5, 8.0, 10.0, 10.0, 1.5, 1.5)
IMPEDANCE_B: tuple[float, ...] = (0.4, 0.4, 0.6, 0.8, 0.2, 0.2)
IMPEDANCE_I: tuple[float, ...] = (0.0, 2.5, 3.5, 6.0, 0.0, 0.0)
I_CLAMP_NM = 3.0
# SDK docs say 0.15 rev/s; get_joint_velocities() is rad/s. 0.15 rad/s (~9°/s)
# treats gravity sag as a hand-drag, zeros K/I, and the arm walks down.
MOVE_VEL_THRESH_REV_S = 0.15
MOVE_VEL_THRESH = MOVE_VEL_THRESH_REV_S * math.tau
DRAG_ENTER_S = 0.08
DRAG_SETTLE_S = 0.25
REST_VEL_THRESH = 0.05


def _positive_table(values, name, *, allow_zero=False):
    result = six(values, name)
    if min(result) < 0 or (not allow_zero and min(result) == 0):
        raise ValueError(f"{name} 超出有效范围")
    return result


def gravity_torque(
    q_rad: Sequence[float],
    *,
    gravity: Sequence[float] = GRAVITY_VEC,
    masses: Sequence[float] | None = None,
    coms: Sequence[Sequence[float]] | None = None,
    joints: Sequence[tuple[Sequence[float], Sequence[float]]] | None = None,
) -> list[float]:
    """计算重力产生的六轴载荷。默认参数为 V1 参考模型，控制环显式传入选定模型。"""
    return [-value for value in _potential_gradient(q_rad, gravity, masses, coms, joints)]


def _potential_gradient(q_rad, gravity, masses, coms, joints):
    g = vector(gravity, 3, "重力向量")
    mass = _positive_table(masses, "质量 kg", allow_zero=True) if masses is not None else LINK_MASS
    coms = LINK_COM if coms is None else coms
    chain = URDF_JOINTS if joints is None else joints
    if len(coms) != 6 or len(chain) != 6:
        raise ValueError("质心和关节模型需要完整六轴")
    checked = []
    for i, (offset, direction) in enumerate(chain, 1):
        axis = vector(direction, 3, "关节轴")
        if not math.isclose(math.hypot(*axis), 1., abs_tol=1e-6):
            raise ValueError(f"J{i} 轴向量不是单位向量")
        checked.append((vector(offset, 3, "关节原点"), axis))

    frames = list(joint_frames(q_rad, checked))
    # 从末端递推子链的质量和一阶矩。各轴只处理一次，保留倾斜重力和非零质心。
    gradient, moment, total = [0.]*6, [0.]*3, 0.
    for i in reversed(range(6)):
        origin, axis, rotation = frames[i]
        com = _add(origin, _mv(rotation, vector(coms[i], 3, "质心")))
        total += mass[i]
        for k in range(3):
            moment[k] += mass[i]*com[k]
        arm = [moment[k] - total*origin[k] for k in range(3)]
        gradient[i] = sum(x*y for x, y in zip(axis, _cross(g, arm)))
    return six(gradient, "重力势能梯度")


def friction_torque(
    vel_rad_s: Sequence[float],
    *,
    fc: Sequence[float] = FRICTION_FC,
    fv: Sequence[float] = FRICTION_FV,
    vel_threshold: float = FRICTION_VEL_EPS,
) -> list[float]:
    """Coulomb + viscous, with a low-speed dead-band on the sign term."""
    v = six(vel_rad_s, "关节速度 rad/s")
    eps = number(vel_threshold, "摩擦阈值", lo=0)
    fc = _positive_table(fc, "库仑摩擦", allow_zero=True)
    fv = _positive_table(fv, "粘性摩擦", allow_zero=True)
    out = [0.0] * 6
    for i in range(6):
        vi = v[i]
        visc = fv[i] * vi
        if vi == 0.0 or abs(vi) < eps:
            out[i] = visc
        else:
            coul = fc[i] * (1.0 if vi > 0.0 else -1.0)
            out[i] = coul + visc
    return six(out, "摩擦力矩")


def startup_damping_kd(elapsed_s: float, max_abs_vel: float = 0.0) -> float:
    """Scalar Kd (Nm·s/rad). Full for a short hold, then fade; 0 after ``GRAV_START_DAMP_S``.

    If motion has already settled after the hold, drop to 0 so the loop
    returns to pure ``G(q)`` without waiting out the whole window.
    """
    t = max(0.0, number(elapsed_s, "启动时间"))
    max_abs_vel = number(max_abs_vel, "关节速度 rad/s")
    if t >= GRAV_START_DAMP_S:
        return 0.0
    if t >= GRAV_START_DAMP_HOLD_S and abs(float(max_abs_vel)) < GRAV_START_DAMP_SETTLE:
        return 0.0
    return GRAV_START_DAMP_KD * (1.0 - t / GRAV_START_DAMP_S)


def apply_vel_damping(
    tau: Sequence[float],
    vel_rad_s: Sequence[float],
    kd: float,
) -> list[float]:
    """计算 tau - kd * v。阻尼系数必须是非负有限数。"""
    gain = number(kd, "阻尼系数", lo=0)
    # 纯代数辅助函数允许任意同维度向量，进入实际控制链仍须经过 six。
    n = len(tau)
    values = vector(tau, n, "力矩")
    speeds = vector(vel_rad_s, n, "速度")
    return vector([t - gain * v for t, v in zip(values, speeds)], n, "阻尼后力矩")


def clip_tau(tau: Sequence[float], limit: Sequence[float] = TAU_LIMIT_NM) -> list[float]:
    values = six(tau, "补偿力矩")
    limits = _positive_table(limit, "力矩上限")
    return [max(-cap, min(cap, x)) for x, cap in zip(values, limits)]


def lead_through_step(
    q: Sequence[float],
    vel: Sequence[float],
    dt: float,
    q_des: list[float],
    integ: list[float],
    dragging: list[bool],
    fast_time: list[float],
    slow_time: list[float],
    *,
    hold_on_release: bool = True,
    move_vel_thresh: float = MOVE_VEL_THRESH,
    enter_time: float = DRAG_ENTER_S,
    settle_time: float = DRAG_SETTLE_S,
    rest_thresh: float = REST_VEL_THRESH,
) -> list[bool]:
    """SDK ``hold_on_release`` debounce: drag follows ``q``, then lock.

    Returns per-joint hold mask (``True`` = integrate / spring toward ``q_des``).
    """
    q, vel = six(q), six(vel, "关节速度 rad/s")
    states = (q_des, integ, dragging, fast_time, slow_time)
    if (any(type(items) is not list or len(items) != 6 for items in states)
            or len(set(map(id, states))) != len(states)):
        raise ValueError("拖动状态需要五个独立的六轴列表")
    target, integral = six(q_des, "阻抗姿态"), six(integ, "积分项")
    flags = [boolean(x, "拖动标记") for x in dragging]
    fast = _positive_table(fast_time, "拖动计时", allow_zero=True)
    slow = _positive_table(slow_time, "稳定计时", allow_zero=True)
    step = number(dt, "控制周期", lo=0)
    move = number(move_vel_thresh, "拖动速度", lo=0)
    enter = number(enter_time, "拖动确认时间", lo=0)
    settle = number(settle_time, "稳定确认时间", lo=0)
    rest = number(rest_thresh, "静止速度", lo=0)
    if not boolean(hold_on_release, "松手保持"):
        return [abs(value) < rest for value in vel]

    for i, speed in enumerate(vel):
        if abs(speed) > move:
            fast[i], slow[i] = number(fast[i]+step, "拖动计时"), 0.
            if fast[i] >= enter:
                flags[i] = True
        else:
            slow[i], fast[i] = number(slow[i]+step, "稳定计时"), 0.
            if slow[i] >= settle:
                flags[i] = False
        if flags[i]:
            target[i], integral[i] = q[i], 0.
    for destination, value in zip(states, (target, integral, flags, fast, slow)):
        destination[:] = value
    return [not flag for flag in flags]


def compensation_torque(
    q_rad: Sequence[float],
    vel_rad_s: Sequence[float] | None = None,
    *,
    friction: bool = False,
    tau_limit: Sequence[float] = TAU_LIMIT_NM,
    masses: Sequence[float] | None = None,
    coms: Sequence[Sequence[float]] | None = None,
    joints: Sequence[tuple[Sequence[float], Sequence[float]]] | None = None,
) -> list[float]:
    """保持与摩擦补偿按轴相加，最后应用当前模型力矩限制。"""
    friction = boolean(friction, "启用摩擦补偿")
    if vel_rad_s is not None or friction:
        vel_rad_s = six(vel_rad_s, "关节速度 rad/s")
    tau = _potential_gradient(q_rad, GRAVITY_VEC, masses, coms, joints)
    if friction:
        tau = [x + y for x, y in zip(tau, friction_torque(vel_rad_s))]
    return clip_tau(tau, tau_limit)


class ImpedanceControl:
    """阻抗环只使用入环时的实测参考和本次会话的积分、滤波状态。"""
    def __init__(self, q, period):
        self.reference = six(q, "阻抗进入姿态")
        self.period = number(period, "阻抗周期", lo=1e-6)
        self.integral = [0.] * 6
        self.filtered = [0.] * 6
        self.previous = None

    def step(self, q, v, compensation, dt, limits):
        q = six(q, "阻抗关节角")
        v = six(v, "阻抗关节速度")
        tau = six(compensation, "初始力矩")
        dt = number(dt, "阻抗间隔", lo=0)
        caps = _positive_table(limits, "阻抗力矩上限")
        filtered = [0.3*x + 0.7*y for x, y in zip(v, self.filtered)]
        integral = list(self.integral)
        for i, (k, b, ki) in enumerate(zip(IMPEDANCE_K, IMPEDANCE_B, IMPEDANCE_I)):
            error = self.reference[i] - q[i]
            tau[i] += k * error - b * filtered[i]
            if ki > 0:
                value = (integral[i] + error * dt if abs(v[i]) < REST_VEL_THRESH
                         else integral[i] * 0.95)
                limit = I_CLAMP_NM / ki
                integral[i] = max(-limit, min(limit, number(value, "积分项")))
                tau[i] += ki * integral[i]
        tau = clip_tau(tau, caps)
        if self.previous is not None:
            # 单拍变化量与硬限幅必须同时满足。无交集时拒绝该帧并保留前一拍状态。
            change = 40.0 * min(dt, self.period)
            for i, (target, last, cap) in enumerate(zip(tau, self.previous, caps)):
                lo, hi = max(-cap, last-change), min(cap, last+change)
                if lo > hi:
                    raise ValueError(f"J{i+1} 力矩上限与变化率限制冲突")
                value = number(last + 0.4*(target-last), "阻抗滤波力矩")
                tau[i] = max(lo, min(hi, value))
        self.previous = six(tau, "滤波力矩")
        self.filtered, self.integral = filtered, integral
        return list(self.previous)
