"""进程内控制器，仅读取内存状态，不连接设备。

只读模式拒绝运动。仿真模式使用站控选定的关节链、限位和工具配置。
位置跟随按控制拍更新，轨迹和夹爪按速度插补，不推断真实夹持及制动效果。
"""
from __future__ import annotations

import math
from collections import deque
from contextlib import contextmanager, nullcontext
from numbers import Real
import threading
import time
from types import SimpleNamespace
from typing import Any, Iterable

from robot_station.adapters.fafu_kin import (
    DEFAULT_GRIPPER_LIMITS,
    DEFAULT_LIMITS,
    forward_pose,
    inverse,
    as_rotation,
)

from robot_station.control_data import (
    DEFAULT_GRIPPER_EFFORT, boolean, checked_degrees, gripper_effort, integer, joint_limits, number, six, vector,
)
from robot_station.trajectory_data import MAX_FRAMES

MOTION_METHODS = frozenset(
    {
        "enable",
        "resume",
        "servo_start",
        "servo_end",
        "hold_position",
        "move_jntspace_path",
        "disable",
        "brake",
        "move_j",
        "teleport",
        "go_home",
        "open_gripper",
        "close_gripper",
        "gripper_control",
        "servo_j",
        "emergency_stop",
        "set_pos_vel_acc",
        "start_gravity_compensation",
        "gravity_compensation_step",
        "apply_compensation_torque",
        "grasp",
        "recover",
    }
)

# Same as SDK go_home: all zeros. J2 lower limit is 0°, so a negative seed is illegal.
_DEFAULT_Q_RAD = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
_READY_Q_RAD = [0.0, math.radians(40.0), math.radians(40.0), 0.0, 0.0, 0.0]
# 100 Hz servo_j is the next setpoint. Position teleop lands this tick so the
# 3D (q_deg) matches the command; Impedance still uses _speed_scale lag.
# UI "Speed" still applies to move_j / 发送位置, not to the servo stream.
# Live ServoOpts in fafu_arm.py cap real hardware at the UI speed envelope.
# Fake Position teleop still lands this tick (no mechanical hazard).
_SERVO_MAX_VEL = 10.0
_SERVO_MAX_STEP = 0.20
# Between SDK open (~0.3 turns/s) and close (~0.15 turns/s).
_GRIP_DEG_S = 90.0


class FakeMotorState:
    def __init__(self, fault: int = 0, mode: int = 0, torque: int = 0, position: float = 0.0) -> None:
        self.fault = int(fault)
        self.mode = int(mode)
        self.position = float(position)
        self.velocity = 0.0
        self.torque = int(torque)
        self.online = True
        self.id = None
        self.valid_mask = 31
        self.field_seq = [1] * 5
        self.field_rx_s = [time.perf_counter()] * 5
        self.age = 0.0

    def field_age_ms(self, mask: int) -> float:
        return self.age

    def field_ages_ms(self) -> tuple[float, ...]:
        return (self.age,) * 5


class FakeFafuController:
    """Stand-in for FafuRobotController. Records calls; motion is opt-in."""

    # 明确声明模拟来源，避免 __getattr__ 为版本标志生成一个“禁用方法”。
    feedback_api = None
    last: FakeFafuController | None = None

    def __init__(self, cfg_path: str, **kwargs: Any) -> None:
        self.cfg_path = cfg_path
        self.allow_motion = boolean(kwargs.pop("allow_motion", False), "allow_motion")
        # True: Gravity is UI teach (teleport). False: blocking compensation loop like the SDK.
        self.sim_teach = True
        self.kwargs = dict(kwargs)
        self.calls: list[str] = []
        self.dyn_ready = False
        self.mode_results = {}
        self.urdf_path = ""
        self._kin_model = None
        self._model_update = self._model_owner = None
        self.servo_opts: Any = None
        self.closed = False
        self.state = SimpleNamespace(value="CONNECTED")
        self.joint_motor_ids = [1, 2, 3, 4, 5, 6]
        self.num_joints = 6
        self.is_enabled = False
        self.is_servoing = False
        self.is_gravity_compensating = False
        self.q_rad = list(_DEFAULT_Q_RAD)
        self._tgt_rad = list(_DEFAULT_Q_RAD)
        self._spd_rad_s = math.radians(40.0)
        self._max_step_rad = _SERVO_MAX_STEP
        self._speed_scale = 1.0
        self._path: deque[list[float]] = deque()
        self._estopped = False
        self._braked = False
        self._mlock = threading.Lock()
        self._write_access = None
        self._generation = 0
        self._grip_generation = 0
        self._torque_scale = [1.] * 6
        self.v_rad_s = [0.0] * 6
        self.faults = [0] * 6
        self.gripper_open = True
        self.gripper_deg = float(DEFAULT_GRIPPER_LIMITS[1])
        self._grip_tgt_deg = float(self.gripper_deg)
        self.last_gripper_effort = None
        self._effort_limit = DEFAULT_GRIPPER_EFFORT
        self.gripper_torque_raw = 0
        self.gripper_velocity_deg_s = 0.0
        self.grip_confirmed: bool | None = None
        self._sample_seq = 0
        self.tau_raw = [0] * 6
        self.last_tau_nm: list[float] = [0.0] * 6
        self.last_damping_kd = 0.0
        self.last_grav_kwargs: dict[str, Any] = {}
        self._dyn_motor_models: list[str] | None = None
        self.limits_deg = [DEFAULT_LIMITS[i] for i in range(6)]
        self.gripper_limits_deg = DEFAULT_GRIPPER_LIMITS
        self._cfg = SimpleNamespace(motor_ids=[1, 2, 3, 4, 5, 6, 7], max_torque_raw=300)
        self._missing_motors: list[int] = []
        self._has_gripper = boolean(kwargs.get("has_gripper", True), "has_gripper")
        self._gripper_motor_id = integer(kwargs.get("gripper_motor_id", 7), "夹爪 ID", lo=7, hi=7)
        self._joint_motor_ids = [1, 2, 3, 4, 5, 6]
        if self.allow_motion:
            self.q_rad = list(_READY_Q_RAD)
            self._tgt_rad = list(self.q_rad)
        FakeFafuController.last = self
        if kwargs.get("auto_enable", True):
            raise AssertionError(
                f"模拟调试板要求 auto_enable=False，收到 {kwargs.get('auto_enable')!r}"
            )

    def _commit(self, generation=None, *, stopping=False):
        # 调用点已持有 _mlock。防止路径预检完成后跨越一次去使能、制动或模型交接。
        if self.closed or (generation is not None and generation != self._generation):
            raise RuntimeError("仿真会话已撤销")
        if self._model_owner is not None and not stopping:
            raise RuntimeError("模型更新尚未结束")
        return self._write_access.commit(self) if self._write_access is not None else nullcontext()

    def _note(self, name: str) -> None:
        self.calls.append(name)
        if len(self.calls) > 64:
            del self.calls[:-32]
        if name in MOTION_METHODS and not self.allow_motion:
            raise AssertionError(f"只读模拟禁止调用 {name}")

    def _require_motion(self, name: str) -> int:
        generation = self._generation
        self._note(name)
        if self.closed:
            raise RuntimeError("仿真连接已关闭")
        if self._estopped and name not in ("emergency_stop", "resume", "enable"):
            raise RuntimeError("仿真急停锁存中")
        return generation

    def _target_rad(self, values, is_radians, label="关节目标"):
        q = six(values, label)
        radians = boolean(is_radians, "角度单位")
        checked_degrees([math.degrees(x) for x in q] if radians else q, self.limits_deg, label)
        return q if radians else [math.radians(x) for x in q]

    def _require_joint_idle(self):
        if self.is_servoing or self.is_gravity_compensating:
            raise RuntimeError("伺服或重力环尚未退出")

    def _hold_measured(self):
        self.is_gravity_compensating = False
        # 调用方持有 _mlock。取消、接管和新请求都使旧动作的等待条件失效。
        self._generation += 1
        self._path.clear()
        self._tgt_rad = list(self.q_rad)
        self.v_rad_s = [0.0] * 6

    def _cancel_grip(self):
        self._grip_generation += 1
        self._grip_tgt_deg = self.gripper_deg
        self.gripper_velocity_deg_s = 0.

    def _discard_targets(self):
        self._hold_measured()
        self._cancel_grip()
        self.is_servoing = self.is_gravity_compensating = False
        self.is_enabled = False

    def get_joint_values(self, *, prefer_cache: bool = True) -> list[float]:
        self._note("get_joint_values")
        with self._mlock:
            return list(self.q_rad)

    def get_joint_velocities(self, *, prefer_cache: bool = True) -> list[float]:
        with self._mlock:
            return list(self.v_rad_s)

    def get_motor_states(self, *, prefer_cache: bool = True) -> dict[int, FakeMotorState]:
        with self._mlock:
            if self.closed:
                return {}
            mode = 0x0F if self._braked else (0x0A if self.is_enabled else 0x00)
            self._sample_seq += 1
            q, v = six(self.q_rad), six(self.v_rad_s)
            tau = six(self.tau_raw, "各轴力矩")
            states = {}
            for mid in self.joint_motor_ids:
                i = mid - 1
                state = FakeMotorState(fault=self.faults[i], torque=tau[i],
                                       position=q[i] / math.tau, mode=mode)
                state.velocity = v[i] / math.tau
                states[mid] = state
            if self._has_gripper:
                state = FakeMotorState(position=self.gripper_deg / 360.0,
                                       torque=self.gripper_torque_raw, mode=mode)
                state.velocity = self.gripper_velocity_deg_s / 360.0
                states[self._gripper_motor_id] = state
            for mid, state in states.items():
                state.id = mid
                state.field_seq = [self._sample_seq] * 5
            return {m: state for m, state in states.items() if m not in self._missing_motors}

    def cancel_gripper(self) -> bool:
        """模拟器可撤销在途目标，实机能否保持或撤销必须单独验证。"""
        self._note("cancel_gripper")
        with self._mlock:
            self._cancel_grip()
        return True

    def close_connection(self, **kwargs: Any) -> None:
        self._note("close_connection")
        with self._mlock:
            self._discard_targets()
            self.closed = True

    def enable(self, *, allow_motor_reset: bool = False) -> None:
        generation = self._require_motion("enable")
        if self.is_servoing:
            raise RuntimeError("enable 被拒绝: 机械臂正忙 (state=servoing)。")
        if list(self.joint_motor_ids) != list(range(1, 7)):
            raise RuntimeError("需要完整的六轴")
        if self._estopped:
            raise RuntimeError("请先解除急停")
        if set(self._missing_motors).intersection(self.joint_motor_ids) or any(self.faults):
            raise RuntimeError("存在离线或故障关节，不能使能")
        with self._mlock, self._commit(generation):
            self._require_joint_idle()
            self._target_rad(self.q_rad, True, "使能前实测")
            self._discard_targets()
            self._estopped = False
            self._braked = False
            self.is_enabled = True
            self.state = SimpleNamespace(value="idle")

    def disable(self) -> None:
        generation = self._require_motion("disable")
        with self._mlock, self._commit(generation, stopping=True):
            self._discard_targets()
            self._braked = False
            self.state = SimpleNamespace(value="disabled")

    def brake(self) -> None:
        self._require_motion("brake")
        with self._mlock:
            self._discard_targets()
            self._braked = True
            self.state = SimpleNamespace(value="braked")

    def emergency_stop(self) -> None:
        self._require_motion("emergency_stop")
        with self._mlock:
            self._discard_targets()
            self._estopped = self._braked = True
            self.state = SimpleNamespace(value="estop")

    def resume(self) -> None:
        generation = self._require_motion("resume")
        with self._mlock, self._commit(generation):
            self._discard_targets()
            self._estopped = False
            self._braked = True
            self.state = SimpleNamespace(value="braked")

    def recover(self, *, confirm: bool = False) -> bool:
        generation = self._require_motion("recover")
        if not boolean(confirm, "确认恢复") and self.state.value == "dead":
            raise RuntimeError("recover(confirm=True) required")
        with self._mlock, self._commit(generation):
            self._discard_targets()
            self.state = SimpleNamespace(value="braked")
            self._braked = True
        return True

    def hold_position(self) -> None:
        generation = self._require_motion("hold_position")
        with self._mlock, self._commit(generation):
            self._hold_measured()

    def teleport(self, joint_angles: Iterable[float], *, is_radians: bool = True) -> None:
        """Gravity teach: snap measured pose. Not a real SDK method."""
        generation = self._require_motion("teleport")
        q = self._target_rad(joint_angles, is_radians, "示教姿态")
        with self._mlock, self._commit(generation):
            self.q_rad = q
            self._hold_measured()

    def set_speed_scale(self, scale: float) -> None:
        self._speed_scale = number(scale, "仿真倍率", lo=.01, hi=1)
        if self.is_servoing:
            self._spd_rad_s, self._max_step_rad = self._servo_limits(self.servo_opts)

    def move_j(
        self,
        joint_angles: Iterable[float],
        *,
        is_radians: bool = True,
        speed: int = 50,
        block: bool = True,
        tolerance: float = 0.01,
        settle_timeout: float = 1.0,
    ) -> None:
        generation = self._require_motion("move_j")
        if not self.is_enabled:
            raise RuntimeError("仿真未使能")
        q = self._target_rad(joint_angles, is_radians)
        spd = self._path_speed(speed)
        boolean(block, "阻塞选项")
        tolerance = number(tolerance, "到位容差", lo=0.)
        timeout = number(settle_timeout, "到位超时", lo=0.)
        with self._mlock, self._commit(generation):
            self._require_joint_idle()
            self._generation += 1
            request = self._generation
            self._path.clear()
            self._tgt_rad = q
            self._spd_rad_s = spd
            duration = max(abs(a-b) for a,b in zip(self.q_rad, q)) / spd
        if block:
            for _ in range(math.ceil((duration + min(timeout, 60.)) * 100.) + 1):
                with self._mlock, self._commit(request):
                    if all(abs(actual-target) <= tolerance for actual, target in zip(self.q_rad, q)):
                        return
                self.step(.01, request=request)
            raise TimeoutError("仿真关节到位超时")

    def _path_speed(self, speed):
        percent = integer(speed, "路径速度", lo=1, hi=100)
        return (percent / 100.) * math.pi * self._speed_scale

    def go_home(self, *, speed: int = 20, block: bool = True) -> None:
        self._require_motion("go_home")
        self.move_j([0.0] * 6, is_radians=True, speed=speed, block=block)

    def _check_model_idle(self):
        self._require_joint_idle()
        if self.closed or self._path or (self.is_enabled and self.q_rad != self._tgt_rad):
            raise RuntimeError("连接已关闭或动作尚未结束，不能更新模型")

    @contextmanager
    def model_update(self):
        # 解析和持久化不占控制锁。只有创建事务的线程能填入候选值。
        with self._mlock:
            if self._model_owner is not None:
                raise RuntimeError("禁止并发或嵌套模型更新")
            self._check_model_idle()
            self._model_owner = threading.get_ident()
            self._model_update = {}
            self._generation += 1
        try:
            yield
            with self._mlock:
                if self.closed:
                    raise RuntimeError("仿真连接已关闭")
                self.__dict__.update(self._model_update)
        finally:
            with self._mlock:
                self._model_update = self._model_owner = None
                self._generation += 1

    def setup_dynamics(self, *args: Any, **kwargs: Any) -> None:
        self._note("setup_dynamics")
        generation = self._generation
        path = kwargs.get("urdf_path", args[0] if args else "")
        effort_limit = gripper_effort(kwargs.get("gripper_effort_limit", self._effort_limit))
        values = dict(dyn_ready=True, urdf_path=str(path or ""), _effort_limit=effort_limit)
        if kwargs.get("model") is not None:
            values.update(_kin_model=kwargs["model"], limits_deg=list(joint_limits(kwargs["limits_deg"])))
        with self._mlock:
            if generation != self._generation:
                raise RuntimeError("仿真会话已撤销")
            self._check_model_idle()
            if self._model_owner is not None:
                if self._model_owner != threading.get_ident():
                    raise RuntimeError("另一线程正在更新模型")
                self._model_update.update(values)
            else:
                self.__dict__.update(values)
                self._generation += 1

    def servo_start(self, opts: Any = None) -> None:
        generation = self._require_motion("servo_start")
        if not self.allow_motion:
            raise AssertionError("只读模拟禁止调用 servo_start")
        if not self.is_enabled:
            raise RuntimeError("仿真未使能")
        with self._mlock, self._commit(generation):
            self._require_joint_idle()
            self._target_rad(self.q_rad, True, "伺服启动姿态")
            velocity, step = self._servo_limits(opts)
            self._hold_measured()
            self.servo_opts = opts
            self._spd_rad_s, self._max_step_rad = velocity, step
            self.is_servoing = True
            self._path.clear()

    def _servo_limits(self, opts):
        vel = number(getattr(opts, "max_vel", _SERVO_MAX_VEL), "伺服速度")
        step = number(getattr(opts, "max_step_rad", _SERVO_MAX_STEP), "伺服步长")
        if min(vel, step) <= 0:
            raise ValueError("伺服速度和步长必须为正")
        return vel * self._speed_scale, step

    def servo_j(self, target_angles: Iterable[float]) -> bool:
        generation = self._require_motion("servo_j")
        if not self.is_servoing:
            raise RuntimeError("仿真未开始 servo 会话")
        q = self._target_rad(target_angles, True, "伺服目标")
        with self._mlock, self._commit(generation):
            self._spd_rad_s, self._max_step_rad = self._servo_limits(self.servo_opts)
            self._tgt_rad = q
            # Position teleop: this tick's command is plant state. Extra
            # max_vel crawl on top of 100 Hz setpoints is software delay.
            if self._speed_scale >= 0.99:
                self.q_rad = list(q)
                self.v_rad_s = [0.0] * 6
        return True

    def servo_end(self, finish_mode: str = "hold") -> None:
        generation = self._require_motion("servo_end")
        if finish_mode not in ("hold", "brake", "stop"):
            raise ValueError("不支持的伺服结束模式")
        with self._mlock, self._commit(generation):
            if not self.is_servoing:
                return
            self.is_servoing = False
            if finish_mode == "hold":
                self._note("hold_position")
                self._hold_measured()
            else:
                self._note("brake" if finish_mode == "brake" else "disable")
                self._discard_targets()
                self._braked = finish_mode == "brake"
                self.state = SimpleNamespace(value="braked" if self._braked else "disabled")

    def _gripper_command(self, name, angle, effort, *, is_radians, block):
        grip_request = self._grip_generation
        generation = self._require_motion(name)
        if not self.is_enabled:
            raise RuntimeError("仿真未使能")
        if not self._has_gripper or self._gripper_motor_id in self._missing_motors:
            raise RuntimeError("M7 未配置或离线")
        if boolean(block, "阻塞选项"):
            raise ValueError("模拟夹爪由控制拍推进，请使用 block=False")
        radians = boolean(is_radians, "夹爪单位")
        lo, hi = self.gripper_limits_deg
        if angle is None and name != "gripper_control":
            deg = hi if name == "open_gripper" else lo
        else:
            raw = number(angle, "夹爪角度")
            deg = number(math.degrees(raw) if radians else raw, "夹爪角度", lo=lo-1e-9, hi=hi+1e-9)
        torque = self._effort_limit if effort is None else gripper_effort(effort, self._effort_limit)
        with self._mlock, self._commit(generation):
            if grip_request != self._grip_generation:
                raise RuntimeError("夹爪请求已撤销")
            self._grip_generation += 1
            self.last_gripper_effort = torque
            self._grip_tgt_deg = min(hi, max(lo, deg))
            self.gripper_open = self._grip_tgt_deg >= .5 * (lo+hi)

    def open_gripper(self, angle=None, effort=None, *, is_radians=True, block=False) -> None:
        self._gripper_command("open_gripper", angle, effort, is_radians=is_radians, block=block)

    def close_gripper(self, angle=None, effort=None, *, is_radians=True, block=False) -> None:
        self._gripper_command("close_gripper", angle, effort, is_radians=is_radians, block=block)

    def gripper_control(self, angle, effort=None, *, is_radians=True, block=False) -> None:
        self._gripper_command("gripper_control", angle, effort, is_radians=is_radians, block=block)

    def _step_gripper(self, dt: float) -> None:
        tgt = float(self._grip_tgt_deg)
        cur = float(self.gripper_deg)
        step = _GRIP_DEG_S * dt
        if abs(tgt - cur) <= step:
            self.gripper_deg = tgt
        else:
            self.gripper_deg = cur + (step if tgt > cur else -step)

    def compute_compensation_torque(self, q, v, *, friction=True):
        """与站控使用同一模型。纯计算与模拟写入分离，便于注入中间故障。"""
        from robot_station.adapters.fafu_dyn import compensation_torque

        self._note("compute_compensation_torque")
        friction = boolean(friction, "启用摩擦补偿")
        self.last_grav_kwargs = {"friction": friction}
        model = self._kin_model
        if model is None:
            raise RuntimeError("仿真尚未加载动力学模型")
        return compensation_torque(q, v, friction=friction, masses=model.masses,
                                   coms=model.coms, joints=model.joints)

    def gravity_compensation_step(self, *, friction=True, damping_kd=0.0):
        from robot_station.adapters.fafu_dyn import apply_vel_damping, clip_tau

        generation = self._require_motion("gravity_compensation_step")
        with self._mlock, self._commit(generation):
            self._require_joint_idle()
            if not self.is_enabled:
                raise RuntimeError("仿真未使能")
            q, v = list(self.q_rad), list(self.v_rad_s)
        tau = self.compute_compensation_torque(q, v, friction=friction)
        tau = clip_tau(apply_vel_damping(tau, v, damping_kd))
        self._publish_torque(generation, tau, damping_kd)
        return tau

    def start_gravity_compensation(self, *, abort_check=None, duration=None, rate_hz=200.,
                                   friction=True, damping_kd=0.) -> None:
        """离线 SDK 的阻塞式补偿。调度由此循环独占，站控自身的环另走单帧接口。"""
        from robot_station.adapters.fafu_dyn import apply_vel_damping, clip_tau

        generation = self._require_motion("start_gravity_compensation")
        friction = boolean(friction, "启用摩擦补偿")
        damping_kd = number(damping_kd, "启动阻尼", lo=0)
        period = 1. / number(rate_hz, "补偿频率", lo=1., hi=1000.)
        duration = None if duration is None else number(duration, "补偿时长", lo=0.)
        if abort_check is not None and not callable(abort_check):
            raise ValueError("取消条件必须可调用")
        with self._mlock, self._commit(generation):
            self._require_joint_idle()
            if not self.is_enabled:
                raise RuntimeError("仿真未使能")
            self._hold_measured()
            generation = self._generation
            self.is_gravity_compensating = True
        t0 = time.monotonic()
        try:
            while duration is None or time.monotonic() - t0 < duration:
                if abort_check is not None and abort_check():
                    break
                with self._mlock:
                    if self._generation != generation:
                        break
                    q, v = list(self.q_rad), list(self.v_rad_s)
                tau = self.compute_compensation_torque(q, v, friction=friction)
                tau = clip_tau(apply_vel_damping(tau, v, damping_kd))
                self._publish_torque(generation, tau, damping_kd, loop=True)
                time.sleep(period)
        finally:
            with self._mlock:
                if self._generation == generation:
                    self._discard_targets()
                    self._braked = True
                    self.state = SimpleNamespace(value="braked")

    def set_torque_scale(self, scale: float | Iterable[float] = 1.0) -> None:
        self._note("set_torque_scale")
        generation = self._generation
        values = six([scale]*6 if isinstance(scale, Real) else scale, "力矩比例")
        if min(values) <= 0:
            raise ValueError("力矩比例必须为正")
        with self._mlock, self._commit(generation):
            self._require_joint_idle()
            self._torque_scale = values
            self._generation += 1

    def apply_compensation_torque(self, tau: Iterable[float], *, damping_kd: float = 0.0) -> None:
        generation = self._require_motion("apply_compensation_torque")
        self._publish_torque(generation, tau, damping_kd)

    def _publish_torque(self, generation, tau, damping_kd, *, loop=False):
        from robot_station.adapters.fafu_dyn import TAU_LIMIT_NM

        values = six(tau, "输出力矩")
        if self.num_joints != 6:
            raise ValueError("输出力矩需要完整六轴")
        damping = number(damping_kd, "启动阻尼", lo=0)
        scaled = six([x*s for x, s in zip(values, self._torque_scale)], "缩放后力矩")
        for mid, (value, limit) in enumerate(zip(scaled, TAU_LIMIT_NM), 1):
            if abs(value) > limit:
                raise ValueError(f"M{mid} 前馈力矩超过限制")
        raw = [round(x * 100.) for x in scaled]
        with self._mlock, self._commit(generation):
            if not self.is_enabled or self.is_servoing or self.is_gravity_compensating != loop:
                raise RuntimeError("补偿写入未获授权")
            self.last_damping_kd = damping
            self.last_grav_kwargs["damping_kd"] = damping
            self.last_tau_nm, self.tau_raw = scaled, raw

    def get_limit(self, motor_id: int, *, is_radians: bool = True) -> tuple[float, float] | None:
        self._note("get_limit")
        mid = int(motor_id)
        if 1 <= mid <= 6:
            lo, hi = self.limits_deg[mid - 1]
        elif mid == 7:
            lo, hi = self.gripper_limits_deg
        else:
            return None
        if is_radians:
            return math.radians(lo), math.radians(hi)
        return lo, hi

    def move_jntspace_path(
        self,
        path: Any,
        *,
        is_radians: bool = True,
        speed: int = 50,
        **kwargs: Any,
    ) -> None:
        generation = self._require_motion("move_jntspace_path")
        if not self.allow_motion:
            raise AssertionError("只读模拟禁止调用 move_jntspace_path")
        if not self.is_enabled:
            raise RuntimeError("仿真未使能")
        spd = self._path_speed(speed)
        path_points = deque()
        for i, row in enumerate(path):
            if i >= MAX_FRAMES:
                raise ValueError("路径帧数超过上限")
            path_points.append(self._target_rad(row, is_radians, f"路径帧 {i}"))
        if not path_points:
            raise ValueError("路径为空")
        with self._mlock, self._commit(generation):
            self._require_joint_idle()
            self._generation += 1
            self._spd_rad_s = spd
            self._tgt_rad = path_points.popleft()
            self._path = path_points

    def _kinematics_input(self, q, is_radians):
        boolean(is_radians, "关节单位")
        with self._mlock:
            if q is None and self.closed:
                raise RuntimeError("仿真连接已关闭，无法获取当前关节")
            # 内部当前姿态始终是弧度。只有显式传入的向量才需要按调用者的单位换算。
            current = list(self.q_rad) if q is None else None
            model, limits = self._kin_model, tuple(self.limits_deg)
        raw = six(current if q is None else q)
        if q is not None and not is_radians:
            raw = list(map(math.radians, raw))
        return raw, model, limits

    def get_pose(self, *, prefer_cache: bool = True) -> tuple[list[float], list[list[float]]]:
        pose = self.forward_kinematics()
        return pose["position"], pose["rotation"]

    def forward_kinematics(
        self,
        q: Iterable[float] | None = None,
        *,
        is_radians: bool = True,
    ) -> dict[str, object]:
        raw, model, _ = self._kinematics_input(q, is_radians)
        xyz, rot, rpy = forward_pose(raw, model=model)
        transform = [[*row, x] for row, x in zip(rot, xyz)] + [[0., 0., 0., 1.]]
        return {"position": xyz, "rotation": rot, "rpy": rpy, "q": raw, "transform": transform}

    def inverse_kinematics(
        self,
        target_position: Iterable[float],
        target_rotation: Any = None,
        *,
        is_euler: bool = False,
        is_radians: bool = True,
        init_q: Iterable[float] | None = None,
        max_iter: int = 80,
        eps: float = 1e-4,
        damping: float = 1e-2,
        adaptive_damping: bool = True,
        multi_init: bool = False,
        num_attempts: int = 8,
        clamp_limits: bool = True,
        ori_weight: float = 1.,
    ) -> list[float] | None:
        """仿真逆解绑定当前选定的模型和限位。成功时按请求的单位返回完整六轴。"""
        self._note("inverse_kinematics")
        seed, model, limits = self._kinematics_input(init_q, is_radians)
        pos = vector(target_position, 3, "末端位置")
        goal = as_rotation(target_rotation, is_euler=is_euler, is_radians=is_radians)
        if not boolean(clamp_limits, "关节限位"):
            raise ValueError("仿真控制器不支持忽略关节限位")
        if type(num_attempts) is not int or num_attempts < 1:
            raise ValueError("逆解尝试次数必须是正整数")
        count = num_attempts if boolean(multi_init, "多起点逆解") else 1
        for initial in self._ik_seeds(seed, joint_limits(limits), count):
            solved = inverse(pos, seed_rad=initial, model=model, limits=limits,
                             rotation=goal, is_euler=False, max_iter=max_iter, eps=eps,
                             damping=damping, adaptive_damping=adaptive_damping, ori_weight=ori_weight)
            if solved is not None:
                return solved if is_radians else list(map(math.degrees, solved))
        return None

    @staticmethod
    def _ik_seeds(seed, limits, count):
        yield seed
        if count > 1:
            # 附加数学初值固定可复查，不改变仿真状态或影响其它随机数用户。
            import random

            yield [math.radians((lo + hi) * .5) for lo, hi in limits]
            rng = random.Random(0)
            for _ in range(count - 2):
                yield [math.radians(rng.uniform(lo, hi)) for lo, hi in limits]

    def step(self, dt: float, *, request=None) -> None:
        """Advance interpolation. Called from FafuArm.servo at control_hz."""
        with self._mlock:
            if request is not None and request != self._generation:
                raise RuntimeError("仿真会话已撤销")
            dt = min(0.05, number(dt, "仿真周期", lo=0))
            if not self.allow_motion or self._estopped or self._braked or not self.is_enabled:
                self.v_rad_s = [0.0] * 6
                return
            prior_grip = self.gripper_deg
            self._step_gripper(dt)
            self.gripper_velocity_deg_s = (self.gripper_deg - prior_grip) / dt if dt > 0 else 0.0
            if self.is_servoing and self._speed_scale >= 0.99:
                # Position teleop / path vertices already landed in servo_j.
                self.v_rad_s = [0.0] * 6
                return
            spd = self._spd_rad_s * dt
            if self.is_servoing:
                spd = min(spd, self._max_step_rad)
            moved = False
            for i in range(6):
                err = self._tgt_rad[i] - self.q_rad[i]
                if abs(err) <= spd:
                    self.q_rad[i] = self._tgt_rad[i]
                    self.v_rad_s[i] = 0.0
                else:
                    self.q_rad[i] += spd if err > 0 else -spd
                    self.v_rad_s[i] = self._spd_rad_s if err > 0 else -self._spd_rad_s
                    moved = True
            if not moved and self._path:
                self._tgt_rad = self._path.popleft()

    def __getattr__(self, name: str) -> Any:
        if name.startswith("_"):
            raise AttributeError(name)

        def _forbidden(*_a: Any, **_k: Any) -> None:
            self._note(name)
            raise AssertionError(f"只读模拟禁止调用 {name}")

        return _forbidden
