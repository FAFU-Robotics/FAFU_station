"""FAFU 六轴适配器。普通写入受会话约束，设备实测、动作请求与确认结果单独发布。"""
from __future__ import annotations

from robot_station.control_clock import now as control_now

from contextlib import nullcontext
import logging
import math
import sys
import threading
import time
import uuid
from pathlib import Path
from types import SimpleNamespace
from typing import Any, Iterable

from robot_station.adapters.arm_base import ArmActivity, ArmAdapter
from robot_station.adapters.fafu_dyn import (
    FRICTION_FC,
    FRICTION_FV,
    FRICTION_VEL_EPS,
    TAU_LIMIT_NM as FAFU_TAU_LIMIT_NM,
)
from robot_station.adapters.torque_control import FLOAT_MODES, TorqueJob, TorqueSession, require_mit_backend
from robot_station.control_data import boolean, bounds, checked_degrees, gripper_effort, integer, joint_limits, number, six, vector
from robot_station.grav_urdf import (
    UrdfDynamics,
    ModelBinding,
    load_selected_dynamics,
    persist_selected_urdf,
)
from robot_station.adapters.fafu_kin import (
    DEFAULT_GRIPPER_EFFORT,
    DEFAULT_GRIPPER_LIMITS,
    DEFAULT_LIMITS,
    as_rotation,
    forward_pose,
    matrix_to_rpy,
    load_cfg_limits,
    load_gripper_effort,
)
from robot_station.traj import (
    delete_recording,
    rename_recording,
    resolve_traj_path,
)
from robot_station.world import ArmSnap
from robot_station.sdk_loader import load_sdk, resolve_sdk_root, sdk_identity
from robot_station.action_evidence import (
    ARRIVAL_TIMEOUT_S, GripAction, GripRequest, JointAction, StableWindow, SubmissionMark, at_pose,
)
from robot_station.replay import Replay
from robot_station.cartesian import CartesianPlanner
from robot_station.path_geometry import JointGeometry
from robot_station.recording import Recording
from robot_station.trajectory_playback import (
    LIVE_TELEOP_MAX_DEG_S, PathSpec, PreparedTrajectory, approach_speed, prepare_file,
)
from robot_station.control_session import Revoked, WriteAccess, guarded_command, state_flag, writer_problem
from robot_station.feedback import (BRAKE, GRIP_TOL_DEG, JOINT_TOL_DEG, MIT, POSITION, STILL_DEG_S, STOP, MotorSample,
                                    grip_endpoint, mode_failure, mode_rows, motor_sample, native_feedback)

logger = logging.getLogger("station.arm.fafu")

POSITION_MODES = frozenset({"Position", "Impedance"})

# Official Fafu 6-DoF table used by fafu_arm_sdk gravity tests. Empty models make
# tau_to_raw raise "unknown motor model" and the gravity loop dies on the first tick.
FAFU_JOINT_MOTOR_MODELS = (
    "M5036_02",
    "M6036_02",
    "M6036_02",
    "M5036_02",
    "M4438_30",
    "M4438_30",
)

# Live teleop envelope. UI Speed is the command rate; ServoOpts are a hardware
# cap. The old 10 rad/s / 0.20 rad-per-tick values let the arm sprint ~570–1100
# deg/s on a slider jump or IK step — that is not "tracking", it is unsafe.
LIVE_SERVO_RATE_HZ = 100.0
HOME_MAX_DEG_S = 55.0
HOME_ARRIVE_RAD = 0.04
# After brake the last servo_j target is stale if the arm sagged or was moved.
STALE_CMD_RAD = math.radians(8.0)
# Ignore leftover follow only when the slider has not actually moved.
# 3° was large enough that a slow drag sat still for ~1 s, then jumped.
STREAM_RESTART_DEG = 0.35
# UI sends touch every 100 ms, which feeds SafetyGate and would keep a
# leftover servo_j session alive forever after WASD / 跟随 stop. This
# timeout is counted from the last *stream target*, not from touch.
STREAM_IDLE_S = 0.35
SERVO_WATCHDOG_MS = 400
ENABLE_UNCONFIRMED = "新连接尚未确认使能，请先使能"
MOTION_NEEDS_ENABLE = "请先使能"


def _motor_mode_name(mode: int) -> str:
    names = {0x00: "stop", 0x0A: "position", 0x0B: "mit", 0x0F: "brake"}
    code = int(mode)
    return names.get(code, f"0x{code:02X}")


def motor_position_to_deg(raw: float) -> float:
    """SDK MotorState.position is protocol-native turns, not radians."""
    return number(number(raw, "电机角度") * 360.0, "电机角度")


def rotation_to_rpy(ori: Any) -> list[float]:
    """接受三元素 RPY 或旋转矩阵，单位为弧度。"""
    try:
        return vector(ori, 3, "末端姿态")
    except ValueError:
        return list(matrix_to_rpy(as_rotation(ori)))


def gripper_torque_scale(robot: Any, motor_id: int) -> float | None:
    """Use the configured model and the loaded SDK's authoritative table."""
    cfg = getattr(robot, "_cfg", None)
    models = getattr(cfg, "motor_types", {}) or {}
    model = models.get(int(motor_id))
    pm = sys.modules.get("fafu_motor")
    coefficient = getattr(pm, "TORQUE_COEFF", {}).get(model)
    return float(coefficient) * 0.01 if coefficient is not None else None


def motor_fault_text(code: int) -> str:
    describe = getattr(sys.modules.get("fafu_motor"), "describe_fault", None)
    return str(describe(int(code))) if callable(describe) else f"故障 {code}"


def _load_fafu_controller() -> Any:
    """保留固定设备配置，站控扩展提供分轴准入和撤销后的核实接口。"""
    from robot_station.vendor_fafu.fafu_robot_controller import FafuRobotController

    return FafuRobotController


def import_fafu_sdk(sdk_root: Path | str | None = None) -> tuple[Any, Any]:
    """先核验同一来源的原生模块和 Python 层，再载入站控扩展。"""
    pm, _ = load_sdk(sdk_root)
    logger.info("已加载 SDK %s", sdk_identity(pm))
    return pm, _load_fafu_controller()


NO_DEBUG_BOARD = "no USB debug board detected; check the cable and try again"


def _board_port_name(board: Any) -> str:
    if isinstance(board, str):
        return board.strip()
    return str(getattr(board, "port", "") or "").strip()


def resolve_live_serial_port(preferred: str | None, board_ports: Iterable[Any] | None) -> str:
    """Pick a debug-board tty from SDK enum plus an optional preferred path.

    Empty / ``auto`` requires a unique enumerated board. Explicit endpoints
    (including udev symlinks) are passed unchanged; no fallback or serial I/O.
    """
    from robot_station.connection import serial_endpoint

    pref = (preferred or "").strip()
    if pref and pref.lower() != "auto":
        return serial_endpoint(pref)
    ports = {serial_endpoint(name) for board in board_ports or [] if (name := _board_port_name(board))}
    if not ports:
        raise RuntimeError(NO_DEBUG_BOARD)
    if len(ports) > 1:
        raise RuntimeError("发现多个候选控制板，请明确选择串口")
    return next(iter(ports))


def _live_rx_age_ms(robot: Any) -> float | None:
    """Age of the last CAN RX in ms. ``None`` means the driver never saw a frame.

    Hightorque ``Stats.last_rx_age_ms`` is ``-1`` until the first RX. Do not
    coerce that to ``0`` — ``0`` looks like a fresh frame and would latch
    ``_station_had_rx``, then a later timeout looks like an unplug.
    """
    ht = getattr(robot, "_ht", None)
    if ht is None or not hasattr(ht, "get_stats"):
        return None
    try:
        raw = getattr(ht.get_stats(), "last_rx_age_ms", None)
        if raw is None:
            return None
        age = float(raw)
    except Exception:
        return None
    if age < 0.0:
        return None
    return age


def _cached_joint_present(robot: Any) -> bool:
    ht = getattr(robot, "_ht", None)
    if ht is None or not hasattr(ht, "get_cached_state"):
        return False
    ids = [int(m) for m in list(getattr(robot, "_joint_motor_ids", None) or getattr(robot, "joint_motor_ids", []) or [])]
    if not ids:
        ids = list(range(1, 7))
    for mid in ids:
        try:
            if ht.get_cached_state(int(mid)) is not None:
                return True
        except Exception:
            continue
    return False


def _cached_motor_map(robot: Any, ids: list[int]) -> dict[int, Any]:
    """Cache-only motor states. Never blocking-read (that starves the bus)."""
    ht = getattr(robot, "_ht", None)
    want = [int(m) for m in ids]
    if ht is not None and hasattr(ht, "get_cached_state"):
        out: dict[int, Any] = {}
        for mid in want:
            try:
                st = ht.get_cached_state(int(mid))
            except Exception:
                st = None
            if st is not None:
                out[int(mid)] = st
        return out
    try:
        raw = robot.get_motor_states(prefer_cache=True)
    except Exception:
        return {}
    states = raw if isinstance(raw, dict) else {}
    if not want:
        return {int(k): v for k, v in states.items()}
    allow = set(want)
    return {int(k): v for k, v in states.items() if int(k) in allow}


def _bus_had_rx(robot: Any) -> bool:
    """True only after this session actually saw CAN RX (or leftover cache)."""
    if bool(getattr(robot, "_station_had_rx", False)):
        return True
    age = _live_rx_age_ms(robot)
    timeout = float(getattr(robot, "_dead_rx_timeout_ms", 500.0) or 500.0)
    if age is not None and age <= timeout:
        _mark_bus_rx(robot)
        return True
    return _cached_joint_present(robot)


def _mark_bus_rx(robot: Any) -> None:
    try:
        robot._station_had_rx = True
    except Exception:
        pass


def _hardware_link_up(robot: Any) -> bool:
    """True while the debug-board serial is up.

    Unplug: we *had* RX, then ``last_rx_age_ms`` went stale. Startup with an
    empty cache and a large age is "motors not talking yet", not unplug.
    """
    if robot is None:
        return False
    name = _robot_state_name(robot)
    if name in ("dead", "disconnected"):
        return False
    ht = getattr(robot, "_ht", None)
    if ht is None:
        return True
    try:
        opened = getattr(ht, "is_open", None)
        if callable(opened) and not bool(opened()):
            return False
        if isinstance(opened, bool) and not opened:
            return False
    except Exception:
        return False
    timeout = float(getattr(robot, "_dead_rx_timeout_ms", 500.0) or 500.0)
    age = _live_rx_age_ms(robot)
    if age is not None and age <= timeout:
        _mark_bus_rx(robot)
        return True
    if _bus_had_rx(robot) and age is not None and age > timeout:
        return False
    return True


def default_cfg_path(sdk_root: Path | None = None) -> Path:
    root = sdk_root if sdk_root is not None else resolve_sdk_root()
    return root / "fafu_robot_python" / "robot.cfg"


def native_openable_path(path: str | Path) -> str:
    """原生配置接口 v2 直接接受 UTF-8 路径，不同目录的同名文件不能互用。"""
    raw = str(path or "").strip()
    return raw if not raw or raw.startswith("sim:") else str(Path(raw).expanduser().resolve())


def default_urdf_path(sdk_root: Path | None = None) -> Path | None:
    """Official SDK now vendors URDFs under fafu_robot_description/urdf/."""
    try:
        root = sdk_root if sdk_root is not None else resolve_sdk_root()
    except FileNotFoundError:
        return None
    desc = root / "fafu_robot_python" / "fafu_robot_description"
    preferred = (
        desc / "urdf" / "fafu_baseV1.urdf",
        desc / "fafu_follower.urdf",
        desc / "urdf" / "fafu_follower.urdf",
    )
    for path in preferred:
        if path.is_file():
            return path
    folder = desc / "urdf"
    if folder.is_dir():
        found = sorted(folder.glob("*.urdf"))
        if found:
            return found[0]
    return None


def list_sdk_scripts(sdk_root: Path | str | None = None) -> list[str]:
    """One-level .py files under examples/ and tests/, Host-style listing."""
    try:
        raw = str(sdk_root).strip() if sdk_root is not None else ""
        root = resolve_sdk_root(raw)
    except FileNotFoundError:
        return ["go_home.py"]
    names: list[str] = []
    for folder in ("examples", "tests"):
        directory = root / "fafu_robot_python" / folder
        if not directory.is_dir():
            continue
        for path in sorted(directory.glob("*.py")):
            if path.name.startswith("_"):
                continue
            names.append(path.name)
    seen: set[str] = set()
    out: list[str] = []
    for name in names:
        if name not in seen:
            seen.add(name)
            out.append(name)
    return out or ["go_home.py"]


def map_script(name: str) -> str | None:
    """Map a listed script to a station op. None = refuse (would steal the serial)."""
    key = Path(name or "").name.lower()
    if key in {"go_home.py", "home.py"}:
        return "home"
    if key in {"03_gripper.py", "gripper.py"}:
        return "grip_open"
    if key in {"06_emergency_stop.py", "emergency_stop.py"}:
        return "estop"
    return None


def _robot_state_name(robot: Any) -> str:
    state = getattr(robot, "state", None)
    if state is None:
        return ""
    value = getattr(state, "value", state)
    return str(value).lower()


class FafuArm(ArmAdapter):
    """ArmAdapter wrapping FafuRobotController or FakeFafuController."""

    backend = "fafu"

    def __init__(
        self,
        n: int = 6,
        default_speed: float = 40.0,
        has_gripper: bool = True,
        *,
        sdk: str = "",
        cfg_path: str = "",
        port: str = "",
        allow_motion: bool = False,
        gripper_id: int = 7,
        required: bool = True,
        controller_cls: Any | None = None,
    ) -> None:
        self.n = integer(n, "关节数", lo=6, hi=6)
        self.default_speed = number(default_speed, "默认速度", lo=0.01, hi=180)
        self.has_gripper = boolean(has_gripper, "has_gripper")
        self.allow_motion = boolean(allow_motion, "allow_motion")
        self.gripper_id = integer(gripper_id, "夹爪电机 ID", lo=7, hi=7)
        self.required = boolean(required, "required")
        self._sdk_arg = sdk
        self._cfg_arg = (cfg_path or "").strip()
        self.port = (port or "").strip()
        self._controller_cls = controller_cls
        self.backend = "sim" if (controller_cls is not None and allow_motion) else "fafu"
        self._sdk_root: Path | None = None
        self._sdk_info: dict = {}
        self._robot: Any = None
        self._lock = threading.Lock()
        self._readers_idle = threading.Condition(self._lock)
        self._readers = 0
        self._link_error = ""
        self._servoing = False
        self._ctrl_mode = "Position"
        self._target_deg = [0.0] * self.n
        self._hold_latched = False
        self._brake_latched = False
        self._brake_applied = False
        self._power_off_latched = False
        self._connection_enable_pending = False
        self._user_enabled = False
        self._power_off_requested = False
        self._dyn_ready = False
        self._writer_err = ""
        self._torque = TorqueSession()
        # Native servo_start/servo_j/servo_end must share one OS thread (SDK BusyError
        # otherwise). The 100 Hz MotionCore.servo() tick is that thread.
        self._servo_intent = False
        self._stream_q_rad: list[float] | None = None
        self._servo_cmd_rad: list[float] | None = None
        self._teleop_deg_s = min(LIVE_TELEOP_MAX_DEG_S, self.default_speed)
        self._servo_dt = 1.0 / LIVE_SERVO_RATE_HZ
        self._freeze_needed = False
        self._servo_idle = threading.Event()
        self._servo_idle.set()
        self._grip = GripAction()
        self._gripper_effort = DEFAULT_GRIPPER_EFFORT
        self._servo_writer = threading.Lock()
        self._servo_opts: Any = None
        self._parked = False
        self._home_path: list[list[float]] = []
        self._rec: Recording | None = None
        self._rec_teach = self._rec_error = ""
        self._rec_recovery = None
        self._rec_channel = ""
        self._interruption = {}
        self._stop_window = StableWindow()
        self._joint_serial = 0
        self._joint_action = JointAction()
        self._path_seconds = 0.0
        self._joint_sent_at = None
        self._replay_result = {}
        self._access = WriteAccess()
        self._brake_lock = threading.Lock()
        self._close_lock = threading.RLock()
        self._close_th = None
        self._closing_error = ""
        self._brake_serial_done = 0
        self._brake_th: threading.Thread | None = None
        self._stop_serial = 0
        self._brake_error = ""
        self._brake_state_lock = threading.RLock()
        self._mode_results = {}
        self._session_id = 0
        self._replay: Replay | None = None
        self._traj_name = ""
        self._model_lock = threading.RLock()
        self._stream_rx_mono = 0.0
        self._q_fb_err = ""
        self._full_joint_ids: list[int] = list(range(1, self.n + 1))
        self._offline_ids: list[int] = []
        configured = DEFAULT_LIMITS
        self.gripper_limits = DEFAULT_GRIPPER_LIMITS
        cfg_file = self._cfg_arg or ""
        if not cfg_file:
            try:
                cfg_file = str(default_cfg_path(resolve_sdk_root(self._sdk_arg) if self._sdk_arg else None))
            except FileNotFoundError:
                cfg_file = ""
        if cfg_file:
            configured, self.gripper_limits = load_cfg_limits(cfg_file, self.n)
            self._gripper_effort = load_gripper_effort(cfg_file)
        self._gripper_effort_limit = self._gripper_effort
        self._configured_limits = joint_limits(configured)
        self._binding = ModelBinding.initial(self._configured_limits)
        self._last = self._offline_snapshot()

    def _offline_snapshot(self):
        return ArmSnap(
            online=False,
            backend=self.backend,
            enabled=False,
            n=self.n,
            q_deg=[0.0] * self.n,
            target_deg=[0.0] * self.n,
            ok=[False] * self.n,
            gripper_open=None,
            has_gripper=self.has_gripper,
            moving=False,
            ctrl_mode=self._ctrl_mode,
            limits=[list(p) for p in self.limits],
            gripper_limits=list(self.gripper_limits),
            gripper_deg=None,
            gripper_effort=self._gripper_effort, gripper_effort_limit=self._gripper_effort_limit,
        )

    def _is_fake(self) -> bool:
        device = self._robot
        return state_flag(device, "sim_teach") is True and not native_feedback(device)

    def _use_sdk_float(self) -> bool:
        """只有显式支持滑条示教的内存控制器可以不启动补偿线程。"""
        return self.allow_motion and self._robot is not None and not self._is_fake()

    def _float_modes_reason(self, samples) -> str:
        device = self._robot
        if device is None or not self.allow_motion:
            return "设备未连接或只读"
        if self._model_error or self._model is None:
            return self._model_error or "没有有效的动力学模型"
        at = control_now()
        for mid in range(1, 7):
            axis = samples[mid]
            problem = axis.reason or axis.age_problem(at) or axis.limit_error
            if problem or axis.fault:
                return f"J{mid} {problem or f'故障 {axis.fault}'}"
        if self._is_fake():
            return "" if callable(getattr(device, "teleport", None)) else "缺少模拟示教接口"
        if (not callable(getattr(device, "apply_compensation_torque", None))
                or (self._dyn_ready and not callable(getattr(device, "compute_compensation_torque", None)))):
            return "力矩环未加载"
        try:
            require_mit_backend(device)
        except (ValueError, RuntimeError) as exc:
            return str(exc)
        return ""

    @property
    def activity(self) -> ArmActivity:
        return ArmActivity(attached=self._robot is not None, mode=self._ctrl_mode,
                           stopping=self._interruption.get("status") == "stopping",
                           recording=self._rec is not None,
                           manual_stream=bool(self._servoing and not self._parked and not self.is_homing))

    def float_writer_active(self) -> bool:
        return self._float_writer_active()

    def _float_writer_active(self) -> bool:
        return self._torque.active

    def _writer_conflict(self) -> str | None:
        if self._robot is None or not self.allow_motion:
            return None
        return writer_problem(self._robot, servo_owned=self._servoing)

    def refuse_motion(self, *, allow_disabled: bool = False) -> str | None:
        if self._brake_latched or self._access.latched:
            return "急停锁存中"
        if self._access.closing:
            return "旧设备尚未完成释放"
        if self._robot is None:
            if self._link_error:
                return f"机械臂未连接（{self._link_error}）"
            return "机械臂未连接"
        if not self.allow_motion:
            return "真臂当前只读（arm_allow_motion=false），不会下发运动或使能"
        if self._interruption.get("status") == "unknown" and not allow_disabled:
            return self._interruption.get("reason") or "停止未确认"
        if self._writer_err and not allow_disabled:
            return self._writer_err
        if self._connection_enable_pending and not allow_disabled:
            return ENABLE_UNCONFIRMED
        if self._power_off_latched and not allow_disabled:
            return "机械臂已去使能，请先使能"
        return None if allow_disabled else self._writer_conflict()

    def refuse_power_change(self) -> str | None:
        return self.refuse_motion(allow_disabled=True)

    def start(self) -> None:
        # 打开过程中可能回调 stop 清理半初始化的 SDK，使用可重入的生命周期锁。
        with self._close_lock:
            self._open_controller()

    def _open_controller(self) -> None:
        if self._robot is not None:
            return
        robot = None
        try:
            if self._controller_cls is not None:
                controller_cls = self._controller_cls
                cfg_path = self._cfg_arg or "sim://fake"
                sim = True
            else:
                from robot_station.serial_guard import live_serial_allowed

                if not live_serial_allowed():
                    raise RuntimeError(
                        "未允许真机串口（未设置 STATION_ALLOW_LIVE_ARM=1）。"
                        "请用 arm: sim，或设置环境变量后用 arm: fafu。"
                    )
                self._sdk_root = resolve_sdk_root(self._sdk_arg)
                _pm, controller_cls = import_fafu_sdk(self._sdk_root)
                self._sdk_info = sdk_identity(_pm)
                cfg_path = self._cfg_arg or str(default_cfg_path(self._sdk_root))
                sim = False
            if cfg_path and not str(cfg_path).startswith("sim:"):
                configured, self.gripper_limits = load_cfg_limits(cfg_path, self.n)
                self._configured_limits = joint_limits(configured)
                if self._model is not None:
                    self._install_model(self._model)
                else:
                    self._binding = ModelBinding.initial(self._configured_limits)
                self._gripper_effort_limit = load_gripper_effort(cfg_path)
            self._gripper_effort = self._gripper_effort_limit
            native_cfg = native_openable_path(cfg_path) if not sim else cfg_path
            kwargs: dict[str, Any] = {
                "cfg_path": native_cfg,
                "has_gripper": self.has_gripper,
                "auto_enable": False,
                "auto_polling": True,
            }
            if sim:
                kwargs["allow_motion"] = self.allow_motion
            if self.has_gripper:
                kwargs["gripper_motor_id"] = self.gripper_id
            if self.port:
                kwargs["port"] = self.port
            logger.info(
                "连接 FAFU 臂（auto_enable=False%s%s）cfg=%s port=%s",
                "，模拟" if sim else "",
                "，可运动" if self.allow_motion else "，只读",
                native_cfg if native_cfg != cfg_path else cfg_path,
                self.port or "cfg/auto",
            )
            # 控制器的 enable / servo / 模式切换绝不能被运行时替换。
            robot = controller_cls(**kwargs)
            sim = sim and not native_feedback(robot)
            joints = list(robot.joint_motor_ids)
            if joints != list(range(1, 7)):
                raise ValueError(f"站控需要原始 J1–J6 顺序，实际 {joints}")
            self._full_joint_ids = joints
            first = self._samples(robot)
            missing = [mid for mid, sample in first.items() if sample.reason or sample.fault]
            if missing:
                logger.warning("当前反馈不完整 %s，保留电机配置和轮询，阻止依赖缺失轴的动作", missing)
            self._apply_limits_from_robot(robot)
            self._dyn_ready = self._setup_dynamics(robot, self._binding, sim=sim)
            with self._lock:
                self._access.attach(robot)
                if hasattr(type(robot), "_commit"):
                    robot._write_access = self._access
                self._robot = robot
                self._servo_opts = None
                self._session_id += 1
                self._grip.reset()
                self._joint_action = JointAction()
                self._joint_sent_at = None
                self._path_seconds = 0.
                self._replay_result = {}
                self._mode_results = {}
                self._ctrl_mode = "Position"
                self._target_deg = [0.] * self.n
                self._last = self._offline_snapshot()
                self._writer_err = self._torque.error = ""
                self._stop_window.reset()
                self._traj_name = self._rec_error = self._rec_teach = self._rec_channel = ""
                if sim or self._interruption.get("status") not in ("unknown", "stopping"):
                    self._interruption = {}
                else:
                    self._interruption.update(status="unknown", reason="前一连接停止未确认，请先核查设备状态")
                self._link_error = ""
                self._hold_latched = False
                self._brake_latched = self._access.latched
                self._brake_applied = False
                self._power_off_latched = False
                self._connection_enable_pending = not sim
                self._set_user_enabled(False)
                self._power_off_requested = False
                self._offline_ids = list(missing)
            self._make_servo_opts()
            logger.info(
                "FAFU 臂%s已开 state=%s joints=%s enabled=%s allow_motion=%s dyn=%s",
                "模拟 " if sim else "串口",
                getattr(getattr(robot, "state", None), "value", "?"),
                list(getattr(robot, "joint_motor_ids", [])),
                self._flag_enabled(robot),
                self.allow_motion,
                self._dyn_ready,
            )
        except Exception as exc:
            self._link_error = str(exc)
            if robot is not None:
                try:
                    if robot is self._robot:
                        self.stop()
                    else:
                        if robot.close_connection(joint_release="preserve", gripper_release="preserve") is False:
                            raise RuntimeError("SDK 拒绝释放未初始化的连接")
                except Exception as close_error:
                    self._link_error += f"，释放失败 {close_error}"
                    self._robot = robot
                    self._access.retire()
                    logger.exception("释放未完成初始化的连接失败")
            logger.error("FAFU 臂连接失败（未使能、未下发运动）: %s", exc)
            if self.required:
                raise RuntimeError(f"arm=fafu 连接失败: {exc}") from exc

    def prepare_connection(self) -> None:
        """Require an explicit Enable without releasing an already supported arm."""
        with self._lock:
            self._connection_enable_pending = True
            self._set_user_enabled(False)
            self._power_off_requested = False
            self._servo_intent = False
            self._grip.revoke()

    def _apply_limits_from_robot(self, robot: Any) -> None:
        if native_feedback(robot):
            if list(robot.joint_motor_ids) != list(range(1, 7)) or self.n != 6:
                raise ValueError("站控要求配置中的六轴顺序为 J1–J6")
            if self.has_gripper and self.gripper_id != 7:
                raise ValueError("当前站控模型的独立夹爪必须配置为 M7")
            if self.has_gripper and robot.cfg.gripper_max_torque_raw != self._gripper_effort_limit:
                raise ValueError("站控与 SDK 读取的 M7 力矩配置不一致")
            for i in range(1, 8 if self.has_gripper else 7):
                measured = bounds(robot.get_limit(i, is_radians=False), f"M{i} 软限位")
                expected = self.gripper_limits if i == 7 else self._configured_limits[i-1]
                if any(abs(a - b) > 1e-6 for a, b in zip(measured, expected)):
                    raise ValueError(f"M{i} 站控与 SDK 限位不一致")
            return
        if getattr(robot, "sim_teach", False):
            # 关节模型只约束 J1–J6。M7 保留模拟控制器自己的标定端点。
            if self.has_gripper:
                self.gripper_limits = bounds(robot.get_limit(self.gripper_id, is_radians=False), "模拟夹爪范围")
            return
        raise ValueError("控制器缺少可核对的关节限位或模拟设备标记")

    def _verify_motor_models(self, robot: Any) -> None:
        if len(self._sdk_joint_ids(robot)) != 6 or self.n != 6:
            raise ValueError("力矩输出需要完整六轴")
        configured = robot.cfg.motor_types
        expected = dict(enumerate(FAFU_JOINT_MOTOR_MODELS, 1))
        if self.has_gripper:
            expected[7] = "M4438_30"
        for mid, model in expected.items():
            if configured.get(mid) != model:
                raise ValueError(f"M{mid} 型号 {configured.get(mid)!r} 与站控表 {model} 不一致")

    @property
    def _model(self):
        return self._binding.model

    @property
    def _model_error(self):
        return self._binding.error

    @property
    def _grav_masses(self):
        model = self._binding.model
        return model.masses if model else None

    @property
    def limits(self):
        return self._binding.limits

    def _install_model(self, model: UrdfDynamics) -> None:
        self._binding = ModelBinding.prepare(model, self._configured_limits)

    @guarded_command(model_update=True)
    def set_grav_urdf(self, name: str, *, expected_sha256=None) -> str | None:
        if not name or not name.strip():
            return "请选择 URDF 文件"
        if not self._model_lock.acquire(blocking=False):
            return "正在切换模型"
        try:
            return self._replace_model(name.strip(), expected_sha256)
        finally:
            self._model_lock.release()

    def _replace_model(self, name: str, expected_sha256) -> str | None:
        conflict = self._writer_conflict()
        if conflict:
            return conflict
        if self._rec is not None or self.has_motion_target() or self._interruption.get("status") == "stopping":
            return "请先结束录制、回放和手动操作，等待动作确认"
        if self._parked and self._servo_intent:
            err = self._end_stream()
            if err:
                return err
        try:
            model = load_selected_dynamics(name, expected_sha256=expected_sha256)
        except (ValueError, OSError) as exc:
            return str(exc)
        if model is None:
            return "找不到所选模型"
        robot = self._robot
        try:
            candidate = ModelBinding.prepare(model, self._configured_limits)
            if self._user_enabled and (native_feedback(robot) or self._is_fake()):
                checked_degrees(self._measured_deg(), candidate.limits, "新模型下当前姿态")
        except (ValueError, OSError) as exc:
            return str(exc)
        restart = self._use_sdk_float() and self._float_writer_active()
        if restart:
            err = self._ready_for_torque(robot, self._active_modes(robot))
            if err:
                return err
        # 先让旧写者退出，再替换它能访问的数据，包括 SDK 内的模型与计算缓冲区。
        if not self._stop_gravity(join=True) or not self._wait_servo_idle(1.0):
            return "控制线程尚未退出，保留原模型"
        if robot is not self._robot or self._brake_latched:
            return "连接或急停状态变化，取消模型更新"
        if restart and native_feedback(robot):
            # 力矩线程停止不代表设备已退出 MIT。沿用正常的位置环交接路径。
            error = self._reenter_position()
            if error:
                self._fail_writer(f"模型更新前位置模式未确认 {error}")
                return self._writer_err or error
        update = getattr(robot, "model_update", None)
        try:
            with update() if callable(update) else nullcontext():
                ready = self._setup_dynamics(robot, candidate, sim=self._is_fake())
                self._access.check(robot)
                if robot is not self._robot or self._brake_latched:
                    raise RuntimeError("连接或急停状态变化")
                persist_selected_urdf(model.name, expected_sha256=model.sha256)
            # 保存和 SDK 准备都成功之后再发布，轮询仍可读取上一份完整配置。
            with self._lock:
                self._binding = candidate
                self._dyn_ready = ready
        except Exception as exc:
            if restart:
                self._torque.error = f"模型更新失败，重力环已退出 {exc}"
                self._fail_writer(self._torque.error)
            return f"更新失败，未切换模型 {exc}"
        if restart:
            err = self._start_torque(self._ctrl_mode, restarting=not native_feedback(robot))
            if err:
                self._torque.error = f"已加载 {model.name}，补偿重启失败 {err}"
                self._fail_writer(self._torque.error)
                return self._torque.error
        return None

    def _teach_friction_arg(self, robot: Any):
        if not native_feedback(robot):
            return None
        import numpy as np
        from fafu_robot_controller import FrictionParams

        return FrictionParams(fc=np.array(FRICTION_FC), fv=np.array(FRICTION_FV),
                              vel_threshold=FRICTION_VEL_EPS)

    def _setup_dynamics(self, robot: Any, binding: ModelBinding, *, sim: bool) -> bool:
        if binding.error or binding.model is None:
            raise ValueError(binding.error or "没有有效的 URDF")
        model = binding.model
        if native_feedback(robot):
            self._verify_motor_models(robot)
            common = dict(urdf_path=str(model.path), expected_sha256=model.sha256,
                          motor_models=list(FAFU_JOINT_MOTOR_MODELS),
                          tau_limit=list(FAFU_TAU_LIMIT_NM), torque_scale=1.)
            if robot.pinocchio_available:
                robot.setup_dynamics(**common, friction=self._teach_friction_arg(robot),
                                     eef_frame=model.end_frame)
            else:
                robot.setup_station_model(**common)
                logger.info("使用站控 URDF 运算 %s", model.name)
            effective = joint_limits([(math.degrees(lo), math.degrees(hi)) for lo, hi in robot.joint_limits_rad])
            if (robot.model_sha256 != model.sha256
                    or any(abs(a-b) > 1e-7 for pair in zip(effective, binding.limits) for a, b in zip(*pair))):
                raise ValueError("SDK 与站控的模型或有效限位不一致")
            return bool(robot.pinocchio_available)
        if sim:
            robot.setup_dynamics(urdf_path=str(model.path), model=model, limits_deg=binding.limits,
                                 gripper_effort_limit=self._gripper_effort_limit)
            return True
        raise RuntimeError("控制器缺少可核对的动力学配置接口")

    @staticmethod
    def _thread_exited(thread, timeout):
        if thread is not None and thread.is_alive():
            if thread is threading.current_thread():
                return False
            thread.join(timeout=timeout)
            return not thread.is_alive()
        return True

    def _cancel_intents(self):
        self._joint_action.end("关节写入已撤销，未确认到位")
        self._grip.revoke()
        self._home_path = []
        self._abort_replay(hold=False)
        self._servo_intent = False
        self._power_off_requested = False
        self._freeze_needed = False
        self._parked = True
        self._hold_latched = True
        self._stream_q_rad = None
        self._servo_cmd_rad = None
        self._torque.stop.set()
        self._set_user_enabled(False)

    def retire_writes(self):
        self._access.retire()
        self._cancel_intents()

    def stop(self) -> None:
        """超时保留全部仍被使用的对象，允许操作者重试释放。"""
        with self._close_lock:
            robot = self._robot
            if robot is None:
                return
            self.retire_writes()
            if not self._stop_gravity(join=True):
                raise RuntimeError("重力线程尚未退出，连接仍保留")
            if not self._thread_exited(self._rec_recovery, 1.5):
                raise RuntimeError("录制收尾尚未退出，连接仍保留")
            if not self._thread_exited(self._brake_th, 1.5):
                raise RuntimeError("制动回读未结束，连接仍保留")
            with self._readers_idle:
                if not self._readers_idle.wait_for(lambda: self._readers == 0, timeout=1.5):
                    raise RuntimeError("设备状态读取尚未结束，连接仍保留")
            self._access.require_idle()
            if self._writer_busy:
                raise RuntimeError("伺服线程尚未退出，连接仍保留")
            self._stop_recording()
            # 连接退出只释放资源，不在未知负载下额外切换夹爪或关节模式。
            with self._brake_lock:
                if native_feedback(robot):
                    robot.end_revoked_session()
                if robot.close_connection(joint_release="preserve", gripper_release="preserve") is False:
                    raise RuntimeError("SDK 拒绝关闭")
                with self._lock:
                    self._access.detach()
                    self._robot = None
                    self._last = self._offline_snapshot()
                    self._offline_ids = []
                    self._session_id += 1
                    self._servoing = False
                    self._servo_idle.set()
                    self._closing_error = ""

    def _drop_lost_live_link(self, robot, session) -> None:
        if self._is_fake() or self._robot is None or self._access.closing:
            return
        self._link_error = self._link_error or "USB/总线已断开"
        self._access.retire()
        self._cancel_intents()

        def release():
            # 重连或人工重试可能先完成。旧线程只能释放检测到掉线的那次连接。
            with self._close_lock:
                if self._robot is not robot or self._session_id != session:
                    return
                try:
                    self.stop()
                except Exception as exc:
                    self._closing_error = f"断开未完成 {exc}"
                    self._link_error += "，" + self._closing_error
                    logger.exception("拔线后释放失败，连接仍保留")

        self._close_th = threading.Thread(target=release, name="fafu-release", daemon=True)
        self._close_th.start()

    def set_teleop_speed(self, speed_deg_s: float) -> None:
        self._teleop_deg_s = min(LIVE_TELEOP_MAX_DEG_S, number(speed_deg_s, "运动速度", lo=0.01, hi=180))

    def _live_servo_caps(self) -> tuple[float, float]:
        """Hardware envelope at the UI slider maximum, not the latency-sprint values."""
        cap = math.radians(LIVE_TELEOP_MAX_DEG_S)
        max_vel = cap * 1.15
        max_step = cap / LIVE_SERVO_RATE_HZ * 1.25
        return max_vel, max_step

    def _slew_live_cmd(self, goal: list[float], dt: float) -> list[float]:
        """Advance the sent pose toward ``goal`` at UI speed. Live only."""
        dt = min(0.05, number(dt, "周期", lo=0))
        max_step = min(self._live_servo_caps()[1], math.radians(self._teleop_deg_s) * dt)
        cur = self._servo_cmd_rad
        if cur is None:
            cur = self._read_joint_q_rad(self._robot)
        # 所有轴使用同一个比例，保持已验证的关节插值段。
        distance = self._max_abs_delta(cur, goal)
        return six(goal) if distance <= max_step else self._interp_q(cur, goal, max_step / distance)

    def _near_q(self, a: list[float] | None, b: list[float] | None, tol: float = HOME_ARRIVE_RAD) -> bool:
        if a is None or b is None:
            return False
        return all(abs(x-y) <= tol for x, y in zip(six(a), six(b)))

    def _note_stream(self) -> None:
        self._stream_rx_mono = control_now()

    def _hold_stream_pose(self) -> None:
        """Keep 100 Hz servo_j at the last commanded pose. Do not servo_end.

        Official firmware brakes (no holding torque) if a servo session goes
        silent for watchdog_ms. Ending the session on key-up / 发送位置到位
        was dropping a raised arm. Same-pose servo_j writes feedforward vel 0.
        """
        if self._brake_latched or self._power_off_latched or self._connection_enable_pending:
            self._servo_intent = False
            self._parked = True
            self._freeze_needed = False
            return
        # A native move or external displacement can leave the cached servo
        # command behind. Parking must never drive back to that obsolete pose.
        hold = self._servo_cmd_rad or self._stream_q_rad
        if not self._servoing or not self._servo_cmd_is_current():
            hold = self._adopt_measured_cmd()
        if hold is None:
            robot = self._robot
            if robot is not None:
                try:
                    hold = self._read_joint_q_rad(robot)
                except Exception:
                    hold = None
        if not hold:
            self._servo_intent = False
            self._parked = True
            self._freeze_needed = True
            return
        self._stream_q_rad = list(hold)
        self._target_deg = [math.degrees(x) for x in hold[: self.n]]
        self._servo_intent = True
        self._parked = True
        self._freeze_needed = False
        self._note_stream()

    def _geometry(self):
        if self._robot is not None and (self._model is None or self._model_error):
            raise ValueError(self._model_error or "运动前需要核验机械臂模型")
        return JointGeometry(self.limits, self._model)

    def _lerp_clears_table(self, a_deg, b_deg):
        return self._geometry().clear(a_deg, b_deg)

    def _max_abs_delta(self, a: list[float], b: list[float]) -> float:
        return max(abs(x-y) for x, y in zip(six(a), six(b)))

    def _interp_q(self, a, b, t):
        u = number(t, "插值比例", lo=0, hi=1)
        return [x + (y-x)*u for x, y in zip(six(a), six(b))]

    def _shoulder_safe_waypoints(self, q_now_deg, q_goal_deg):
        return self._geometry().via(q_now_deg, q_goal_deg)

    def _replay_approach_waypoints(self, q_now_deg, q_goal_deg):
        return self._geometry().via(q_now_deg, q_goal_deg, purpose="approach")

    def _home_waypoints_deg(self, q_deg):
        return self._geometry().via(q_deg, [0.] * self.n, purpose="home")

    def _measured_deg(self) -> list[float]:
        if self._robot is None:
            raise ValueError("未连接，当前姿态未知")
        try:
            return [math.degrees(x) for x in self._read_joint_q_rad(self._robot)]
        except Exception as exc:
            raise ValueError(f"当前姿态未知 {exc}") from exc

    def _servo_cmd_is_current(self) -> bool:
        """True when the last ``servo_j`` target still matches the measured pose."""
        if self._servo_cmd_rad is None or self._robot is None:
            return False
        try:
            meas = self._read_joint_q_rad(self._robot)
        except Exception:
            return False
        return self._near_q(self._servo_cmd_rad, meas, tol=STALE_CMD_RAD)

    def _adopt_measured_cmd(self) -> list[float] | None:
        """恢复仅采信实测，不使用制动前的旧目标。"""
        robot = self._robot
        q: list[float] | None = None
        if robot is not None:
            try:
                q = self._read_joint_q_rad(robot)
            except Exception:
                q = None
        if not q:
            self._servo_cmd_rad = self._stream_q_rad = None
            return None
        self._servo_cmd_rad = list(q)
        self._stream_q_rad = list(q)
        self._target_deg = [math.degrees(x) for x in q[: self.n]]
        return self._servo_cmd_rad

    def _start_joint_path(self, waypoints_rad: list[list[float]], speed_deg_s: float, *, approach=False) -> None:
        if not waypoints_rad:
            raise ValueError("缺少关节路径")
        wps = [six(p, "路径顶点") for p in waypoints_rad]
        current = (self._servo_cmd_rad if self._servoing and self._servo_cmd_is_current()
                   else self._read_joint_q_rad(self._robot))
        start = six(current, "起始实测")
        distance, prior = 0.0, start
        # 再核对实际发送起点。它可能与操作员点击或文件预检时的实测姿态不同。
        self._geometry().require(list(map(math.degrees, start)),
                                 (list(map(math.degrees, p)) for p in wps), "关节路径")
        for pose in wps:
            distance += math.degrees(self._max_abs_delta(prior, pose))
            prior = pose
        with self._access.commit(self._robot):
            self.set_teleop_speed(speed_deg_s)
            self._path_seconds = distance/self._teleop_deg_s
            self._home_path = wps
            self._parked = self._hold_latched = self._freeze_needed = False
            self._servo_intent = True
            self._servo_cmd_rad = start
            self._stream_q_rad = list(start)
            self._target_deg = [math.degrees(x) for x in wps[-1]]
            if not approach:
                self._joint_action.begin(self._target_deg, control_now())
            self._note_stream()

    @property
    def is_homing(self) -> bool:
        return bool(self._home_path) or bool(self._replay)

    @property
    def is_replaying(self) -> bool:
        return bool(self._replay)

    def submission_mark(self) -> SubmissionMark:
        return SubmissionMark(self._joint_action.origin.identifier, self._grip.origin.identifier)

    def joint_receipt(self, *, after: SubmissionMark | None = None) -> dict:
        """无基线时只供查看。受理回执需核对本次提交，动作完成仍由实测决定。"""
        action = self._joint_action
        event = action.event
        if after is not None:
            action.origin.require_new(event.get("id"), after.joint_id, "关节")
        if not event.get("id"):
            raise ValueError("缺少关节动作编号")
        return {"joint_id": event["id"], "seconds": self._path_seconds, "goal": list(event["target_deg"])}

    def gripper_receipt(self, *, after: SubmissionMark | None = None) -> dict:
        event = self._grip.snapshot()
        if after is not None:
            self._grip.origin.require_new(event.get("id"), after.grip_id, "夹爪")
        if not event.get("id") or event.get("kind") not in ("open", "close", "angle"):
            raise ValueError("缺少夹爪动作编号")
        if event["kind"] == "angle":
            return {"grip_id": event["id"], "deg": event["target_deg"], "effort": event["effort"]}
        return {"grip_id": event["id"], "open": event["kind"] == "open", "effort": event["effort"]}

    def _traj_snap(self) -> dict[str, Any]:
        rec = self._rec
        rec_s = 0.0
        if rec is not None:
            rec_s = max(0.0, control_now() - rec.t0)
        return {
            "recording": rec is not None,
            "rec_frames": int(rec.count) if rec is not None else 0,
            "rec_s": rec_s,
            "rec_teach": self._rec_teach,
            "rec_error": self._rec_error,
            "rec_channel": self._rec_channel,
            "rec_closing": bool(rec and not rec.accepting),
            "replay_active": bool(self._replay),
            "traj_file": self._traj_name,
        }

    def _abort_replay(self, *, hold: bool = True) -> None:
        replay, self._replay = self._replay, None
        if replay is not None:
            if self._replay_result.get("status") != "failed":
                self._replay_result = replay.snapshot("cancelled", "回放已中断")
            self._home_path = []
            if hold:
                self._hold_stream_pose()

    def path_spec(self):
        return PathSpec(self.limits, self.gripper_limits, self._model,
                        gripper_effort_limit=self._gripper_effort_limit)

    def _record_modes(self):
        if self._ctrl_mode in FLOAT_MODES and native_feedback(self._robot):
            return (MIT,)
        return (POSITION,)

    def _restore_record_mode(self, rec):
        if self._access.latched or self._access.closing or self._power_off_latched:
            return "急停、断开或去使能已撤销录制，未恢复旧模式"
        if self._writer_err or self._connection_enable_pending:
            return "写入状态未确认，未恢复旧模式"
        if self._ctrl_mode == rec.prior_mode:
            return None
        try:
            reason = self._change_ctrl_mode(rec.prior_mode)
        except Exception as exc:
            reason = str(exc) or type(exc).__name__
        if reason or self._ctrl_mode != rec.prior_mode:
            return f"恢复 {rec.prior_mode} 失败 {reason or '模式未确认'}"
        return None

    def _stop_recording(self, *, restore=False, expected=None) -> str | None:
        with self._model_lock:
            rec = self._rec
            if rec is None or (expected is not None and rec is not expected):
                return None
            if restore and rec.accepting:
                try:
                    rec.capture(self._samples(self._robot), control_now(), self._record_modes())
                except Exception as exc:
                    rec.request_end(f"录制结束采样失败 {exc}")
            rec.request_end()
            mode_error = self._restore_record_mode(rec) if restore else None
            try:
                failure = rec.finish()
            except RuntimeError as exc:
                self._rec_error = "，".join(filter(None, (str(exc), mode_error)))
                raise RuntimeError(self._rec_error) from exc
            self._rec = None
            self._rec_error = "，".join(filter(None, (failure, mode_error)))
            if failure:
                self._traj_name = ""
            elif mode_error:
                self._rec_error = "录制已保存，" + mode_error
            return self._rec_error or None

    @guarded_command
    def record_start(self, name: str | None = None, teach: str | None = None, *,
                     append_from: str | None = None, include_gripper=None, expected_sha256=None) -> str | None:
        if not self._model_lock.acquire(blocking=False):
            return "正在切换模型、模式或收尾录制"
        try:
            return self._begin_recording(name, teach, append_from, include_gripper, expected_sha256)
        finally:
            self._model_lock.release()

    def _begin_recording(self, name, teach, append_from, include_gripper, expected_sha256):
        robot = self._robot
        if robot is None:
            return "机械臂未连接"
        if not self.allow_motion:
            return "真臂当前只读，不能录制"
        if self._power_off_latched or self._connection_enable_pending:
            return "机械臂已去使能，请先使能"
        if self._rec is not None:
            return "已在录制或收尾"
        if self.has_motion_target() or self._interruption.get("status") == "stopping":
            return "请先停止回放或当前运动并确认结果"
        error = self._authorize_motion()
        if error:
            return error
        prior = self._ctrl_mode
        kind = (teach or ("drag" if prior in ("Gravity", "Gra+Fri") else "soft")).strip().lower()
        if kind not in ("drag", "soft"):
            return "仅支持拖臂或软件录制"
        mode = ("Gravity" if teach else prior) if kind == "drag" else "Position"
        rec = None
        try:
            # 耗时前缀读取和写文件在切模式前完成。旧调用返回时必须再次核对同一代次。
            rec = Recording(name, kind, mode, prior, self.path_spec(), self.has_gripper,
                            append_from=append_from, include_gripper=include_gripper,
                            expected_sha256=expected_sha256)
            self._access.check(robot)
            rec.validate(self._samples(robot), control_now(), self._record_modes(), start=True)
            if mode != prior:
                error = self._change_ctrl_mode(mode)
                if error:
                    raise ValueError(error)
            self._access.check(robot)
            error = self._authorize_motion()
            if error or self._ctrl_mode != mode:
                raise ValueError(error or "示教模式未确认")
            if mode in FLOAT_MODES and self._use_sdk_float() and not self._float_writer_active():
                raise ValueError("重力线程未启动")
            rec.begin(self._samples(robot), control_now(), self._record_modes())
            with self._access.commit(robot):
                if rec.error:
                    raise ValueError(rec.error)
                self._traj_name = rec.path.name
                self._rec_channel = "required" if rec.with_grip else "none"
                self._rec_error = ""
                self._rec_teach = kind
                self._rec = rec
            return None
        except Exception as exc:
            errors = [str(exc) or type(exc).__name__]
            if rec:
                rec.request_end(errors[0])
                errors.append(self._restore_record_mode(rec))
                try:
                    rec.finish()
                except Exception as finish:
                    if rec.thread.is_alive():
                        self._rec = rec
                    errors.append(f"录制收尾失败 {finish}")
            self._rec_error = "，".join(filter(None, errors))
            return self._rec_error

    @guarded_command
    def record_stop(self) -> str | None:
        if self._rec is None:
            return self._rec_error or None
        return self._stop_recording(restore=True)

    def delete_traj(self, path: str, *, expected_sha256=None) -> str | None:
        if self._rec is not None:
            return "请先停止录制再删除"
        if self._replay:
            return "回放中请先停止再删除"
        try:
            gone = delete_recording(path, expected_sha256=expected_sha256)
        except (ValueError, FileNotFoundError) as exc:
            return str(exc)
        except OSError as exc:
            return f"删除失败: {exc}"
        if self._traj_name == gone.name:
            self._traj_name = ""
        return None

    def rename_traj(self, path: str, dest: str, *, expected_sha256=None) -> str | None:
        if self._rec is not None:
            return "请先停止录制再重命名"
        if self._replay:
            return "回放中请先停止再重命名"
        try:
            old = resolve_traj_path(path)
            new = rename_recording(path, dest, expected_sha256=expected_sha256)
        except FileNotFoundError as exc:
            return str(exc)
        except FileExistsError as exc:
            return str(exc)
        except ValueError as exc:
            return str(exc)
        except OSError as exc:
            return f"重命名失败: {exc}"
        if self._traj_name == old.name:
            self._traj_name = new.name
        return None

    @guarded_command
    def replay_start(self, path: str, rate: float = 1.0, speed_deg_s: float = 40.0) -> str | None:
        # 嵌入式直接入口与工作台使用同一准备契约。控制循环只调用 replay_prepared。
        try:
            spec = self.path_spec()
            rate = number(rate, "回放倍率", lo=0.5, hi=1)
            prepared = prepare_file(resolve_traj_path(path), spec, rate=rate)
        except OSError as exc:
            return str(exc)
        return self._adopt_replay(prepared, rate, approach_speed(speed_deg_s), uuid.uuid4().hex)

    @guarded_command
    def replay_prepared(self, path: PreparedTrajectory, rate: float, speed_deg_s: float,
                        operation: str) -> str | None:
        return self._adopt_replay(path, rate, speed_deg_s, operation)

    def _adopt_replay(self, path, rate, speed_deg_s, operation):
        if self._rec or self.has_motion_target():
            return "请先停止录制或运动"
        if self._float_writer_active() or self._ctrl_mode != "Position":
            return "请先切回 Position 再回放"
        blocked = self._authorize_motion()
        if blocked:
            return blocked
        spec = self.path_spec()
        if path.model_sha256 != spec.model.sha256:
            return "预检后模型已变化"
        path.check_rate(rate, spec)
        if path.channel.active:
            reason = self._gripper_offline_reason(self._robot)
            if reason:
                return reason
        approach = number(speed_deg_s, "实际接近速度", lo=0.01, hi=approach_speed(180))
        self._start_approach(path, approach)
        with self._access.commit(self._robot):
            self._replay = Replay(path, operation, rate, approach,
                                  control_now() + self._path_seconds * 1.25 + ARRIVAL_TIMEOUT_S)
            self._traj_name = path.name
            self._replay_result = self._replay.snapshot()
        return None

    def replay_receipt(self, path: PreparedTrajectory, rate: float, speed_deg_s: float, operation: str) -> dict:
        """从执行器读回本次接管的不可变对象，不重新打开文件或用请求参数拼回执。"""
        replay = self._replay
        if (replay is None or replay.operation != operation or replay.path is not path
                or replay.rate != rate or replay.approach_speed != speed_deg_s or replay.paused_at is not None):
            raise ValueError("回放未接管本次预检内容或尚未恢复")
        return {"sha256": replay.path.sha256, "file": replay.path.name, "duration": replay.path.duration,
                "operation": replay.operation, "rate": replay.rate, "approach_speed": replay.approach_speed}

    def _start_approach(self, path, speed):
        start = list(map(math.degrees, path.sample(0)[0]))
        prior = self._measured_deg()
        points = self._replay_approach_waypoints(prior, start)
        self._start_joint_path([self._q_rad(p) for p in points], speed, approach=True)

    def _record_tick(self, *, validate_only=False) -> None:
        rec, robot = self._rec, self._robot
        if rec is None or robot is None or (not rec.accepting and not rec.error):
            return
        try:
            if rec.error or self._writer_err:
                raise ValueError(rec.error or self._writer_err)
            if self._ctrl_mode != rec.mode or self._model.sha256 != rec.spec.model.sha256:
                raise ValueError("录制模式或模型发生变化")
            capture = rec.validate if validate_only else rec.capture
            capture(self._samples(robot), control_now(), self._record_modes())
        except Exception as exc:
            rec.request_end(f"录制采样失败 {exc}")
            if self._rec is not rec or self._access.latched or self._access.closing:
                return
            self._rec_error = rec.error
            if self._rec_recovery and self._rec_recovery.is_alive():
                return
            # 不能由伺服写线程等待自身停止。失败后的模式交接与用户正常停止走同一条路径。
            try:
                ticket = self._access.issue(robot)
            except Revoked:
                return

            def recover():
                try:
                    with self._access.use(robot, ticket), self._access.command(model_update=False):
                        self._stop_recording(restore=True, expected=rec)
                except Revoked:
                    pass
                except Exception as error:
                    self._rec_error = f"{rec.error}，录制收尾失败 {error}"
                    logger.exception("录制收尾失败")

            th = threading.Thread(target=recover, name="station-record-recovery", daemon=True)
            self._rec_recovery = th
            th.start()

    def _advance_replay(self, replay, samples):
        q = replay.advance(control_now(), min(self._servo_dt, math.degrees(self._live_servo_caps()[1]) /
                                                   max(1e-9, replay.path.peak_deg_s * replay.rate)),
                           samples, self._grip.snapshot(), self._queue_replay_grip)
        with self._access.commit(self._robot):
            if self._replay is not replay:
                raise Revoked("回放已撤销")
            if replay.phase == "completed":
                self._replay_result = replay.snapshot("completed")
                self._replay = None
                self._parked = self._hold_latched = True
                return
            if q is not None:
                self._stream_q_rad = six(q)
                self._target_deg = list(map(math.degrees, q))
                self._servo_intent = True
                self._parked = self._hold_latched = False
                self._note_stream()
            self._replay_result = replay.snapshot()

    def _queue_replay_grip(self, deg):
        lo, hi = self.gripper_limits
        value = number(deg, "轨迹夹爪目标", lo=lo-1e-9, hi=hi+1e-9)
        return self._queue_gripper("angle", min(hi, max(lo, value)))

    def _q_rad(self, q_deg: list[float]) -> list[float]:
        return [math.radians(x) for x in six(q_deg)]

    def _make_servo_opts(self):
        if self._servo_opts is not None:
            return self._servo_opts
        if native_feedback(self._robot):
            # 导入失败必须阻止启动。真实 SDK 不接受无约束的替代配置。
            from fafu_robot_controller import ServoOpts
        else:
            ServoOpts = SimpleNamespace
        max_vel, max_step = self._live_servo_caps()
        self._servo_opts = ServoOpts(watchdog_ms=SERVO_WATCHDOG_MS, max_vel=max_vel,
                                     max_step_rad=max_step, max_lag_rad=0.2,
                                     rate_hz=LIVE_SERVO_RATE_HZ, lag_abort_consecutive=1,
                                     lookahead_time=0.0, feedforward_vel=True, use_mit=False)
        return self._servo_opts

    @staticmethod
    def _flag_enabled(robot: Any) -> bool:
        return state_flag(robot, "is_enabled") is True

    def _sdk_joint_ids(self, robot: Any) -> list[int]:
        ids = [int(m) for m in list(
            getattr(robot, "_joint_motor_ids", None)
            or getattr(robot, "joint_motor_ids", [])
            or []
        )]
        return ids

    def _vec_to_sdk(self, values: list[float], robot: Any) -> list[float]:
        ids = self._sdk_joint_ids(robot)
        if self.n != 6 or ids != list(range(1, 7)):
            raise ValueError(f"关节顺序或数量不正确 {ids}")
        return six(values, "SDK 六轴指令")

    def _q_to_sdk(self, q_rad: list[float], robot: Any) -> list[float]:
        return self._vec_to_sdk(q_rad, robot)

    def _q_from_sdk(self, q_sdk: list[float], robot: Any, fallback=None) -> list[float]:
        # 保留旧签名，严禁用命令或零填补实测。
        return self._vec_to_sdk(q_sdk, robot)

    def _read_joint_q_rad(self, robot: Any) -> list[float]:
        return self._q_from_sdk(robot.get_joint_values(prefer_cache=True), robot)

    def _gripper_offline_reason(self, robot: Any) -> str | None:
        if not self.has_gripper:
            return "未配置夹爪"
        try:
            samples, authorized = self._sample_batch(robot)
            problem = samples[self.gripper_id].problem(control_now())
            if problem:
                return "夹爪 M7 " + problem
            if not authorized:
                return "夹爪 M7 未获授权，请核实状态后重新使能"
            return None
        except Exception as exc:
            return f"夹爪 M7 反馈不可用 {exc}"

    def _axes_error(self, robot, modes=(POSITION,)):
        if self._sdk_joint_ids(robot) != list(range(1, 7)):
            return "站控要求完整的 J1–J6"
        try:
            if native_feedback(robot):
                robot.joint_snapshot(modes)
            else:
                samples = self._samples(robot)
                now = control_now()
                for mid in range(1, 7):
                    reason = samples[mid].problem(now, modes)
                    if reason:
                        return f"J{mid} {reason}"
        except Exception as exc:
            return f"六轴反馈无效 {exc}"
        return None

    def _check_position_writer(self):
        """只读准入。写者不能自行重试使能、切模式或复位。"""
        blocked = self.refuse_motion()
        if blocked:
            return blocked
        robot = self._robot
        if self._float_writer_active():
            return "重力/阻抗环占用写者，不能 enable"
        if _robot_state_name(robot) in ("dead", "disconnected", "estop"):
            return "设备不可用，请核查连接和急停"
        self._access.check(robot)
        return self._axes_error(robot)

    def _request_enable(self):
        """仅由明确的 set_powered(True) 调用，写后逐轴核实。"""
        robot = self._robot
        self._access.check(robot)
        try:
            before = self._samples(robot)
            for mid in range(1, 7):
                sample = before[mid]
                if sample.reason or sample.limit_error or sample.fault:
                    return f"J{mid} {sample.reason or sample.limit_error or '故障 ' + str(sample.fault)}"
            self._access.check(robot)
            if robot.enable(allow_motor_reset=False) is False:
                raise RuntimeError("驱动拒绝使能")
            rows = (dict(robot.mode_results) if native_feedback(robot)
                    else mode_rows(self._samples(robot), self._mode_ids(),
                                   POSITION, now=control_now(), sent=True, previous=before))
            with self._access.commit(robot):
                self._mode_results = rows
            failed = mode_failure({m: r for m, r in rows.items() if m <= 6})
            if failed or not set(range(1, 7)).issubset(self._mode_results):
                return f"位置环未确认 {failed or '缺轴'}"
        except Exception as exc:
            if native_feedback(robot) and not self._brake_latched:
                self._mode_results = dict(robot.mode_results)
            return f"使能失败 {exc}"
        return self._axes_error(robot)

    def _set_user_enabled(self, enabled: bool) -> None:
        self._user_enabled = bool(enabled)

    def _active_modes(self, robot):
        if self._ctrl_mode in FLOAT_MODES:
            return (MIT,) if native_feedback(robot) else (POSITION, MIT)
        return (POSITION,)

    def _authorize_motion(self) -> str | None:
        if self._interruption.get("status") == "stopping":
            return "正在核实停止状态"
        blocked = self.refuse_motion()
        if blocked:
            return blocked
        robot = self._robot
        if not self._user_enabled and not (self.backend == "sim" and self._flag_enabled(robot)):
            return MOTION_NEEDS_ENABLE
        return self._axes_error(robot, self._active_modes(robot))

    def _servo_writer_idle(self) -> bool:
        return (not self._servoing and not self._servo_intent and not self._writer_busy
                and self._writer_conflict() is None)

    def _wait_servo_idle(self, timeout: float = 0.8) -> bool:
        deadline = time.perf_counter() + timeout
        while time.perf_counter() < deadline:
            if self._servo_writer_idle():
                return True
            time.sleep(0.01)
        return self._servo_writer_idle()

    def _end_servo(self) -> bool:
        robot = self._robot
        conflict = self._writer_conflict()
        if conflict:
            self._writer_err = f"拒绝结束伺服 {conflict}"
            return False
        if robot is None or not self._servoing:
            self._servoing = False
            self._servo_idle.set()
            return True
        try:
            self._access.check(robot)
            if robot.servo_end("hold") is False:
                raise RuntimeError("驱动拒绝结束伺服")
            conflict = writer_problem(robot, servo_owned=False)
            if conflict:
                raise RuntimeError(conflict)
            with self._access.commit(robot):
                self._servoing = False
                self._servo_idle.set()
                if native_feedback(robot):
                    self._mode_results = dict(robot.mode_results)
            return True
        except Exception as exc:
            self._servoing = state_flag(robot, "is_servoing") is not False
            self._writer_err = f"结束伺服失败 {exc}"
            return False

    def _stop_gravity(self, join: bool = True) -> bool:
        return self._torque.shutdown(join=join)

    def _mode_ids(self):
        return [*range(1, 7), *([self.gripper_id] if self.has_gripper else [])]

    def _verify_brakes(self, robot, *, retry):
        ids = self._mode_ids()
        pending = [mid for mid in ids if retry and
                   self._mode_results.get(mid, {}).get("status") != "confirmed"]
        if native_feedback(robot):
            return robot.verify_brakes(pending)
        previous = self._samples(robot)
        if pending and robot.brake() is False:
            raise RuntimeError("驱动拒绝刹车")
        return mode_rows(self._samples(robot), ids, BRAKE, now=control_now(),
                         sent=bool(pending), previous=previous)

    def _apply_brake(self):
        """单独的制动写者。重复请求重新查证，不按控制频率自动重试。"""
        with self._brake_lock:
            while self._brake_latched and self._brake_serial_done < self._stop_serial:
                serial = self._stop_serial
                robot = self._robot
                rows = {}
                error = ""
                if self._access.closing or robot is None or not self.allow_motion:
                    error = "设备未连接或只读，无法确认 BRAKE"
                else:
                    try:
                        rows = self._verify_brakes(robot, retry=True)
                        error = mode_failure(rows)
                        if set(rows) != set(self._mode_ids()):
                            error = "制动结果缺轴"
                    except Exception as exc:
                        error = str(exc) or "刹车调用失败"
                        rows = mode_rows({}, self._mode_ids(), BRAKE, now=control_now(), error=error)
                with self._brake_state_lock:
                    self._brake_serial_done = serial
                    self._mode_results = rows
                    self._brake_applied = not error and serial == self._stop_serial
                    self._brake_error = f"制动未确认 {error}" if error else ""
                    self._servoing = False
                    self._servo_idle.set()
                    self._cancel_intents()
                try:
                    self._stop_recording()
                except Exception as exc:
                    self._writer_err = f"急停后录制收尾失败 {exc}"

    def _freeze_measured_pose(self) -> None:
        """交接必须发出本次实测位置保持。缺少授权或被拒绝均不能报告交接成功。"""
        problem = self._check_position_writer()
        if problem:
            raise RuntimeError(problem)
        robot = self._robot
        self._access.check(robot)
        if robot.hold_position() is False:
            raise RuntimeError("驱动拒绝保持当前姿态")
        self._access.check(robot)
        if self._adopt_measured_cmd() is None:
            raise RuntimeError("保持后实测姿态未知")

    def _ready_for_torque(self, robot, modes):
        """在位置环让出前后都需要完整读数。切换期间以本次交接要求的模式为准。"""
        self._access.check(robot)
        reason = self.refuse_motion()
        if reason:
            return reason
        if not self._user_enabled and not (self.backend == "sim" and self._flag_enabled(robot)):
            return MOTION_NEEDS_ENABLE
        state = _robot_state_name(robot)
        if state != "idle" and not (state == "servoing" and self._servoing):
            return f"机械臂状态异常（{state.upper() or '未知'}），无法启动重力/阻抗"
        reason = self._float_modes_reason(self._samples(robot))
        if reason:
            return reason
        error = self._axes_error(robot, modes)
        return f"关节未就绪，无法进入重力/阻抗 {error}" if error else None

    def _publish_modes(self, rows):
        self._mode_results = rows

    def _start_torque(self, mode, *, restarting=False):
        robot = self._robot
        if not self._wait_servo_idle(1.) or not self._stop_gravity():
            return "上一写线程未退出，拒绝力矩接管"
        entry = self._active_modes(robot) if restarting else (POSITION,)
        error = self._ready_for_torque(robot, entry)
        if error:
            return error
        ticket = self._access.check(robot)
        job = TorqueJob(mode, self._access, ticket, self._binding, self._dyn_ready, entry,
                        self._samples, self._vec_to_sdk, self._publish_modes)
        session = TorqueSession()
        with self._access.commit(robot):
            if self._power_off_latched or self._power_off_requested or self._connection_enable_pending:
                return "使能已变化，拒绝力矩接管"
            self._torque = session
            session.start(job)
        reason = session.startup_error()
        self._access.check(robot)
        if reason:
            if not session.shutdown():
                reason += "，写线程仍在退出"
            self._fail_writer(f"重力/阻抗环启动失败 {reason}")
            return self._writer_err or reason
        return None

    def _leave_mit_for_position(self) -> str | None:
        device = self._robot
        try:
            self._access.check(device)
            problem = self._axes_error(device, (POSITION, MIT))
            if problem:
                return problem
            if native_feedback(device):
                try:
                    rows = device.exit_mit()
                finally:
                    with self._access.commit(device):
                        self._publish_modes(dict(device.mode_results))
            else:
                rows = mode_rows(self._samples(device), range(1, 7), POSITION, now=control_now())
                with self._access.commit(device):
                    self._publish_modes(rows)
            failures = mode_failure(rows)
            if set(rows) != set(range(1, 7)) or failures:
                return "退出重力后位置环未确认 " + (failures or "缺轴")
            return self._axes_error(device)
        except Exception as exc:
            return f"退出重力后未能恢复位置环 {exc}"

    def _reenter_position(self) -> str | None:
        self._servo_intent = False
        if not self._stop_gravity():
            return "重力环未退出，拒绝 Position 接管"
        if not self._wait_servo_idle(1.0):
            return "servo 未结束，拒绝 Position 接管"
        robot = self._robot
        self._access.check(robot)
        if self._brake_latched:
            return "急停锁存中"
        problem = self._leave_mit_for_position()
        if problem:
            return problem
        try:
            self._freeze_measured_pose()
        except Exception as exc:
            return f"位置保持未确认 {exc}"
        self._hold_latched = True
        return None

    def _recover_dead_gravity(self) -> None:
        """故障退出不允许旧线程或控制拍自动重启位置写入。"""
        if self._torque.stop.is_set():
            return
        self._fail_writer(self._torque.error or "重力/阻抗环意外退出")

    def park_joint_path(self) -> None:
        """放弃后续路径。伺服中保留已发目标，未启动伺服时首次写入仍须复核实测。"""
        self._joint_action.end("末点移动已松开")
        following = bool(self._home_path)
        parked_on_command = bool(self._parked and self._servo_intent and self._servo_cmd_rad)
        cmd = list(self._servo_cmd_rad) if self._servo_cmd_rad else None
        self._home_path = []
        if not cmd or not (following or parked_on_command):
            self.hold(abort_path=True)
            return
        self._servo_cmd_rad = cmd
        self._stream_q_rad = list(cmd)
        self._target_deg = [math.degrees(float(x)) for x in cmd[: self.n]]
        self._servo_intent = True
        self._parked = True
        self._hold_latched = True
        self._freeze_needed = False
        self._note_stream()

    def _cancel_gripper(self):
        """取消结果只来自实际设备能力。真机没有已验证的取消手段，禁止猜测保持或松爪。"""
        status, error = self._grip.cancel(self._robot.cancel_gripper if self._is_fake() else None)
        if error:
            if self._interruption.get("status") not in ("stopping", "unknown"):
                self._interruption = {"id": uuid.uuid4().hex, "requested_at": control_now(),
                                      "grip_id": self._grip.serial, "need_gripper": True}
            self._interruption.update(status="unknown", gripper="unknown", reason="夹爪停止未确认 " + error)
        return status

    @guarded_command
    def interrupt(self, *, pause=False, require_gripper=False):
        """停止推进，随后在控制拍内按独立实测确认。不得从未知状态生成新的运动。"""
        if self._interruption.get("status") == "unknown":
            return self._interruption["reason"]
        if self._interruption.get("status") == "stopping":
            if not pause:
                self._abort_replay(hold=False)
                self._interruption["pause"] = False
            return None
        if self._ctrl_mode != "Position" or self._float_writer_active():
            return "请先明确退出重力或阻抗模式"
        now = control_now()
        replay = self._replay
        needs_grip = bool(require_gripper or self._grip.inflight or self._grip.pending
                          or (replay and replay.path.channel.active))
        request = {"id": uuid.uuid4().hex, "status": "stopping", "requested_at": now,
                   "need_gripper": needs_grip, "pause": pause, "grip_id": self._grip.serial}
        self._interruption = request
        self._joint_action.end("已请求暂停" if pause else "已请求停止")
        self._stop_window.reset()
        self._home_path = []
        if pause and replay is not None:
            replay.paused_at = now
            self._replay_result = replay.snapshot("pausing")
        else:
            self._abort_replay(hold=False)
        request["gripper"] = self._cancel_gripper()
        try:
            if request["gripper"] == "unknown":
                raise ValueError(request["reason"])
            if self._writer_err or self._connection_enable_pending or self._power_off_latched:
                raise ValueError(self._writer_err or "未确认使能")
            samples = self._samples(self._robot)
            for mid in range(1, 8 if needs_grip else 7):
                problem = samples[mid].problem(control_now())
                if problem:
                    raise ValueError(f"M{mid} {problem}")
            q = checked_degrees([samples[i].degrees for i in range(1, 7)], self.limits, "停止位置")
            with self._access.commit(self._robot):
                request.update(request_deg=q, request_grip=samples[7].degrees if needs_grip else None)
                self._stream_q_rad = self._q_rad(q)
                self._servo_cmd_rad = list(self._stream_q_rad)
                self._target_deg = list(q)
                self._freeze_needed = False
                self._servo_intent = self._parked = self._hold_latched = True
                self._note_stream()
            return None
        except (ValueError, RuntimeError, KeyError, OSError) as exc:
            reason = str(exc) if "停止未确认" in str(exc) else f"停止未确认 {exc}"
            request.update(status="unknown", reason=reason)
            self._fail_writer(reason)
            return reason

    def _confirm_interruption(self, samples):
        info, now = self._interruption, control_now()
        if now - info["requested_at"] > ARRIVAL_TIMEOUT_S:
            raise ValueError("停止未确认，关节或夹爪未稳定")
        if info.get("after") is None:
            return
        group = [samples[i] for i in range(1, 8 if info["need_gripper"] else 7)]
        for sample in group:
            reason = sample.problem(now)
            if reason:
                raise ValueError(f"停止未确认 M{sample.motor_id} {reason}")
        valid = all(abs(sample.deg_s) <= STILL_DEG_S for sample in group)
        if info["need_gripper"]:
            valid &= abs(samples[7].degrees-info["request_grip"]) <= GRIP_TOL_DEG
        if self._stop_window.update(group, now, valid, after=info["after"]):
            with self._access.commit(self._robot):
                info.update(status="confirmed", confirmed_at=now, stopped_deg=[s.degrees for s in group[:6]],
                            stopped_grip=samples[7].degrees if info["need_gripper"] else None)
                if self._replay and self._replay.paused_at is not None:
                    self._replay_result = self._replay.snapshot("paused")

    @guarded_command
    def resume_replay(self, operation):
        replay = self._replay
        if not replay or replay.operation != operation or replay.paused_at is None:
            return "回放检查点不存在"
        request = self._interruption
        if request.get("status") != "confirmed" or request["gripper"] not in ("idle",):
            return "停止或夹爪结果不允许直接继续"
        err = self._authorize_motion()
        if err:
            return err
        samples = self._samples(self._robot)
        if not at_pose(samples, request["stopped_deg"]):
            return "关节偏离暂停位置"
        if replay.path.channel.active:
            sample = samples[7]
            if sample.problem(control_now()) or abs(sample.degrees-request["stopped_grip"]) > GRIP_TOL_DEG:
                return "夹爪偏离暂停位置"
        if replay.phase == "approach":
            self._start_approach(replay.path, replay.approach_speed)
        else:
            q, _ = replay.path.sample(replay.cursor)
            if not at_pose(samples, list(map(math.degrees, q))):
                return "实测偏离保留的轨迹点，请停止并重新预检"
        with self._access.commit(self._robot):
            replay.resume(control_now())
            self._replay_result = replay.snapshot()
        return None

    def hold(self, *, abort_path: bool = False):
        boolean(abort_path, "中止路径")
        if not self.allow_motion or self._robot is None:
            return
        if self._brake_latched or self._power_off_latched or self._connection_enable_pending:
            self._servo_intent = self._freeze_needed = False
            return
        if self._ctrl_mode != "Position" or self._float_writer_active():
            # 切模式必须走逐轴回读流程，普通松键不能冒充切回 Position。
            return
        if abort_path:
            return self.interrupt()
        if not (self._home_path or self._replay or self._hold_latched):
            self._hold_stream_pose()

    def abort_unverified_motion(self, reason: str, *, require_gripper=False) -> None:
        """本拍已失去授权。即使下一次读数恢复，也不能让队列中的旧指令进入写者。"""
        if self._access.closing or self._brake_latched or self._access.latched:
            return  # 断开和急停有独立的撤销路径。
        # 撤销排队的目标不等于已发帧产生的运动结束，也不能补齐作业要求的 M7 证据。
        unknown = self._servoing or self._grip.inflight or require_gripper
        if unknown and self._interruption.get("status") not in ("unknown", "stopping"):
            self._interruption = {"id": uuid.uuid4().hex, "requested_at": control_now(),
                                  "status": "unknown", "reason": "停止未确认 " + reason,
                                  "grip_id": self._grip.serial, "need_gripper": require_gripper}
        self._fail_writer(self._writer_err or reason)

    def has_motion_target(self) -> bool:
        """区分尚需撤销的动作与只在保持已确认位置的伺服会话。"""
        return bool(self._home_path or self._joint_action.active or self._replay or self._grip.pending or self._grip.inflight
                    or (self._servo_intent and not self._parked))

    def has_pending_motion(self) -> bool:
        """控制拍异常时只能查看现有意图，不可再读取设备或提交保持动作。"""
        return bool(self._servo_intent or self._servoing or self._home_path or self._replay or
                    self._grip.pending or self._grip.inflight or self._writer_busy or self._rec or
                    self._torque.active)

    @property
    def _writer_busy(self):
        return self._servo_writer.locked()

    def servo(self, dt: float) -> None:
        # 同一控制拍覆盖采样、写入、仿真推进和录制。重复进入不排队补发。
        if not self._servo_writer.acquire(blocking=False):
            return
        try:
            robot = self._robot
            if robot is None or self._access.closing or self._brake_latched:
                return
            with self._access.use(robot):
                self._servo_tick(robot, dt)
        except Revoked:
            return
        finally:
            self._servo_writer.release()

    def _servo_tick(self, robot, dt):
        self._servo_dt = min(0.05, number(dt, "控制周期", lo=0))
        simulated = None
        if self.allow_motion and not self._brake_latched:
            rec = self._rec
            if rec and not self._power_off_latched:
                if self._is_fake():
                    # 仿真的 dt 是刚过去的一拍。先验证健康，推进仿真后再给本拍实测打时间戳。
                    simulated = rec
                    self._servo_dt = min(self._servo_dt, rec.simulated_interval(control_now()))
                    self._record_tick(validate_only=True)
                else:
                    self._record_tick()
            try:
                self._flush_writer()
            except Revoked:
                raise
            except Exception as exc:
                self._fail_writer(str(exc) or type(exc).__name__)
                return
        self._access.check(robot)
        step = getattr(robot, "step", None)
        if callable(step):
            step(self._servo_dt)
        if simulated is not None and simulated is self._rec and simulated.accepting:
            self._record_tick()

    def _verify_servo_origin(self, robot, *, planned):
        """首个发送段使用本次会话的实测起点。已预检的路径若偏离起点则取消。"""
        measured = self._read_joint_q_rad(robot)
        if planned:
            if not self._near_q(self._servo_cmd_rad, measured, math.radians(JOINT_TOL_DEG)):
                raise RuntimeError("伺服开始前实测起点变化，需重新准备路径")
        elif not self._parked:
            self._geometry().require(list(map(math.degrees, measured)),
                                     [list(map(math.degrees, self._stream_q_rad))], "跟随首次发送")
        with self._access.commit(robot):
            if not planned and self._parked:
                self._stream_q_rad = list(measured)
                self._target_deg = list(map(math.degrees, measured))
            self._servo_cmd_rad = list(measured)

    def _start_servo_session(self, robot: Any, opts: Any) -> str | None:
        """SDK 报告同一会话从空闲变为运行后，才允许进入第一帧。"""
        try:
            conflict = writer_problem(robot, servo_owned=False)
            if conflict:
                return conflict
            if native_feedback(robot):
                robot.joint_snapshot((robot.MODE_POSITION,))
            self._access.check(robot)
            if robot.servo_start(opts) is False:
                raise RuntimeError("驱动拒绝启动伺服")
            conflict = writer_problem(robot, servo_owned=True)
            if conflict:
                raise RuntimeError(conflict)
            with self._access.commit(robot):
                self._servoing = True
                self._servo_idle.clear()
            return None
        except Exception as exc:
            self._servoing = state_flag(robot, "is_servoing") is not False
            self._writer_err = f"servo_start 失败: {exc}"
            return self._writer_err

    def _fail_writer(self, reason):
        if self._brake_latched or self._access.closing:
            return
        self._writer_err = str(reason)
        self._joint_action.end(self._writer_err, failed=True)
        if self._grip.inflight and self._interruption.get("gripper") != "unknown":
            self._cancel_gripper()
        if self._interruption.get("status") == "stopping":
            self._interruption.update(status="unknown", reason="停止未确认 " + self._writer_err)
        if self._interruption.get("status") == "unknown" and "停止未确认" not in self._writer_err:
            stopped = self._interruption["reason"]
            self._writer_err = stopped if self._writer_err in stopped else f"{self._writer_err}，{stopped}"
        logger.error("停止普通写入 %s", self._writer_err)
        self._grip.revoke(str(reason))
        if self._replay:
            self._replay_result.update(status="failed", reason=str(reason))
        self._cancel_intents()
        self._connection_enable_pending = True
        self._servoing = self._servoing and state_flag(self._robot, "is_servoing") is not False
        if not self._servoing:
            self._servo_idle.set()

    def _flush_writer(self) -> None:
        robot = self._robot
        if robot is None or not self.allow_motion:
            return
        if self._power_off_latched or self._connection_enable_pending:
            if self._power_off_requested:
                self._finish_power_off()
            return
        if self._brake_latched:
            return
        conflict = self._writer_conflict()
        if conflict:
            raise RuntimeError(conflict)
        if self._float_writer_active():
            return
        if self._torque.thread is not None and self._ctrl_mode in FLOAT_MODES and not self._torque.stop.is_set():
            self._recover_dead_gravity()
            return
        replay = self._replay
        replaying = replay is not None and replay.paused_at is None
        following_path = bool(self._home_path)
        stopping = self._interruption.get("status") == "stopping"
        need_samples = replaying or self._grip.monitoring or stopping or self._joint_action.confirming
        samples = self._samples(robot) if need_samples else {}
        if self._joint_action.confirming:
            with self._access.commit(robot):
                self._joint_action.observe(samples, control_now())
        if stopping:
            self._confirm_interruption(samples)
        if self._grip.monitoring:
            simulated = self._is_fake()
            with self._access.commit(robot):
                self._grip.observe(samples[self.gripper_id], control_now(), simulated=simulated)
        if replaying:
            self._advance_replay(replay, samples)
        if following_path:
            self._advance_home()
        elif not replaying and (
            self._servo_intent
            and self._stream_q_rad is not None
            and not self._parked
            and (control_now() - self._stream_rx_mono) > STREAM_IDLE_S
        ):
            self._hold_stream_pose()
        if self._servo_intent and self._stream_q_rad is not None:
            self._freeze_needed = False
            err = self._check_position_writer()
            if err:
                raise RuntimeError(err)
            if not self._servoing:
                self._verify_servo_origin(robot, planned=following_path or replaying or stopping)
                err = self._start_servo_session(robot, self._make_servo_opts())
                if err:
                    raise RuntimeError(err)
            q_send = six(self._stream_q_rad, "伺服目标")
            if (not self._is_fake() or self._rec) and not following_path and not replaying:
                q_send = self._slew_live_cmd(q_send, self._servo_dt)
            goal_deg = checked_degrees(list(map(math.degrees, q_send)), self.limits, "伺服目标")
            # 控制拍可能跨过插值拐点。复核相邻两次实际目标的直连段，停止保持除外。
            if self._servo_cmd_rad and not stopping and q_send != self._servo_cmd_rad:
                self._geometry().require(list(map(math.degrees, self._servo_cmd_rad)), [goal_deg], "发送段")
            self._access.check(robot)
            try:
                sent = robot.servo_j(self._q_to_sdk(q_send, robot))
            except Exception as exc:
                raise RuntimeError(f"servo_j 失败 {exc}") from exc
            if sent is not True:
                raise RuntimeError(getattr(robot, "_servo_aborted_reason", "") or "servo_j 未发送")
            with self._access.commit(robot):
                self._joint_serial += 1
                self._joint_sent_at = control_now()
                if following_path and not replaying:
                    self._joint_action.sent(self._joint_serial, self._joint_sent_at, not self._home_path)
                if stopping and self._interruption.get("after") is None:
                    self._interruption["after"] = self._joint_sent_at
                self._servo_cmd_rad = list(q_send)
                if replaying and self._replay is replay:
                    replay.sent(self._joint_sent_at, approaching=bool(self._home_path))
        elif self._servoing and not self._end_servo():
            raise RuntimeError(self._writer_err or "结束伺服失败")
        if self._freeze_needed:
            if not self._servoing:
                self._freeze_measured_pose()
            self._freeze_needed = False
            self._hold_latched = True
        grip = self._grip.pending
        if grip is not None:
            self._apply_pending_grip(grip)

    def _apply_pending_grip(self, grip: GripRequest) -> None:
        robot = self._robot
        try:
            problem = self._check_position_writer() or self._gripper_offline_reason(robot)
            if problem:
                raise RuntimeError(problem)
            sample = self._samples(robot)[self.gripper_id]
            reason = sample.problem(control_now())
            if reason:
                raise RuntimeError(reason)
            cmd = {"block": False, "effort": grip.effort}
            with self._access.commit(robot):
                if not self._grip.dispatch(grip):
                    return  # 预检期间撤销或替换了队列，不可复活旧目标。
            if grip.kind == "angle":
                result = robot.gripper_control(math.radians(grip.target_deg), is_radians=True, **cmd)
            else:
                result = (robot.open_gripper if grip.kind == "open" else robot.close_gripper)(**cmd)
            if result is False:
                raise RuntimeError("驱动拒绝夹爪指令")
            with self._access.commit(robot):
                accepted = self._grip.sent(grip, sample, control_now())
            if not accepted:
                raise RuntimeError("夹爪调用返回时目标已撤销，停止未确认")
        except Revoked:
            raise
        except Exception as exc:
            self._grip.failed(grip, str(exc))
            if self._is_fake() and self._grip.snapshot().get("cancel_status") == "unknown":
                # 迟到或部分成功的模拟写入仍可能改变目标。清掉它，保留停止未知的结论。
                try:
                    robot.cancel_gripper()
                except Exception:
                    logger.exception("模拟器未能清除迟到的夹爪目标")
            raise RuntimeError(f"夹爪 M7 发送失败 {exc}") from exc

    def _end_stream(self, timeout: float | None = None) -> str | None:
        """Ask the 100 Hz tick to close servo, then allow move_j / home / path.

        ``servo_start`` / ``servo_j`` / ``servo_end`` must stay on that writer
        thread (live SDK raises BusyError otherwise). Fake has no such rule, so
        if the tick missed the close we end the session here as a last resort.
        Errors are returned to the UI — never swallowed.
        """
        if timeout is None:
            timeout = 0.12 if self._is_fake() else 0.5
        self._servo_intent = False
        if self._wait_servo_idle(timeout):
            return None
        if self._is_fake() or self._robot is None:
            self._end_servo()
        if not self._servo_writer_idle():
            return "servo 未结束，请稍候再发关节/复位/路点"
        return None

    @guarded_command
    def apply_targets(
        self,
        q_deg: list[float],
        speed_deg_s: float,
        stream: bool = False,
        *,
        safe_shoulder: bool = True,
    ) -> str | None:
        boolean(stream, "跟随")
        boolean(safe_shoulder, "肩关节避障")
        blocked = self.refuse_motion()
        if blocked:
            logger.warning("忽略关节目标: %s", blocked)
            return blocked
        if self._float_writer_active() or self._ctrl_mode in ("Gravity", "Gra+Fri"):
            return "重力/阻抗环运行中请先切回 Position"
        if self._replay:
            return "请先停止回放"
        robot = self._robot
        err = self._authorize_motion()
        if err:
            return err
        q_deg = checked_degrees(q_deg, self.limits)
        speed_deg_s = number(speed_deg_s, "关节速度", lo=0.01, hi=180)
        if stream and (self._home_path or self._joint_action.active):
            return "正在执行关节路径，请先停止"
        if stream:
            current = self._servo_cmd_rad if self._servoing and self._servo_cmd_rad else self._read_joint_q_rad(robot)
            self._geometry().require(list(map(math.degrees, current)), [q_deg], "关节跟随")
            goal = self._q_rad(q_deg)
            if self._parked and self._near_q(goal, current, math.radians(STREAM_RESTART_DEG)):
                return None
            with self._access.commit(robot):
                self._parked = False
                self.set_teleop_speed(speed_deg_s)
                self._target_deg = list(q_deg)
                self._hold_latched = self._freeze_needed = False
                self._stream_q_rad = goal
                self._servo_intent = True
                self._note_stream()
            return None
        # Sim used to servo_end (~120 ms) then move_j. That extra wait, plus
        # independent-axis crawl, made the twin lag the live arm. Same 100 Hz
        # synchronized servo path as hardware.
        err = self._authorize_motion()
        if err:
            return err
        now = self._measured_deg()
        if safe_shoulder:
            wps = [self._q_rad(p) for p in self._shoulder_safe_waypoints(now, q_deg)]
        else:
            wps = [self._q_rad(q_deg)]
        self._start_joint_path(wps, speed_deg_s)
        return None

    def park_stream(self) -> None:
        """Freeze leftover follow/keyboard servo at the last commanded pose."""
        if self._ctrl_mode in ("Gravity", "Gra+Fri"):
            # A page change / slider release must never start a position
            # writer while the arm is being led by hand.
            return
        if self._home_path or self._replay or not self._servo_intent or self._parked:
            return
        self._hold_stream_pose()

    def _queue_gripper(self, kind, target, effort=None):
        checked = self._checked_effort(effort) if effort is not None else None
        with self._access.commit(self._robot):
            if self._interruption.get("status") in ("stopping", "unknown"):
                raise ValueError("停止未确认")
            if self._connection_enable_pending or self._power_off_latched or self._writer_err:
                raise ValueError(self._writer_err or ENABLE_UNCONFIRMED)
            value = self._gripper_effort if checked is None else checked
            serial = self._grip.queue(kind, float(target), value, control_now())
            self._gripper_effort = value
            self._hold_latched = False
            return serial

    def _checked_effort(self, effort):
        return gripper_effort(effort, self._gripper_effort_limit)

    @guarded_command
    def set_gripper_effort(self, effort: int) -> str | None:
        self._gripper_effort = self._checked_effort(effort)
        return None

    @guarded_command
    def set_gripper_open(self, open_: bool, effort: int | None = None) -> str | None:
        blocked = self._authorize_motion()
        if blocked:
            logger.warning("忽略夹爪: %s", blocked)
            return blocked
        if self._float_writer_active():
            return "重力/阻抗环运行中请先切回 Position 再动夹爪"
        robot = self._robot
        if robot is not None:
            blocked_g = self._gripper_offline_reason(robot)
            if blocked_g:
                return blocked_g
        if not isinstance(open_, bool):
            return "开合状态必须是布尔值"
        self._queue_gripper("open" if open_ else "close", self.gripper_limits[1 if open_ else 0], effort)
        return None

    @guarded_command
    def set_gripper_deg(self, deg: float, effort: int | None = None) -> str | None:
        blocked = self._authorize_motion()
        if blocked:
            return blocked
        if self._float_writer_active():
            return "重力/阻抗环运行中请先切回 Position 再动夹爪"
        robot = self._robot
        if robot is not None:
            blocked_g = self._gripper_offline_reason(robot)
            if blocked_g:
                return blocked_g
        lo, hi = self.gripper_limits
        value = number(deg, "夹爪目标", lo=lo, hi=hi)
        self._queue_gripper("angle", value, effort)
        return None

    def _advance_home(self) -> None:
        """Follow remaining vertices at UI speed with synchronized joints.

        Intermediate corners are fly-by: leftover step continues into the next
        segment in the same tick. Only the final pose parks (same-pose servo_j).
        """
        if self._brake_latched:
            self._home_path = []
            self._servo_intent = False
            return
        if not self._home_path:
            return
        dt = min(0.05, number(self._servo_dt, "插补周期", lo=0))
        step = min(self._live_servo_caps()[1], math.radians(self._teleop_deg_s) * dt)
        cur = (six(self._servo_cmd_rad) if self._servo_cmd_rad is not None
               else self._read_joint_q_rad(self._robot))
        remaining = step
        while self._home_path and remaining > 1e-12:
            goal = self._home_path[0]
            dist = self._max_abs_delta(cur, goal)
            if dist <= remaining + 1e-12:
                cur = six(goal)
                remaining -= dist
                self._home_path.pop(0)
            else:
                cur = self._interp_q(cur, goal, remaining / dist)
                remaining = 0.0
        self._stream_q_rad = list(cur)
        self._servo_intent = True
        self._parked = False
        self._note_stream()
        if self._home_path:
            self._target_deg = [math.degrees(x) for x in self._home_path[-1]]
            return
        if self._replay:
            self._parked = False
            self._hold_latched = False
            self._servo_intent = True
            self._note_stream()
            return
        self._parked = True
        self._hold_latched = True
        self._target_deg = [math.degrees(x) for x in cur]

    @guarded_command
    def home(self, speed_deg_s: float) -> str | None:
        blocked = self.refuse_motion()
        if blocked:
            logger.warning("忽略复位: %s", blocked)
            return blocked
        if self._float_writer_active() or self._ctrl_mode in ("Gravity", "Gra+Fri"):
            return "重力/阻抗环运行中请先切回 Position 再复位"
        robot = self._robot
        if robot is None:
            return "机械臂未连接"
        if self._replay:
            return "请先停止回放"
        err = self._authorize_motion()
        if err:
            return err
        spd = min(number(speed_deg_s, "复位速度", lo=0.01, hi=180), HOME_MAX_DEG_S)
        try:
            q_meas = self._read_joint_q_rad(robot)
        except Exception as exc:
            return f"读关节失败: {exc}"
        if self._servoing and self._servo_cmd_is_current():
            q_now = [math.degrees(x) for x in self._servo_cmd_rad or q_meas]
        else:
            q_now = [math.degrees(x) for x in q_meas]
        wps = [self._q_rad(p) for p in self._home_waypoints_deg(q_now)]
        # Use the same timed writer in simulation and on hardware. A native
        # simulator go_home left _servo_cmd_rad at the pre-home pose; the next
        # park (sent before 发送位置) instantly restored that obsolete pose.
        self._start_joint_path(wps, spd)
        return None

    @guarded_command
    def set_ctrl_mode(self, mode: str) -> str | None:
        if not self._model_lock.acquire(blocking=False):
            return "正在切换模型或模式"
        try:
            return self._change_ctrl_mode(mode)
        finally:
            self._model_lock.release()

    def _change_ctrl_mode(self, mode):
        blocked = self.refuse_motion()
        if blocked:
            return blocked
        name = mode.strip() if isinstance(mode, str) else ""
        if name not in ("Position", "Gravity", "Gra+Fri", "Impedance"):
            return f"未知控制模式 {mode!r}"
        if name in FLOAT_MODES:
            error = self._authorize_motion()
            if error:
                return error
        if self._rec is not None and self._rec.accepting and name != self._ctrl_mode:
            return "录制期间不能切换控制模式，请先停止录制"
        robot = self._robot
        if robot is None:
            return "机械臂未连接"
        prev = self._ctrl_mode
        torque = name in FLOAT_MODES and self._use_sdk_float()
        if torque:
            error = self._ready_for_torque(robot, self._active_modes(robot))
            if error:
                return error
        if name == prev:
            if torque and not self._float_writer_active():
                return f"{name} 写线程未运行，请先复核设备状态并切回 Position"
            return None
        if self.has_motion_target() or self._interruption.get("status") == "stopping":
            return "当前动作尚未结束，请先停止并确认再切换模式"
        if name in FLOAT_MODES and not torque:
            reason = self._float_modes_reason(self._samples(robot))
            if reason:
                return reason
        # 前面已经拒绝在进行中的路径和回放。先确认原写者退出，再发布新会话。
        if prev in FLOAT_MODES or name == "Position":
            problem = self._reenter_position()
            if problem and not self._brake_latched and not self._float_writer_active():
                self._fail_writer(problem)
        else:
            problem = self._end_stream(1.)
        if problem:
            return problem
        if torque:
            error = self._start_torque(name)
            if error:
                return error
        elif self._is_fake():
            robot.set_speed_scale(.35 if name == "Impedance" else 1.)
        with self._access.commit(robot):
            if torque and not self._torque.ready:
                return self._torque.error or "交接期间力矩线程已退出"
            self._ctrl_mode = name
            self._hold_latched = False
        return None

    @guarded_command
    def teach_pose(self, q_deg: list[float]) -> str | None:
        blocked = self.refuse_motion()
        if blocked:
            logger.warning("忽略示教: %s", blocked)
            return blocked
        robot = self._robot
        if robot is None:
            return "机械臂未连接"
        if not self._is_fake():
            return "滑条拖动仅用于仿真；真实机械臂请用手引导"
        if self._ctrl_mode not in ("Gravity", "Gra+Fri"):
            return "仿真拖动仅在 Gravity / Gra+Fri 模式可用"
        blocked = self._authorize_motion()
        if blocked:
            return blocked
        target = checked_degrees(q_deg, self.limits, "示教位置")
        if self._servoing:
            return "伺服尚未退出"
        robot.teleport(self._q_rad(target), is_radians=True)
        with self._access.commit(robot):
            self._servo_intent = False
            self._home_path = []
            self._target_deg = target
            self._servo_cmd_rad = self._q_rad(target)
            self._stream_q_rad = list(self._servo_cmd_rad)
            self._parked = True
        return None

    def _fk_xyz_rot(self, q_rad: list[float], robot: Any) -> tuple[list[float], Any]:
        """End-effector pose. SDK FK needs pinocchio; station URDF IK does not."""
        q_rad = six(q_rad)
        if self._model_error:
            raise ValueError(self._model_error)
        if self._dyn_ready and robot is not None:
            pack = robot.forward_kinematics(q_rad, is_radians=True)
            pos = vector(pack.get("position"), 3, "SDK 正解位置")
            ori = pack.get("rotation")
            if ori is None:
                raise ValueError("SDK 正解缺少旋转矩阵")
            return pos, as_rotation(ori)
        pos, ori, _ = forward_pose(q_rad, model=self._model)
        return pos, ori

    def _cartesian_origin(self, robot, *, increment):
        # 连续跟随沿用指令，避免对滞后的实测值重复叠加同一增量。
        # 空闲后首次操作或停车姿态发生变化时，必须读取当前关节。
        if self._servoing:
            if increment and not self._parked and self._servo_intent and self._stream_q_rad is not None:
                return six(self._stream_q_rad, "跟随目标")
            if self._servo_cmd_is_current():
                return six(self._servo_cmd_rad, "已发关节")
        return self._read_joint_q_rad(robot)

    def _cartesian_planner(self, robot):
        solver = robot.inverse_kinematics if self._dyn_ready and not self._is_fake() else None
        return CartesianPlanner(self._binding, lambda q: self._fk_xyz_rot(q, robot), solver)

    @guarded_command
    def apply_cartesian(self, dxyz: list[float], drpy_deg: list[float]) -> str | None:
        blocked = self.refuse_motion()
        if blocked:
            return blocked
        if self._float_writer_active() or self._ctrl_mode in ("Gravity", "Gra+Fri"):
            return "重力/阻抗环运行中请先切回 Position 再用键盘"
        robot = self._robot
        if robot is None:
            return "机械臂未连接"
        blocked = self._authorize_motion()
        if blocked:
            return blocked
        if self._replay:
            return "请先停止回放"
        try:
            seed = self._cartesian_origin(robot, increment=True)
        except Exception as exc:
            return f"读关节失败 {exc}"
        q = self._cartesian_planner(robot).increment(seed, dxyz, drpy_deg)
        if q is None:
            self._hold_stream_pose()
            return "IK 无解（末端超出工作空间或靠近奇异位，可先把 J2/J3 抬离零位）"
        target = checked_degrees([math.degrees(x) for x in six(q, "逆解")], self.limits, "逆解限位")
        if not self._lerp_clears_table(list(map(math.degrees, seed)), target):
            return "笛卡尔增量工具端高度低于限制"
        with self._access.commit(robot):
            self._home_path = []
            self._joint_action.end("关节路径已由手动笛卡尔操作替代")
            self._hold_latched = self._freeze_needed = False
            self._stream_q_rad = list(q)
            self._servo_intent = True
            self._parked = False
            self._target_deg = target
            self._note_stream()
        return None

    @guarded_command
    def apply_cartesian_pose(
        self, xyz_m: list[float], rpy_deg: list[float], speed_deg_s: float
    ) -> str | None:
        blocked = self.refuse_motion()
        if blocked:
            return blocked
        if self._float_writer_active() or self._ctrl_mode in ("Gravity", "Gra+Fri"):
            return "重力/阻抗环运行中请先切回 Position 再发笛卡尔目标"
        robot = self._robot
        if robot is None:
            return "机械臂未连接"
        blocked = self._authorize_motion()
        if blocked:
            return blocked
        if self._replay:
            return "请先停止回放"
        speed_deg_s = number(speed_deg_s, "笛卡尔运动速度", lo=.01, hi=180)
        try:
            seed = self._cartesian_origin(robot, increment=False)
        except Exception as exc:
            return f"读关节失败 {exc}"
        path = self._cartesian_planner(robot).path(seed, xyz_m, rpy_deg)
        if not path:
            return "IK 无解（末端超出工作空间或靠近奇异位，可先把 J2/J3 抬离零位）"
        self._start_joint_path(path, speed_deg_s)
        return None

    @guarded_command
    def run_path(
        self,
        waypoints_deg: list[list[float]],
        speed_deg_s: float,
        durations_s: list[float] | None = None,
    ) -> str | None:
        blocked = self.refuse_motion()
        if blocked:
            return blocked
        if not waypoints_deg or len(waypoints_deg) > 500:
            return "需要 1–500 个路点"
        if self._float_writer_active() or self._ctrl_mode != "Position":
            return "请先切回 Position 再跑路点"
        if self._replay:
            return "请先停止回放"
        err = self._authorize_motion()
        if err:
            return err
        points = [checked_degrees(q, self.limits, "路点") for q in waypoints_deg]
        speed = number(speed_deg_s, "路点速度", lo=0.01, hi=180)
        if durations_s is not None:
            durations = vector(durations_s, len(points), "路点时长")
            if any(dt <= 0 for dt in durations):
                return "路点时长必须为正"
            if len(points) > 1:
                peak = max(self._max_abs_delta(a, b)/dt
                           for a, b, dt in zip(points, points[1:], durations[1:]))
                if peak:
                    speed = min(speed, number(peak, "路点换算速度", lo=0.01))
        prior = self._measured_deg()
        expanded = []
        for goal in points:
            for pose in self._shoulder_safe_waypoints(prior, goal):
                expanded.append(self._q_rad(pose))
                prior = pose
        # 仿真与实机使用同一时间轴和浮点倍率，禁止转换为整数百分比再发起原生路径。
        self._start_joint_path(expanded, speed)
        return None

    def emergency_stop(self, *, background=False) -> None:
        # 不等普通控制锁、文件 I/O、线程退出或模式回读。
        with self._brake_state_lock:
            if not self._brake_latched:
                self._mode_results = {}
            self._stop_serial += 1
            self._brake_latched = True
            self._brake_applied = False
            self._brake_error = "制动回读中"
            self._access.latch()
            self._cancel_intents()
            if background:
                if self._brake_th is None or not self._brake_th.is_alive():
                    self._brake_th = threading.Thread(target=self._brake_worker, name="fafu-brake", daemon=True)
                    self._brake_th.start()
                return
        self._apply_brake()

    def _brake_worker(self):
        while True:
            self._apply_brake()
            with self._brake_state_lock:
                if self._stop_serial == self._brake_serial_done or not self._brake_latched:
                    self._brake_th = None
                    return

    def resume_motion(self) -> str | None:
        with self._brake_state_lock:
            if not self._brake_latched:
                return None
            serial, epoch = self._stop_serial, self._access.epoch
            robot = self._robot
            if robot is not None and self.allow_motion and not self._brake_applied:
                return self._brake_error or "制动尚未确认"
        if not self._stop_gravity() or self._writer_busy:
            return "写线程尚未退出"
        try:
            with self._brake_lock:
                self._access.require_idle()
                if robot is not None and self.allow_motion:
                    rows = self._verify_brakes(robot, retry=False)
                    reason = mode_failure(rows)
                    if reason or set(rows) != set(self._mode_ids()):
                        with self._brake_state_lock:
                            self._mode_results = rows
                            self._brake_applied = False
                            self._brake_error = "制动复核失败 " + (reason or "缺轴")
                        return self._brake_error
                    samples = self._samples(robot)
                    for mid in self._mode_ids():
                        sample = samples[mid]
                        reason = sample.problem(control_now(), (BRAKE,))
                        if reason or abs(sample.deg_s) > STILL_DEG_S:
                            return f"M{mid} {reason or '未静止'}"
                    if native_feedback(robot):
                        robot.end_revoked_session(braked=True)
                with self._brake_state_lock:
                    if serial != self._stop_serial or robot is not self._robot:
                        return "制动或连接代次已变化"
                    self._access.resume(epoch)
                    self._cancel_intents()
                    self._brake_latched = self._brake_applied = False
                    self._writer_err = self._brake_error = ""
                    self._ctrl_mode = "Position"
                    self._connection_enable_pending = True
                    self._grip.reset()
                    self._interruption = {}
                    if robot is not None and self.allow_motion:
                        self._target_deg = [samples[i].degrees for i in range(1, 7)]
                        self._servo_cmd_rad = [math.radians(q) for q in self._target_deg]
                        self._stream_q_rad = list(self._servo_cmd_rad)
            return None
        except Exception as exc:
            return f"解除急停失败 {exc}"

    @guarded_command
    def set_powered(self, on: bool) -> str | None:
        boolean(on, "使能动作")
        blocked = self.refuse_motion(allow_disabled=True)
        if blocked:
            return blocked
        robot = self._robot
        if robot is None:
            return "机械臂未连接"
        if on:
            conflict = self._writer_conflict()
            if conflict:
                return conflict
            if self._interruption.get("status") in ("unknown", "stopping"):
                return "停止未确认，请核查设备状态"
            if self._power_off_requested:
                return "正在去使能，请等待设备状态确认"
            if self._user_enabled and not self._power_off_latched and not self._connection_enable_pending:
                return self._writer_err or self._axes_error(robot)
            if self._float_writer_active() or self._servoing or self._writer_busy:
                return "旧写者仍在运行，请先确认停止状态"
            was_off = self._power_off_latched
            err = self._request_enable()
            with self._access.commit(robot):
                if err:
                    self._power_off_latched = was_off
                    self._connection_enable_pending = not was_off
                    self._set_user_enabled(False)
                    return err
                self._power_off_latched = self._connection_enable_pending = False
                self._set_user_enabled(True)
                self._writer_err = self._torque.error = ""
                self._ctrl_mode = "Position"
                self._hold_latched = False
            if self._adopt_measured_cmd() is None:
                self._fail_writer("使能后无法核实关节姿态")
                return self._writer_err
            if not self._is_fake():
                self._hold_stream_pose()
            return None

        with self._access.commit(robot):
            self._connection_enable_pending = False
            self._power_off_latched = True
            self._power_off_requested = True
            self._torque.stop.set()
        self._joint_action.end("已请求去使能")
        self._writer_err = ""
        self._servo_intent = False
        # STOP 模式回读不能替代在途 M7 的取消确认，也不得留下旧的监测器。
        self._cancel_gripper()
        self._freeze_needed = False
        self._home_path = []
        self._abort_replay(hold=False)
        self._stop_recording()
        self._parked = True
        self._hold_latched = True
        return None

    def _finish_power_off(self) -> None:
        """Run on the servo writer: stop every producer, then issue MODE_STOP."""
        self._power_off_requested = False
        robot = self._robot
        try:
            if robot is None:
                raise RuntimeError("设备已断开")
            if not self._stop_gravity(join=True):
                raise RuntimeError("重力/阻抗环未退出")
            conflict = self._writer_conflict()
            if conflict:
                raise RuntimeError(conflict)
            if self._servoing and not self._end_servo():
                raise RuntimeError("伺服会话未结束")
            before = self._samples(robot)
            self._access.check(robot)
            if robot.disable() is False:
                raise RuntimeError("驱动拒绝 STOP")
            self._access.check(robot)
            if native_feedback(robot):
                rows = dict(robot.mode_results)
            else:
                rows = mode_rows(self._samples(robot), self._mode_ids(), STOP, now=control_now(),
                                 sent=True, previous=before)
            with self._access.commit(robot):
                self._mode_results = rows
            failures = mode_failure(rows)
            if failures or set(rows) != set(self._mode_ids()):
                raise RuntimeError("无法确认 STOP 模式 " + (failures or "缺轴"))
            self._set_user_enabled(False)
            self._ctrl_mode = "Position"
            self._servo_cmd_rad = None
            self._stream_q_rad = None
            self._writer_err = (self._interruption.get("reason", "")
                                if self._interruption.get("status") == "unknown" else "")
        except Exception as exc:
            if self._brake_latched:
                return
            if native_feedback(robot):
                self._mode_results = dict(robot.mode_results)
            self._writer_err = f"电机去使能未完成 {exc}"
            logger.error("%s", self._writer_err)

    def run_mapped_script(self, name: str) -> str | None:
        """普通脚本只映射到已有的受控入口，急停不等待普通操作。"""
        op = map_script(name)
        if op is None:
            return (
                f"不启动 {name}：站控已占用调试板串口（单写者）。"
                "请用本页关节、键盘或路点。"
            )
        if op == "home":
            return self.home(self.default_speed)
        if op == "grip_open":
            return self.set_gripper_open(True)
        if op == "estop":
            self.emergency_stop()
            return None
        return f"未实现脚本映射 {op}"

    def _samples(self, robot) -> dict[int, MotorSample]:
        return self._sample_batch(robot)[0]

    def _sample_batch(self, robot, *, link_up=True) -> tuple[dict[int, MotorSample], bool]:
        """保留原生同批次实测与 M7 撤权结果，避免混用两次缓存。"""
        ids = list(range(1, 7))
        if self.has_gripper:
            ids.append(self.gripper_id)
        native = native_feedback(robot)
        driver = robot is not None and getattr(robot, "_ht", None) is not None
        observed = control_now()
        states, authorized = {}, False
        if robot is not None and link_up:
            if native:
                states, authorized = robot.cached_control_feedback()
            else:
                states = (_cached_motor_map(robot, ids) if driver else
                          robot.get_motor_states(prefer_cache=True))
                authorized = self._user_enabled or self._is_fake()
        source = "driver" if native else ("simulation" if self.backend == "sim" else "adapter")
        # 原生年龄以冻结状态的 field_ages_ms 调用时刻为准，取数耗时已在其中。
        # 内存设备提供的是读取时的固定年龄，仍须加上读取期间的耗时。
        joint_limits = self.limits
        samples = {
            mid: motor_sample(states.get(mid), mid, f"{source}/{self._session_id}",
                              control_now() if native else observed,
                              limits=self.gripper_limits if mid == 7 else joint_limits[mid-1])
            for mid in ids
        }
        return samples, self.has_gripper and authorized is True

    def _motor_rows(self, samples: dict[int, MotorSample]) -> list[dict]:
        rows = []
        for mid, state in samples.items():
            fault, mode = state.fault, state.mode
            fault_text = "未知" if fault is None else motor_fault_text(fault) if fault else "正常"
            rows.append({
                "id": mid, "name": "夹爪" if mid == self.gripper_id else f"J{mid}",
                "online": not state.reason, "ok": not state.reason and not state.limit_error and fault == 0,
                "fault": fault, "fault_text": fault_text,
                "mode": _motor_mode_name(mode) if mode is not None else "unknown",
                **state.wire(),
            })
        return rows

    def _detached_view(self):
        view = self._offline_snapshot()
        view.link_err = self._link_error or self._closing_error or "USB/总线已断开"
        view.writer_error = self._closing_error or self._writer_err
        view.control_epoch = self._access.epoch
        return view

    def poll(self) -> ArmSnap:
        # 只在进入/退出时登记读者。慢读取期间可撤销控制权，关闭要等旧读者交还引用。
        with self._readers_idle:
            robot, session = self._robot, self._session_id
            if robot is None or self._access.closing:
                return self._detached_view()
            self._readers += 1
        try:
            return self._poll_snapshot(robot, session)
        finally:
            with self._readers_idle:
                self._readers -= 1
                if not self._readers:
                    self._readers_idle.notify_all()

    def _poll_snapshot(self, robot, session):
        link = bool(self._is_fake() or _hardware_link_up(robot))
        error = "" if link else (self._link_error or "USB/总线已断开")
        try:
            samples, grip_authorized = self._sample_batch(robot, link_up=link)
        except Exception as exc:
            samples, grip_authorized = self._sample_batch(None, link_up=False)
            error = f"读取电机反馈失败 {exc}"
        if self._access.closing or session != self._session_id or robot is not self._robot:
            return self._detached_view()
        rows = self._motor_rows(samples)
        ok = [row["ok"] for row in rows[:6]]
        axes = [samples[mid] for mid in range(1, 7)]
        self._offline_ids = [m for m, sample in samples.items() if sample.reason]
        floating = self._float_writer_active()
        float_reason = self._float_modes_reason(samples)
        modes = self._active_modes(robot)
        now = control_now()
        enabled = link and all(not x.problem(now, modes) for x in axes)
        if native_feedback(robot) and (self._ctrl_mode in FLOAT_MODES or floating):
            enabled = bool(enabled and self._torque.ready and self._ctrl_mode in FLOAT_MODES)
        # q_deg 可保留上一帧作显示。feedback_deg 只承载一次快照的完整独立实测。
        q = [axis.degrees if axis.degrees is not None else self._last.q_deg[i]
             for i, axis in enumerate(axes)]
        feedback = list(q) if all(x.degrees is not None for x in axes) else None
        moving = (any(x.deg_s is not None and abs(x.deg_s) > STILL_DEG_S for x in axes)
                  or bool(self._home_path or self._replay))
        grip = samples.get(self.gripper_id) if self.has_gripper else None
        measured = grip.degrees if grip is not None else None
        grip_action = self._grip.snapshot()
        target = grip_action.get("target_deg") if self.has_gripper else None
        opened = grip_endpoint(measured, self.gripper_limits, grip.deg_s if grip else None)
        with self._lock:
            binding, ready = self._binding, self._dyn_ready
        ee_m, ee_rpy, ik_err = None, None, ""
        if feedback is not None:
            try:
                q_rad = [math.radians(x) for x in feedback]
                ee_m, ori = self._fk_xyz_rot(q_rad, robot)
                if binding is not self._binding or self._access.updating_model:
                    # 后端可能刚刚提交。沿用本帧已冻结的关节链，避免工具和姿态跨版本。
                    if binding.model is None:
                        raise ValueError(binding.error or "尚未加载模型")
                    ee_m, ori, _ = forward_pose(q_rad, model=binding.model)
                ee_rpy = [math.degrees(x) for x in matrix_to_rpy(ori)]
            except Exception as exc:
                ik_err = f"正解失败 {exc}"
        snap = ArmSnap(
            online=link, backend=self.backend, enabled=enabled, n=6, q_deg=q, sdk=self._sdk_info,
            feedback_deg=feedback, target_deg=list(self._target_deg) if self.allow_motion else list(q),
            ok=ok, has_gripper=self.has_gripper, gripper_deg=measured,
            gripper_open=opened, gripper_target_deg=target,
            gripper_authorized=bool(link and grip_authorized
                                    and grip and not grip.problem(control_now())),
            gripper_target_open=grip_endpoint(target, self.gripper_limits),
            gripper_moving=(abs(grip.deg_s) > STILL_DEG_S if grip and grip.deg_s is not None else None),
            gripper_tau_raw=grip.torque if grip else None, gripper_action=grip_action,
            grip_confirmed=getattr(robot, "grip_confirmed", None) if self._is_fake() else None,
            moving=moving, ee_m=ee_m, ee_rpy_deg=ee_rpy, ik_err=ik_err,
            ctrl_mode=self._ctrl_mode, tau_raw=[x.torque for x in axes], samples=samples,
            motors=rows, gripper_limits=list(self.gripper_limits),
            dyn_ready=ready, grav_active=floating, float_ok=not float_reason,
            float_reason=float_reason, gripper_effort=int(self._gripper_effort),
            gripper_effort_limit=self._gripper_effort_limit,
            gripper_nm_per_raw=gripper_torque_scale(robot, self.gripper_id),
            serial_port=str(getattr(robot, "port", "") or "") if self.backend == "fafu" else "",
            link_err=error, writer_error=self._brake_error or self._writer_err or self._writer_conflict() or "",
            control_epoch=self._access.epoch,
            command_enabled=bool(enabled and not self._access.updating_model and binding is self._binding
                                 and not self.refuse_motion() and
                                 (self._user_enabled or self._is_fake())),
            mode_results=dict(self._mode_results or getattr(robot, "mode_results", {}) or {}),
            brake_confirmed=self._brake_applied if self._brake_latched else None,
            interruption=dict(self._interruption),
            joint_serial=self._joint_serial, joint_sent_at=self._joint_sent_at,
            joint_path_active=bool(self._home_path), path_seconds=self._path_seconds,
            joint_action=dict(self._joint_action.event), motion_target=self.has_motion_target(),
            replay_result=dict(self._replay_result), **self._traj_snap(), **binding.snapshot(),
        )
        with self._lock:
            if self._access.closing or session != self._session_id or robot is not self._robot:
                return self._detached_view()
            self._last = snap
        if not link:
            self._drop_lost_live_link(robot, session)
        return snap


def probe_link(
    *,
    sdk: str = "",
    cfg_path: str = "",
    port: str = "",
    has_gripper: bool = True,
    gripper_id: int = 7,
    sim: bool = False,
) -> int:
    """Connect, print joints, disconnect. Never enable or command motion."""
    arm = FafuArm(
        has_gripper=has_gripper,
        sdk=sdk,
        cfg_path=cfg_path,
        port=port,
        allow_motion=False,
        gripper_id=gripper_id,
        required=True,
    )
    if sim:
        from robot_station.adapters.fafu_sim import FakeFafuController

        arm._controller_cls = FakeFafuController
        print("模拟调试板：不开 USB 串口、不使能、不下发运动")
    else:
        print("SDK:", resolve_sdk_root(sdk))
        pm, _cls = import_fafu_sdk(resolve_sdk_root(sdk))
        print("fafu_motor:", getattr(pm, "__file__", "?"))
        print("fafu_motor: 已导入，auto_enable 将为 False")
        try:
            boards = list(pm.find_likely_debug_boards())
        except Exception as exc:
            boards = [f"<enum failed: {exc}>"]
        print("debug_boards:", boards)
    try:
        try:
            arm.start()
        except RuntimeError as exc:
            print("连接失败（未使能、未下发运动）:", exc)
            return 1
        snap = arm.poll()
        print("online:", snap.online)
        print("enabled:", snap.enabled, "(应为 False)")
        print("q_deg:", [round(x, 2) for x in snap.q_deg])
        print("ok:", snap.ok)
        print("moving:", snap.moving)
        print("limits:", snap.limits)
        if snap.enabled:
            print("警告: 电机已处于位置模式，本次探测没有调用 enable()。", file=sys.stderr)
            return 2
        return 0 if snap.online else 1
    finally:
        arm.stop()


if __name__ == "__main__":
    port = ""
    argv = [a for a in sys.argv[1:] if a != "--sim"]
    if "--port" in argv:
        i = argv.index("--port")
        if i + 1 < len(argv):
            port = argv[i + 1]
    raise SystemExit(probe_link(sim="--sim" in sys.argv, port=port))
