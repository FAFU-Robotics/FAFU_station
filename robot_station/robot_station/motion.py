"""Motion process: 100 Hz tick, arm adapter."""

from __future__ import annotations

from robot_station.control_clock import now as control_now

import functools
import logging
import os
import secrets
import threading
import time
from typing import Any

from robot_station.adapters.arm import ArmAdapter, DisconnectedArm, build_arm
from robot_station.adapters.fafu_arm import FafuArm
from robot_station.adapters.camera import CameraBank
from robot_station.config import StationConfig
from robot_station.connection import (
    connection_kind, emergency_message, needs_session, rejected, serial_endpoint, target_backend,
    workbench_control,
)
from robot_station.control_data import boolean as _boolean, gripper_effort, number as finite, six, vector
from robot_station.control_trace import ControlTrace
from robot_station.feedback import device_problem
from robot_station.program_session import (
    DeviceBinding, EndpointHold, ProgramRequest, ProgramSession, RequestHistory, dispatch_node,
)
from robot_station.action_evidence import at_pose, interruption_problem
from robot_station import serial_guard
from robot_station.safety import SafetyGate
from robot_station.runtime import freeze_boot_code_rev
from robot_station.motion_transport import motion_socket, serve_motion
from robot_station.world import ArmSnap, World
from robot_station.programs import (
    WorkbenchStore, content_hash, format_script, import_points, number, parse_script, validate_tree,
)

logger = logging.getLogger("station.motion")

# Written to cmd_err when one 100 Hz tick raises. Kept as a constant so the
# recovery path can recognise and clear exactly this message.
TICK_ERR_TEXT = "运动拍异常，请核对控制与设备状态"
TICK_ERR_LOG_EVERY_S = 5.0
ENDPOINT_HOLD_TIMEOUT_S = 0.35


OWNER_TIMEOUT_S = 2.0


_WINMM = None
_WINMM_REFS = 0
_WINMM_LOCK = threading.Lock()


def _win_timer_begin() -> bool:
    """Ask Windows for 1 ms sleep resolution so a 100 Hz tick is actually 100 Hz."""
    global _WINMM, _WINMM_REFS
    if os.name != "nt":
        return False
    try:
        import ctypes

        with _WINMM_LOCK:
            if _WINMM is None:
                _WINMM = ctypes.windll.winmm
            if _WINMM_REFS == 0:
                _WINMM.timeBeginPeriod(1)
            _WINMM_REFS += 1
        return True
    except Exception:
        return False


def _win_timer_end() -> None:
    global _WINMM_REFS
    with _WINMM_LOCK:
        if _WINMM is None or _WINMM_REFS <= 0:
            return
        _WINMM_REFS -= 1
        if _WINMM_REFS == 0:
            try:
                _WINMM.timeEndPeriod(1)
            except Exception:
                pass


def _linux_rt_begin() -> bool:
    """Best-effort SCHED_FIFO for the 100 Hz tick. AppImage cannot reliably setcap."""
    if os.name == "nt":
        return False
    try:
        policy = int(getattr(os, "SCHED_FIFO"))
        param = os.sched_param(10)
        os.sched_setscheduler(0, policy, param)
        logger.info("Linux SCHED_FIFO 已启用（prio=10）")
        return True
    except (AttributeError, PermissionError, OSError) as exc:
        logger.info("Linux SCHED_FIFO 不可用，沿用普通调度: %s", exc)
        return False


def _linux_rt_end() -> None:
    if os.name == "nt":
        return
    try:
        other = int(getattr(os, "SCHED_OTHER"))
        os.sched_setscheduler(0, other, os.sched_param(0))
    except (AttributeError, PermissionError, OSError):
        return


def _sleep_until(deadline: float) -> None:
    """Sleep until perf_counter deadline. Last ~0.3 ms spins so 100 Hz does not slip."""
    while True:
        remaining = deadline - time.perf_counter()
        if remaining <= 0:
            return
        if remaining > 0.001:
            time.sleep(remaining - 0.0007)
        elif remaining > 0.0003:
            time.sleep(0)
        else:
            while time.perf_counter() < deadline:
                pass
            return


def manual_control(fn=None, *, outside_tick=False, clear=False, allow_disconnected=False):
    """手动操作共用的准入。耗时入口显式指定在控制拍之外执行。"""
    if fn is None:
        return functools.partial(manual_control, outside_tick=outside_tick, clear=clear,
                                 allow_disconnected=allow_disconnected)

    @functools.wraps(fn)
    def guarded(self, cid, *args, **kwargs):
        busy = self._acquire_command()
        if busy:
            return busy
        epoch = self.gate.epoch
        acquired = accepted = False
        try:
            with self._arm_lock:
                if self._retiring:
                    return "站控正在退出"
                if self._arm_switching:
                    return "连接操作正在进行，请等待完成"
                if self._link_disconnected and not (clear or allow_disconnected):
                    return "设备未连接，请先连接目标设备"
                if self.program.active and not (clear and not self.gate.motion_allowed()):
                    return "程序占用机械臂，请先停止程序再进行手动操作"
                if not self.gate.motion_allowed() and not clear:
                    return "急停锁存中"
                if self.gate.owner and self.gate.owner != cid:
                    return "其他窗口持有控制权"
                if self._endpoint_hold and not clear:
                    return "请先松开末点移动按钮"
                if self.arm.activity.stopping and not clear:
                    return "停止确认中"
                if clear and self.gate.motion_allowed():
                    return None
                unowned = not self.gate.owner
                if not self._claim(cid, expected=epoch, allow_latched=clear):
                    return "其他窗口持有控制权或操作已撤销"
                acquired = unowned
                if not outside_tick:
                    result = fn(self, cid, *args, **kwargs)
            if outside_tick:
                result = fn(self, cid, *args, **kwargs)
            if not clear and epoch != self.gate.epoch:
                return "急停或控制权已变化，操作已撤销"
            accepted = result is None
            return result
        except (TypeError, ValueError, RuntimeError, OSError) as exc:
            return str(exc) or type(exc).__name__
        finally:
            # _commands 排斥其他普通请求。不能让参数错误或未使能的拒绝占住控制权，
            # 也不能因为操作者的一次错误撤销其原有租约。
            if acquired and not accepted and not self.program.active and not self._endpoint_hold:
                self.gate.discard_claim(cid, epoch)
            self._commands.release()
    return guarded


class MotionCore:
    def __init__(self, cfg: StationConfig, camera: CameraBank | None = None) -> None:
        self.cfg = cfg = cfg.checked_copy()
        self.world = World()
        self._boot_config_rev = cfg.motion_hash()
        self.world.code_rev = freeze_boot_code_rev(sdk_root=cfg.arm_sdk, cfg_path=cfg.arm_cfg)
        self.gate = SafetyGate(cfg.watchdog_s)
        self.arm: ArmAdapter = build_arm(
            cfg.arm,
            cfg.arm_joints,
            cfg.arm_speed_deg_s,
            cfg.arm_has_gripper,
            sdk=cfg.arm_sdk,
            cfg_path=cfg.arm_cfg,
            port=cfg.arm_port,
            allow_motion=cfg.arm_allow_motion,
            gripper_id=cfg.arm_gripper_id,
        )
        # 第一次轮询前就可能发送 seq=0，不能先发布已连接、已使能或夹爪打开。
        n = int(cfg.arm_joints)
        self.world.arm = ArmSnap(
            online=False,
            enabled=False,
            backend=str(getattr(self.arm, "backend", "") or cfg.arm or "offline"),
            n=n,
            q_deg=[0.0] * n,
            target_deg=[0.0] * n,
            ok=[False] * n,
        )
        self.camera = camera
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._tick_th: threading.Thread | None = None
        self._cmd_hits = 0
        self._cmd_t = control_now()
        self.clients: dict[str, object] = {}
        self._had_clients = False
        self._cart_dxyz = [0.0, 0.0, 0.0]
        self._cart_drpy = [0.0, 0.0, 0.0]
        self._cart_pending = False
        self._cart_follow_owner: str | None = None
        self._ik_err = ""
        self._cmd_err = ""
        self._tick_err_count = 0
        self._tick_err_last_log = -1e9
        self._pub = threading.Condition()
        self._timer_armed = False
        self._rt_armed = False
        self._arm_lock = threading.RLock()
        self._commands = threading.RLock()
        self._request = threading.local()
        self._last_executed_at = None
        self._program_session = ProgramSession()
        self._trace = ControlTrace()
        self._requests = RequestHistory()
        self._arm_switching = False
        self._record_start = threading.Lock()
        self._connection_session = secrets.token_hex(12)
        self._session_required = False
        self._retiring = False
        self._link_disconnected = False
        self._enable_required = False
        self._publish_connection("disconnected")
        self._watch: Any = None
        self._endpoint_hold: EndpointHold | None = None

    @property
    def program(self):
        return self._program_session.runner

    @property
    def _prepare_th(self):
        return self._program_session.worker

    def _note_echo(self, t0: object) -> None:
        if t0 is None or t0 == "":
            return
        try:
            self.world.echo_t0 = finite(t0, "回显时间")
        except (TypeError, ValueError):
            return

    def start(self) -> None:
        if not self._commands.acquire(blocking=False):
            raise RuntimeError("启动或其他操作正在进行")
        try:
            if self._stop.is_set() or self._retiring or self._tick_th is not None:
                raise RuntimeError("运动服务已启动或已退出")
            self.cfg.validate()
            self._session_required = self._arm_switching = True
            self._start_devices()
        finally:
            self._arm_switching = False
            self._commands.release()

    def _start_devices(self):
        serial = self.arm_kind() == "fafu"
        if not serial or self.cfg.arm_connect_on_start:
            try:
                self._publish_connection("connecting")
                self.arm.start()
                if self._stop.is_set():
                    return
                if not self.gate.motion_allowed():
                    # 急停可能早于设备挂接。此时旧急停尚无设备可核验，附着后再请求一次。
                    self.arm.emergency_stop(background=True)
                snap = self.arm.poll()
                if snap.online:
                    self._prepare_connection()
                    if serial and snap.serial_port:
                        self.cfg.arm_port = snap.serial_port
                    self._link_disconnected = False
                    with self._lock:
                        self.world.arm = snap
                    self._publish_connection("connected")
                else:
                    self._link_disconnected = True
                    self._publish_connection("error", snap.link_err or "设备未连接")
            except Exception as exc:
                self._link_disconnected = True
                self._publish_connection("error", str(exc))
                logger.error("连接失败，保留当前目标（不切换仿真）: %s", exc)
        else:
            self._link_disconnected = True
            self._publish_connection("disconnected")
        try:
            if self.camera is not None:
                self.camera.start()
        except Exception:
            self.arm.stop()
            raise
        if self._stop.is_set():
            return
        self._trace.start()
        self._timer_armed = _win_timer_begin()
        self._tick_th = threading.Thread(target=self._tick_loop, name="station-tick", daemon=True)
        self._tick_th.start()
        self._start_watch()
        logger.info("tick %s Hz 臂=%s（连接与使能独立）", self.cfg.control_hz, self.arm_kind())



    # ---- USB 热插拔监视（默认关闭；cfg.arm_watch / camera_watch 打开） ----
    #
    # 只在设备签名变化时才去认硬件，见 robot_station/usb_watch.py。默认关闭
    # 意味着 MotionCore 的行为与从前完全一致（单测、arm: mock 开发机不受影响）。

    def _start_watch(self) -> None:
        try:
            from robot_station.usb_watch import UsbWatcher, watch_enabled

            arm_watch, camera_watch = watch_enabled(self.cfg)
            local_camera = bool(camera_watch) and self.camera is not None
            if not (arm_watch or local_camera):
                return
            from robot_station.usb_watch import camera_signature, serial_signature

            self._watch = UsbWatcher(
                serial_fn=lambda: serial_signature(self.cfg.arm_sdk),
                on_arm=self._watch_arm if arm_watch else None,
                on_camera=self._watch_camera if local_camera else None,
                camera_fn=camera_signature if local_camera else None,
            )
            self._watch.start()
            logger.info(
                "USB 监视已开启（臂=%s 相机=%s）：仅在设备变化时探测",
                arm_watch,
                camera_watch,
            )
        except Exception:
            logger.warning("USB 监视启动失败，站控照常运行", exc_info=True)
            self._watch = None

    def _stop_watch(self) -> None:
        watch = self._watch
        if watch is not None:
            watch.stop(timeout=4.0)
            self._watch = None

    def note_device_change(self) -> None:
        """Tell the watcher to re-read now, without waiting for its interval.

        Discovery only records changes; it cannot replace a connection target.
        """
        watch = self._watch
        if watch is None:
            return
        try:
            watch.rescan()
        except Exception:
            logger.debug("USB 监视重读失败", exc_info=True)

    def _watch_arm(self, attached: bool) -> None:
        """Discovery is informational; it never changes the active endpoint."""
        logger.info("USB 设备已%s；保留当前连接目标，等待用户选择串口并连接", "插入" if attached else "拔出")

    def _watch_camera(self, attached: bool) -> None:
        """USB camera set changed: re-run the work-camera pick and swap backend."""
        if self._stop.is_set():
            return
        camera = self.camera
        rescan = getattr(camera, "rescan", None)
        if not callable(rescan):
            return
        try:
            before = getattr(getattr(camera, "_inner", None), "device", None)
            bank = rescan()
            after = getattr(bank, "device", None)
        except Exception:
            logger.warning("相机重新识别失败", exc_info=True)
            return
        if before != after:
            logger.info("作业相机已更新：%s → %s", before or "假画面", after or "假画面")
        elif attached:
            logger.debug("相机变化未产生新后端，沿用 %s", after or "假画面")

    def request_shutdown(self):
        """先关准入并撤销旧写者，再等设备启动、模式切换和线程退出。"""
        with self._lock:
            self._retiring = True
            self._stop.set()
            self._program_session.cancel.set()
            self._enable_required = True
        if isinstance(self.arm, FafuArm):
            self.arm.retire_writes()

    def stop(self) -> None:
        self.request_shutdown()
        if not self._commands.acquire(timeout=2.0):
            raise RuntimeError("启动或普通操作尚未退出，设备引用仍保留")
        try:
            self._shutdown()
        finally:
            self._commands.release()

    def _shutdown(self):
        if self.program.active:
            self.program.stop("控制进程正在退出")
        if self._prepare_th is not None:
            self._prepare_th.join(timeout=1.0)
            if self._prepare_th.is_alive():
                self.on_estop("轨迹准备线程未退出")
                raise RuntimeError("轨迹准备线程仍在使用资源，保留连接")
        if self.camera is not None and hasattr(self.camera, "request_stop"):
            self.camera.request_stop()
        if self._watch is not None:
            self._watch.request_stop()
        with self._pub:
            self._pub.notify_all()
        if self._tick_th is not None:
            self._tick_th.join(timeout=1.0)
            if self._tick_th.is_alive():
                self.on_estop("控制线程未退出")
                raise RuntimeError("控制线程仍在使用设备，保留连接")
            self._tick_th = None
        if self._timer_armed:
            _win_timer_end()
            self._timer_armed = False
        try:
            self.arm.stop()
            self._link_disconnected = True
            self._rotate_session()
            self._publish_connection("disconnected")
        finally:
            self._trace.close()
            # 串口释放不等待相机枚举。Windows PnP 查询本身允许占用 3 秒。
            try:
                self._stop_watch()
            finally:
                if self.camera is not None:
                    self.camera.stop()

    def boot_identity(self) -> dict[str, str]:
        """只读启动信息，握手不等待控制锁或设备轮询。"""
        return {"boot_rev": self.world.code_rev, "motion_config_rev": self._boot_config_rev}

    def arm_kind(self) -> str:
        return str(getattr(self.arm, "backend", "") or self.cfg.arm or "mock")

    def on_arm_src(self, cid: str, kind: str) -> str | None:
        """Legacy entry point; the same disconnect-before-connect rule applies."""
        return self.on_link(cid, "connect", kind, self.cfg.arm_port or None)

    def _seed_sim_pose(self, q_deg: list[float]) -> None:
        if not q_deg:
            return
        teach = getattr(self.arm, "teach_pose", None)
        if callable(teach):
            try:
                teach(q_deg)
            except Exception:
                logger.exception("仿真臂同步姿态失败")

    def begin_retirement(self) -> bool:
        """拒绝在有操作者、后台动作或未释放真机时交出进程。与准入互斥。"""
        if not self._commands.acquire(blocking=False):
            return False
        try:
            if not self._arm_lock.acquire(blocking=False):
                return False
            try:
                with self._lock:
                    if (self.clients or self.gate.owner or self._arm_switching or self._record_start.locked()
                            or self._endpoint_hold or self.program.active or self.world.arm.recording
                            or self.world.arm.rec_closing or self.world.arm.moving
                            or self._program_session.preparing
                            or self.world.arm.interruption.get("status") in ("stopping", "unknown")):
                        return False
                    if self.arm_kind() == "fafu" and (not self._link_disconnected
                            or self.arm.activity.attached):
                        return False
                    self._retiring = True
                    return True
            finally:
                self._arm_lock.release()
        finally:
            self._commands.release()

    def add_client(self, cid: str) -> object | None:
        with self._lock:
            if self._retiring:
                return None
            return self.clients.setdefault(cid, object())

    def _acquire_command(self):
        """网络、工作台和本地手动调用共用。录制启动回调不能借可重入锁插入第二个操作。"""
        if self._record_start.locked():
            return "录制正在启动，请稍候"
        if not self._commands.acquire(blocking=False):
            return "普通操作进行中，请等待完成"
        return None

    def _claim(self, cid, *, expected=None, allow_latched=False):
        # 锁内同时核对设备会话和本次窗口登记。期间即使还有旁观者保持会话，
        # 同名窗口重新登记也不能使已解码的旧操作获得控制权。
        session = getattr(self._request, "session", None)
        registration = getattr(self._request, "registration", None)
        with self._lock:
            if session is not None and (session != self._connection_session or cid not in self.clients):
                return False
            if registration is not None and registration is not self.clients.get(cid):
                return False
            return self.gate.claim(cid, expected=expected, allow_latched=allow_latched)

    def _rotate_session(self):
        with self._lock:
            self._connection_session = secrets.token_hex(12)
            self.world.connection["session"] = self._connection_session

    def _release_owner(self, cid, reason, *, timeout_at=None):
        if not self.gate.release(cid, timeout_at=timeout_at, reserve=True):
            return False
        try:
            self._rotate_session()
            self._program_session.cancel.set()
            if not self._commands.acquire(blocking=False):
                # 已进入驱动的操作必须及时撤销，不等待慢操作返回。
                self.on_estop(reason)
                return True
            try:
                with self._arm_lock:
                    endpoint, self._endpoint_hold = self._endpoint_hold, None
                    self._drop_cart()
                    self._program_session.owner = ""
                    if self.program.active:
                        self._fault_program(reason, self.arm.poll())
                    elif self.gate.motion_allowed() and not self._link_disconnected:
                        if self.arm.float_writer_active() or self.arm.activity.recording:
                            self.on_estop(reason)
                        elif isinstance(self.arm, FafuArm) and self.arm.has_motion_target():
                            _, error = self._interrupt_target(self.arm.poll(), endpoint.binding if endpoint else None)
                            if error:
                                self._set_cmd_err(error)
                return True
            except Exception:
                self.on_estop("释放控制权时停止失败")
                raise
            finally:
                self._commands.release()
        finally:
            self.gate.finish_release()

    def drop_client(self, cid: str) -> None:
        with self._lock:
            was_registered = cid in self.clients
            self.clients.pop(cid, None)
            empty = not self.clients
        released = self._release_owner(cid, "程序控制窗口已断开")
        if was_registered and empty and not released:
            self._rotate_session()

    def _note(self) -> None:
        with self._lock:
            self._cmd_hits += 1
        self.gate.note_command()

    def on_touch(self, cid: str) -> None:
        if self.gate.touch(cid) and cid == self._program_session.owner:
            self._program_session.touched_at = self.gate.last_touch

    def on_park(self, cid: str) -> None:
        with self._arm_lock:
            if cid != self.gate.owner or self.program.active or self._endpoint_hold:
                return
            self._drop_cart_motion(cid)

    def _drop_cart_motion(self, cid):
        follow = self._cart_follow_owner == cid
        self._drop_cart()
        if follow:
            self.arm.hold(abort_path=True)
        else:
            park = getattr(self.arm, "park_stream", None)
            if callable(park):
                park()

    def on_estop(self, reason: str = "operator") -> None:
        self.gate.estop(reason)
        self._program_session.cancel.set()
        arm = self.arm
        # 此路径不获取普通操作锁和控制拍的锁。
        try:
            if isinstance(arm, FafuArm):
                arm.emergency_stop(background=True)
            else:
                arm.emergency_stop()
        except Exception as exc:
            self._set_cmd_err(f"软件急停已锁存，设备制动未确认 {exc}")
            logger.exception("制动提交失败")
        self._enable_required = True
        self._endpoint_hold = None
        self._rotate_session()
        self._drop_cart()
        if self.program.active:
            self.program.stop("急停已触发，程序停止")
        self._program_session.owner = ""
        with self._lock:
            self.world.safety = self.gate.state.name
            self.world.safety_reason = self.gate.reason
            self.world.connection["enable_required"] = True
            self.world.arm.command_enabled = False
            self.world.arm.brake_confirmed = False

    @manual_control(outside_tick=True, clear=True)
    def on_clear_estop(self, cid: str) -> str | None:
        epoch = self.gate.epoch
        if self.gate.motion_allowed():
            return None
        err = self.arm.resume_motion()
        if err:
            return err
        if not self.gate.clear(epoch):
            return "急停代次已变化，未解除"
        self._rotate_session()
        self._enable_required = True
        with self._lock:
            self.world.safety = self.gate.state.name
            self.world.safety_reason = self.gate.reason
            self.world.connection["enable_required"] = True
            self._cmd_err = ""
        return None

    @manual_control
    def on_arm_targets(
        self, cid: str, q_deg: list[float], speed: float, stream: bool = False, t0: float | None = None
    ) -> str | None:
        self._note_echo(t0)
        if not self.gate.motion_allowed():
            return "急停锁存中"
        blocked = self.arm.refuse_motion()
        if blocked:
            return blocked
        if self.arm_mode() in ("Gravity", "Gra+Fri"):
            return "请先切回 Position 再发送位置"
        if self.arm_mode() == "Impedance" and self.arm.float_writer_active():
            return "阻抗环运行中请先切回 Position"
        _boolean(stream, "跟随")
        self._drop_cart()
        err = self.arm.apply_targets(q_deg, speed, stream=stream)
        if err:
            return err
        self._note()
        return None

    def arm_mode(self) -> str:
        return self.arm.activity.mode

    @manual_control(outside_tick=True)
    def on_mode(self, cid: str, mode: str) -> str | None:
        if not self.gate.motion_allowed():
            return "急停锁存中"
        blocked = self.arm.refuse_motion()
        if blocked:
            return blocked
        err = self.arm.set_ctrl_mode(mode)
        if err:
            return err
        self._drop_cart()
        self._note()
        return None

    @manual_control(outside_tick=True, allow_disconnected=True)
    def on_grav_urdf(self, cid: str, name: str, *, expected_sha256=None) -> str | None:
        if self._link_disconnected:
            if self.arm.activity.attached:
                return "原设备尚未释放，请先完成断开"
            from robot_station.grav_urdf import persist_selected_urdf

            # 只保存下一次连接使用的模型，不创建控制器，也不改变当前设备授权。
            persist_selected_urdf(name, expected_sha256=expected_sha256)
            return None
        if self.arm.poll().recording:
            return "录制期间不能切换重力模型，请先停止录制"
        fn = getattr(self.arm, "set_grav_urdf", None)
        if not callable(fn):
            return "此后端不支持选择 URDF"
        err = fn(name, expected_sha256=expected_sha256)
        if err:
            return err
        self._note()
        return None

    @manual_control
    def on_teach(self, cid: str, q_deg: list[float], t0: float | None = None) -> str | None:
        self._note_echo(t0)
        if not self.gate.motion_allowed():
            return "急停锁存中"
        blocked = self.arm.refuse_motion()
        if blocked:
            return blocked
        if self.arm_mode() not in ("Gravity", "Gra+Fri"):
            return "示教仅在 Gravity / Gra+Fri 下可用"
        err = self.arm.teach_pose(q_deg)
        if err:
            return err
        self._note()
        return None

    @manual_control
    def on_cartesian(
        self, cid: str, dxyz: list[float], drpy_deg: list[float], t0: float | None = None, *, speed=None
    ) -> str | None:
        self._note_echo(t0)
        if not self.gate.motion_allowed():
            return "急停锁存中"
        blocked = self.arm.refuse_motion()
        if blocked:
            return blocked
        if self.arm_mode() not in ("Position", "Impedance"):
            return "请先切回 Position 再用键盘"
        if self.arm_mode() == "Impedance" and self.arm.float_writer_active():
            return "阻抗环运行中请先切回 Position"
        dxyz = vector(dxyz, 3, "笛卡尔增量")
        drpy_deg = vector(drpy_deg, 3, "姿态增量")
        if speed is not None:
            setter = getattr(self.arm, "set_teleop_speed", None)
            if callable(setter):
                setter(finite(speed, "手动速度", lo=.01, hi=180))
        with self._lock:
            self._cart_follow_owner = None
            xyz = vector([a+b for a,b in zip(self._cart_dxyz, dxyz)], 3, "位置增量")
            rpy = vector([a+b for a,b in zip(self._cart_drpy, drpy_deg)], 3, "姿态增量")
            self._cart_dxyz = xyz
            self._cart_drpy = rpy
            self._cart_pending = True
        self._note()
        return None

    @manual_control
    def on_cartesian_pose(
        self,
        cid: str,
        xyz_m: list[float],
        rpy_deg: list[float],
        speed: float,
        t0: float | None = None,
        *, stream: bool = False,
    ) -> str | None:
        self._note_echo(t0)
        if not self.gate.motion_allowed():
            return "急停锁存中"
        blocked = self.arm.refuse_motion()
        if blocked:
            return blocked
        if self.arm_mode() not in ("Position", "Impedance"):
            return "请先切回 Position 再发送笛卡尔目标"
        if self.arm_mode() == "Impedance" and self.arm.float_writer_active():
            return "阻抗环运行中请先切回 Position"
        _boolean(stream, "跟随")
        self._drop_cart()
        err = self.arm.apply_cartesian_pose(xyz_m, rpy_deg, speed)
        if err:
            self._ik_err = err
            return err
        self._ik_err = ""
        self._cart_follow_owner = cid if stream else None
        self._note()
        return None

    def _drop_cart(self) -> None:
        with self._lock:
            self._cart_follow_owner = None
            self._cart_pending = False
            self._cart_dxyz = [0.0, 0.0, 0.0]
            self._cart_drpy = [0.0, 0.0, 0.0]

    def _flush_cart(self) -> None:
        with self._lock:
            if not self._cart_pending:
                return
            dxyz = self._cart_dxyz[:]
            drpy = self._cart_drpy[:]
            self._cart_dxyz = [0.0, 0.0, 0.0]
            self._cart_drpy = [0.0, 0.0, 0.0]
            self._cart_pending = False
        if all(abs(v) < 1e-12 for v in dxyz + drpy):
            return
        err = self.arm.apply_cartesian(dxyz, drpy)
        self._ik_err = err or ""

    @manual_control
    def on_path(
        self,
        cid: str,
        waypoints: list[list[float]],
        speed: float,
        durations: list[float] | None = None,
    ) -> str | None:
        if not self.gate.motion_allowed():
            return "急停锁存中"
        blocked = self.arm.refuse_motion()
        if blocked:
            return blocked
        if self.arm_mode() != "Position":
            return "请先切回 Position 再跑路点"
        self._drop_cart()
        err = self.arm.run_path(waypoints, speed, durations_s=durations)
        if err:
            return err
        self._note()
        return None

    @manual_control(outside_tick=True)
    def on_rec_start(self, cid: str, name: str | None = None, teach: str | None = None, *,
                     append_from=None, include_gripper=None, expected_sha256=None) -> str | None:
        if not self.gate.motion_allowed():
            return "急停锁存中"
        with self._record_start:
            with self._arm_lock:
                snap = self.arm.poll()
                if self._enable_required:
                    return "请先使能机械臂"
                if snap.recording or snap.replay_active or snap.moving:
                    return "请先停止当前运动或录制"
                self._drop_cart()
            err = self.arm.record_start(name, teach, append_from=append_from, include_gripper=include_gripper,
                                        expected_sha256=expected_sha256)
            if not err:
                self._note()
            return err

    @manual_control(outside_tick=True)
    def on_rec_delete(self, cid: str, path: str, *, expected_sha256=None) -> str | None:
        return self.arm.delete_traj(path, expected_sha256=expected_sha256)

    @manual_control(outside_tick=True)
    def on_rec_rename(self, cid: str, path: str, dest: str, *, expected_sha256=None) -> str | None:
        return self.arm.rename_traj(path, dest, expected_sha256=expected_sha256)

    @manual_control(outside_tick=True)
    def on_rec_stop(self, cid: str) -> str | None:
        with self._arm_lock:
            if self.arm.poll().recording:
                self._drop_cart_motion(cid)
        return self.arm.record_stop()

    @manual_control(outside_tick=True)
    def on_replay(
        self,
        cid: str,
        path: str,
        rate: float = 1.0,
        speed: float | None = None,
        *, expected_sha256=None, request_id=None,
    ) -> str | None:
        spd = finite(speed if speed is not None else self.cfg.arm_speed_deg_s, "接近速度", lo=5, hi=80)
        # 单独回放也走相同的作业准备、确认、取消和代次核验。
        self._program_control(cid, "run", {"name": "单独回放", "request_id": request_id,
                             "expected_sha256": expected_sha256, "nodes": [
            {"type": "replay", "file": path, "rate": rate, "speed": spd}]}, WorkbenchStore())
        return None

    @manual_control
    def on_home(self, cid: str, speed: float) -> str | None:
        if not self.gate.motion_allowed():
            return "急停锁存中"
        blocked = self.arm.refuse_motion()
        if blocked:
            return blocked
        if self.arm_mode() not in ("Position", "Impedance"):
            return "请先切回 Position 再复位"
        if self.arm_mode() == "Impedance" and self.arm.float_writer_active():
            return "阻抗环运行中请先切回 Position"
        self._drop_cart()
        err = self.arm.home(speed)
        if err:
            return err
        self._note()
        return None

    @manual_control
    def on_gripper(
        self, cid: str, open_: bool | None = None, deg: float | None = None, effort: int | None = None,
        *, receipt: dict | None = None,
    ) -> str | None:
        if not self.gate.motion_allowed():
            return "急停锁存中"
        blocked = self.arm.refuse_motion()
        if blocked:
            return blocked
        if deg is not None and open_ is not None:
            return "夹爪角度和开合不能同时指定"
        if effort is not None:
            effort = gripper_effort(effort)
        before = self.arm.submission_mark() if receipt is not None and isinstance(self.arm, FafuArm) else None
        if deg is not None:
            setter = getattr(self.arm, "set_gripper_deg", None)
            if not callable(setter):
                return "该后端不支持角度控制"
            err = setter(finite(deg, "夹爪角度"), effort=effort)
        elif open_ is not None:
            value = _boolean(open_, "开合")
            err = (self.arm.set_gripper_open(value, effort=effort) if effort is not None
                   else self.arm.set_gripper_open(value))
        elif effort is not None and callable(getattr(self.arm, "set_gripper_effort", None)):
            err = self.arm.set_gripper_effort(effort)
        else:
            return "未指定夹爪动作或后端不支持"
        if err:
            return err
        if receipt is not None and (deg is not None or open_ is not None):
            # 在同一控制锁内取受理编号。仅调力矩不产生动作，也不返回上次动作编号。
            receipt["grip_id"] = self.arm.gripper_receipt(after=before)["grip_id"]
        self._note()
        return None

    def _prepare_connection(self) -> None:
        prepare = getattr(self.arm, "prepare_connection", None)
        self._enable_required = callable(prepare)
        if callable(prepare):
            prepare()

    def _publish_connection(self, status: str, error: str = "") -> None:
        with self._lock:
            self.world.connection = {
                "kind": connection_kind(self.arm_kind()),
                "port": str(self.cfg.arm_port or "") if self.arm_kind() == "fafu" else "",
                "status": status, "error": error, "session": self._connection_session,
                "enable_required": self._enable_required,
            }
            if status != "connected":
                self.world.arm.online = False
                self.world.arm.enabled = False
                self.world.arm.moving = False
                self.world.arm.backend = self.arm_kind()
                self.world.arm.link_err = error

    @manual_control(outside_tick=True, allow_disconnected=True)
    def on_link(self, cid: str, action: str, kind: str | None = None, port: str | None = None) -> str | None:
        act = str(action or "").strip().lower()
        if act not in ("connect", "disconnect"):
            return "未知连接动作"
        if self._arm_switching:
            return "连接操作正在进行，请等待完成"
        with self._arm_lock:
            if self.program.active:
                return "程序占用机械臂，请先停止程序"
            if act == "connect":
                try:
                    name = target_backend(kind) if kind is not None else self.arm_kind()
                    requested = serial_endpoint(port if port is not None else self.cfg.arm_port) if name == "fafu" else ""
                except ValueError as exc:
                    return str(exc)
                snap = self.arm.poll()
                online = snap.online and not self._link_disconnected
                current_port = str(snap.serial_port or self.cfg.arm_port or "")
                if online:
                    if name == self.arm_kind() and (name != "fafu" or requested == current_port):
                        return None
                    return "请先断开当前连接，再连接其它串口或仿真"
                if name == "fafu":
                    if not serial_guard.live_serial_allowed():
                        return "当前进程未允许真机串口，请使用真机启动器后连接；不会改连仿真"
            else:
                snap = self.arm.poll()
                if snap.recording or snap.replay_active:
                    return "请先停止录制或回放，再断开设备"
                if self._link_disconnected and not self.arm.activity.attached:
                    return None

            self._arm_switching = True
            self._connection_session = secrets.token_hex(12)
            self._enable_required = True
            self._session_required = True
            self._program_session.cancel.set()
            self._endpoint_hold = None
            self._drop_cart()
            self._ik_err = ""
            self._cmd_err = ""
            self._link_disconnected = True
            self._publish_connection("connecting" if act == "connect" else "disconnecting")
        epoch = self.gate.epoch
        old = self.arm
        try:
            # 原连接释放失败时必须保留引用，不在异常分支重复关闭。
            old.stop()
            if act == "disconnect":
                self._publish_connection("disconnected")
                return None
            if self._stop.is_set() or self.gate.epoch != epoch or not self.gate.motion_allowed():
                raise RuntimeError("连接操作已撤销")
            self.cfg.arm, self.cfg.arm_port = name, requested
            self.arm = DisconnectedArm(name, self.cfg.arm_joints)
            self.arm = build_arm(name, self.cfg.arm_joints, self.cfg.arm_speed_deg_s,
                self.cfg.arm_has_gripper, sdk=self.cfg.arm_sdk, cfg_path=self.cfg.arm_cfg,
                port=requested, allow_motion=name == "sim" or self.cfg.arm_allow_motion,
                gripper_id=self.cfg.arm_gripper_id)
            self.world.arm = ArmSnap(online=False, enabled=False, backend=name,
                n=self.cfg.arm_joints, ok=[False]*self.cfg.arm_joints)
            self._publish_connection("connecting")
            self.arm.start()
            snap = self.arm.poll()
            if not snap.online:
                raise RuntimeError(snap.link_err or "设备未响应")
            if self._stop.is_set() or self.gate.epoch != epoch or not self.gate.motion_allowed():
                raise RuntimeError("连接期间急停或控制权变更")
            self._prepare_connection()
            self._link_disconnected = False
            with self._lock:
                self.world.arm = snap
            self._publish_connection("connected")
            logger.info("已连接 %s %s，等待显式使能", name, requested)
            return None
        except Exception as exc:
            reason = str(exc)
            if self.arm is not old:
                try:
                    self.arm.stop()
                except Exception as close_error:
                    reason += f"，连接资源未释放 {close_error}"
            self._publish_connection("error", reason)
            return reason
        finally:
            self._arm_switching = False
            self.note_device_change()

    def on_script(self, cid: str, name: str) -> str | None:
        from robot_station.adapters.fafu_arm import map_script

        op = map_script(name)
        if op == "estop":
            self.on_estop("script")
            return None
        return self._manual_script(cid, name, op)

    @manual_control
    def _manual_script(self, cid, name, op):
        if not self.gate.motion_allowed():
            return "急停锁存中"
        blocked = self.arm.refuse_motion()
        if blocked:
            return blocked
        runner = getattr(self.arm, "run_mapped_script", None)
        if not callable(runner):
            if op == "home":
                self.arm.home(self.cfg.arm_speed_deg_s)
                return None
            return "此后端不运行脚本进程"
        err = runner(name)
        if err:
            return err
        self._note()
        return None

    @manual_control(outside_tick=True)
    def on_power(self, cid: str, on: bool) -> str | None:
        if not self.gate.motion_allowed():
            return "急停锁存中"
        # Explicit enable is allowed through the disabled-motion interlock;
        # connection/read-only refusal still applies to every adapter.
        check = getattr(self.arm, "refuse_power_change", self.arm.refuse_motion)
        blocked = check()
        if blocked:
            return blocked
        epoch = self.gate.epoch
        if _boolean(on, "使能动作"):
            err = self.arm.set_powered(True)
        else:
            # 和控制拍互斥地撤销排队目标。耗时的实际去使能由写者执行。
            with self._arm_lock:
                err = self.arm.set_powered(False)
        if err:
            return err
        if epoch != self.gate.epoch or not self.gate.motion_allowed():
            return "急停或控制权变化，使能已撤销"
        self._enable_required = not on
        self._publish_connection("connected")
        self._set_cmd_err("")
        self._note()
        return None

    def note_rtt_ms(self, ms: float) -> None:
        self.world.last_rtt_ms = float(ms)

    def snapshot(self) -> dict:
        with self._lock:
            data = self.world.as_dict()
            serial = serial_guard.live_serial_allowed()
            allowed = self.cfg.arm_allow_motion is True and (
                self.arm_kind() != "fafu" or getattr(self.arm, "allow_motion", False) is True)
            data["permissions"] = {"serial": serial, "motion": serial and allowed}
            data["control"].update(target_hz=self.cfg.control_hz, robot_id=self.cfg.robot_id,
                                   motion_config_rev=self._boot_config_rev)
            data["cmd_err"] = self._cmd_err
            data["connection"].update(owner=self.gate.owner, epoch=self.gate.epoch)
            data["arm"]["command_enabled"] = bool(data["arm"]["command_enabled"]
                                                   and self.gate.motion_allowed() and not self._enable_required)
            data["program"] = self.program.snapshot()
            data["control"]["trace_dropped"] = self._trace.dropped
            data["control"]["trace_error"] = self._trace.last_error
            hold = self._endpoint_hold
            data["trajectory"] = {"endpoint_hold_id": hold.id if hold else ""}
            return data

    def _finish_endpoint(self, hold, *, problem=""):
        self._endpoint_hold = None
        if hold.pending:
            return
        if problem:
            self.arm.abort_unverified_motion(problem)
            self._set_cmd_err(problem)
        else:
            self.arm.park_joint_path()

    def _endpoint_problem(self, hold, snap):
        return hold.problem(snap, control_now(), self._binding(snap), self.gate, self.program.active)

    def _tick_endpoint(self, now):
        hold = self._endpoint_hold
        if not hold or not self.gate.motion_allowed():
            return
        expired = now - hold.touch >= ENDPOINT_HOLD_TIMEOUT_S
        if hold.pending:
            if expired:
                self._endpoint_hold = None
            return
        snap = self.arm.poll()
        problem = self._endpoint_problem(hold, snap)
        if problem or expired or hold.reached(snap):
            self._finish_endpoint(hold, problem=problem)

    def _prepare_endpoint(self, cid, name, msg):
        hold_id = msg.get("hold_id")
        if not isinstance(hold_id, str) or not 1 <= len(hold_id) <= 96:
            raise ValueError("请使用新版界面的按住移动按钮")
        with self._arm_lock:
            if self.program.active:
                raise ValueError("程序占用机械臂")
            snap = self.arm.poll()
            self._program_ready(snap)
            if self.gate.owner and self.gate.owner != cid:
                raise ValueError("其他窗口持有控制权")
            binding = self._binding(snap)
            self._requests.remember(self._requests.check(cid, binding.session, hold_id, endpoint=True))
        target = EndpointHold.read_target(name, snap, msg.get("source_sha256"))
        with self._arm_lock:
            snap = self.arm.poll()
            self._program_ready(snap)
            if (self.program.active or binding != self._binding(snap)
                    or self.gate.owner not in ("", cid)):
                raise ValueError("准备期间控制权或设备变化")
            hold = EndpointHold(hold_id, cid, binding, target, control_now())
            if hold.reached(snap):
                return {"name": name, "active": False, "reached": True}
            # 耗时解析结束后仍不发运动。操作者必须继续按住并回传本次准备生成的凭据。
            if not self._claim(cid, expected=binding.owner_epoch):
                raise ValueError("准备期间控制权已变化")
            self._endpoint_hold = hold
            return {"name": name, "active": True, "pending": True, "press": hold.press, "reached": False}

    def _endpoint_input(self, cid, action, msg):
        with self._arm_lock:
            hold = self._endpoint_hold
            if not hold or hold.owner != cid or hold.id != msg.get("hold_id"):
                return {"active": False}
            now = control_now()
            release = action == "traj_endpoint_stop" or now - hold.touch >= ENDPOINT_HOLD_TIMEOUT_S
            if release and hold.pending:
                self._endpoint_hold = None
                return {"active": False}
            if not release and hold.press != msg.get("press"):
                raise ValueError("按住凭据缺失或已过期")
            snap = self.arm.poll()
            problem = self._endpoint_problem(hold, snap)
            if problem or release:
                self._finish_endpoint(hold, problem=problem)
                if problem:
                    raise ValueError(problem)
                return {"active": False}
            if hold.pending:
                self._endpoint_hold = None
                self._program_ready(snap)
                error = self.on_path(cid, [list(hold.target)], 10)
                if error:
                    raise ValueError(error)
                hold.pending = False
                self._endpoint_hold = hold
            hold.touch = now
            return {"active": True, "pending": False}

    def on_workbench(self, cid: str, msg: dict) -> dict:
        """Asset editing and program control share one request/response channel."""
        if self._session_required and workbench_control(msg) and getattr(self._request, "session", None) is None:
            return self.handle({**msg, "cid": cid, "t": "workbench"})
        reply = {"t": "ack", "op": "workbench", "action": msg.get("action"),
                 "request_id": msg.get("request_id"), "session": msg.get("session")}
        try:
            store = WorkbenchStore()
            action = str(msg.get("action") or "")
            if action == "catalog":
                result = store.catalog()
            elif action in ("points_save", "points_import"):
                raw = import_points(msg.get("source")) if action == "points_import" else msg.get("points")
                points = store.save_points(raw, expected_sha256=msg.get("points_sha256"))
                result = {"waypoints": points, "points_sha256": content_hash(points)}
            elif action == "point_capture":
                snap = self.arm.poll()
                if not snap.online:
                    raise ValueError("请先连接机械臂或仿真臂")
                q = snap.target_deg if msg.get("source") == "target" else snap.feedback_deg
                if q is None:
                    raise ValueError("当前实测姿态未知，无法记录路点")
                result = {"q": six(q, "捕获姿态")}
            elif action == "parse":
                nodes = parse_script(msg.get("script", "")) if "script" in msg else validate_tree(msg.get("nodes"))
                result = {"nodes": nodes, "script": format_script(nodes)}
            elif action == "save":
                result = store.save(msg.get("name"), msg.get("nodes"),
                                    expected_sha256=msg.get("program_sha256"))
            elif action == "load":
                result = store.load(msg.get("name"))
            elif action == "delete":
                store.delete(msg.get("name"), expected_sha256=msg.get("program_sha256"))
                result = store.catalog()
            elif workbench_control(msg):
                busy = self._acquire_command()
                if busy:
                    raise ValueError(busy)
                try:
                    if action.startswith("traj_"):
                        result = self._trajectory_action(cid, action, msg)
                    else:
                        result = self._program_control(cid, action, msg, store)
                finally:
                    self._commands.release()
            elif action.startswith("traj_"):
                result = self._trajectory_action(cid, action, msg)
            else:
                raise ValueError(f"未知工作台操作 {action}")
            return {**reply, "ok": True, "data": result}
        except (ValueError, OSError, TypeError, KeyError, RuntimeError, RecursionError) as exc:
            return {**reply, "ok": False, "error": str(exc)}

    def _trajectory_action(self, cid: str, action: str, msg: dict) -> dict:
        from robot_station.trajectory_workspace import migrate_joints, process_trajectory

        name = str(msg.get("file") or "")
        if self._session_required:
            editing = action == "traj_process" and ("operations" in msg or msg.get("save"))
            versioned = (action in ("traj_delete", "traj_rename", "traj_execute", "traj_endpoint") or
                         (action == "traj_record" and name) or editing)
            if versioned and not msg.get("source_sha256"):
                raise ValueError("缺少录制文件版本，请重新预览")
            if editing and msg.get("save"):
                for steps in (msg.get("operations", []), msg.get("future", [])):
                    if not isinstance(steps, list):
                        raise ValueError("编辑历史格式无效")
                    if any(isinstance(op, dict) and op.get("type") == "merge" and not op.get("merge_sha256")
                           for op in steps):
                        raise ValueError("缺少追加轨迹版本，请重新预览")
        if action == "traj_execute":
            error = self.on_replay(cid, name, number(msg.get("rate", 0.5), 0.5, 1, "回放倍率"),
                                   number(msg.get("speed", 10), 5, 30, "起点速度"),
                                   expected_sha256=msg.get("source_sha256"), request_id=msg.get("request_id"))
            if error:
                raise ValueError(error)
            return {**self.program.snapshot(), "name": name}
        if action == "traj_migrate":
            return migrate_joints(name, msg.get("source_sha256"), msg.get("confirm_joints_only"))
        if action in ("traj_record", "traj_record_stop"):
            error = (self.on_rec_stop(cid) if action == "traj_record_stop" else
                     self.on_rec_start(cid, msg.get("name"), msg.get("teach"),
                                       append_from=name or None, include_gripper=msg.get("include_gripper"),
                                       expected_sha256=msg.get("source_sha256")))
            if error:
                raise ValueError(error)
            snap = self.arm.poll()
            return {"name": snap.traj_file, "channel": snap.rec_channel}
        if action == "traj_endpoint":
            return self._prepare_endpoint(cid, name, msg)
        if action in ("traj_endpoint_touch", "traj_endpoint_stop"):
            return self._endpoint_input(cid, action, msg)
        with self._arm_lock:
            snap = self.arm.poll()
            busy = snap.recording or snap.replay_active or self.program.active or self._endpoint_hold
            if busy:
                raise ValueError("请先停止录制、回放或程序，再操作轨迹文件")
        # 校验文件哈希和编辑可能很慢，绝不持有控制拍的锁。
        if action in ("traj_rename", "traj_delete"):
            expected = msg.get("source_sha256")
            if action == "traj_rename":
                error = self.on_rec_rename(cid, name, str(msg.get("name") or ""), expected_sha256=expected)
            else:
                error = self.on_rec_delete(cid, name, expected_sha256=expected)
            if error:
                raise ValueError(error)
            if action == "traj_rename":
                from robot_station.traj import sanitize_traj_name
                return {"name": sanitize_traj_name(msg.get("name"))}
            return {}
        if action != "traj_process":
            raise ValueError("未知轨迹操作")
        return process_trajectory(name, msg.get("operations"), save=_boolean(msg.get("save", False), "保存"),
                                  dest=str(msg.get("name") or ""), future=msg.get("future"),
                                  expected_sha256=msg.get("source_sha256"))

    def _binding(self, snap):
        return DeviceBinding.capture(self._connection_session, self.gate.epoch, snap)

    def _program_ready(self, snap):
        if self._arm_switching or self._link_disconnected or not self.gate.motion_allowed():
            raise ValueError("连接变化或急停锁存")
        if self._endpoint_hold or snap.recording or self._record_start.locked():
            raise ValueError("请先结束末点移动或示教录制")
        if snap.ctrl_mode != "Position":
            raise ValueError("程序需要 Position 模式")
        err = device_problem(snap, control_now())
        if err:
            raise ValueError(err)
        if not snap.command_enabled or self._enable_required:
            raise ValueError(self.arm.refuse_motion() or "请先连接并使能机械臂")
        if (snap.moving or snap.replay_active or snap.joint_path_active or snap.motion_target
                or snap.gripper_action.get("status") in ("queued", "sending", "sent")
                or snap.interruption.get("status") in ("stopping", "unknown")):
            raise ValueError("请先停止当前动作并确认状态")

    def _program_control(self, cid, action, msg, store):
        with self._arm_lock:
            running = self.program
            self._program_session.require_access(cid, action, msg, strict=self._session_required,
                                                 owner=self.gate.owner)
            if action in ("stop", "pause"):
                return self._request_program_stop(cid, pause=action == "pause")
            if action not in ("run", "step", "resume"):
                raise ValueError(f"未知工作台操作 {action}")
            key = self._requests.check(cid, self._connection_session, msg.get("request_id"))
            if not self.gate.motion_allowed():
                raise ValueError("急停锁存中")
            epoch = self.gate.epoch
            snap = self.arm.poll()
            if running.status == "paused" and action in ("resume", "step"):
                self._validate_binding(snap)
                if not self._claim(cid, expected=epoch):
                    raise ValueError("无法取得控制权")
                try:
                    running.resume(snap, control_now(), self._dispatch_program_node, single=action == "step")
                except Exception as exc:
                    # 恢复前的检查失败仍保持暂停。已进入运行态时必须撤销可能排队的目标。
                    if running.status == "running":
                        self._fault_program(exc, snap)
                    raise
                self._program_session.touched_at = control_now()
                self._requests.remember(key)
                self._note()
                return running.snapshot()
            if action == "resume":
                raise ValueError("没有可继续的暂停程序")
            if running.active or self._program_session.preparing:
                raise ValueError("请先停止当前动作或程序，等待旧准备退出")
            self._program_ready(snap)
            spec = self.arm.path_spec()
            binding = self._binding(snap)
            start = tuple(six([snap.samples[i].degrees for i in range(1, 7)], "程序起点"))
            request = ProgramRequest.parse(msg)
            if not self._claim(cid, expected=epoch):
                raise ValueError("无法取得控制权")
            self._drop_cart()
            # 与急停的会话撤销排序。检查与发布之间不得丢掉针对新实例的撤销。
            with self._lock:
                if (not self.gate.motion_allowed() or self.gate.owner != cid
                        or not binding.same_session(self._connection_session, self.gate.epoch)):
                    raise ValueError("开始前会话已变化，已取消")
                session = ProgramSession.start(request, cid, control_now(), single=action == "step", trace=self._trace)
                self._program_session = session
            self._note()
            self._requests.remember(key)
            session.runner.log("preparing", session.touched_at, snap)

        def accept(plan):
            with self._arm_lock:
                if not self._may_activate(session):
                    return
                current = self.arm.poll()
                self._program_ready(current)
                if self._binding(current) != binding or self.gate.owner != cid:
                    raise ValueError("预检期间设备、控制权或模型已变化")
                if not at_pose(current.samples, start):
                    raise ValueError("预检期间实测起点已变化，请重新预检")
                session.runner.activate(plan, current, control_now(), binding)
                self._set_cmd_err("")

        def fail(reason):
            with self._arm_lock:
                if self._may_activate(session):
                    session.runner.stop(reason)
                    self._set_cmd_err(session.runner.error)

        return session.prepare(request, store, spec, start, accept=accept, fail=fail)

    def _may_activate(self, session):
        return (session is self._program_session and session.runner.status == "preparing"
                and not self._stop.is_set() and not session.cancel.is_set())

    def _validate_binding(self, snap):
        self._program_session.require_device(self._binding(snap), self.gate)

    def _stop_snapshot(self):
        try:
            return self.arm.poll()
        except Exception as exc:
            # 很可能仍有普通目标。缺少中断依据时，退出普通控制路径并明确标记制动未确认。
            reason = f"停止未确认，无法获取停止快照 {exc}"
            self.on_estop(reason)
            raise ValueError(reason) from exc

    def _interrupt_target(self, snap, binding, *, gripper=False, pause=False, fault=""):
        """在运动锁内复查设备、发起停止并核对回执。停止到位由后续控制拍独立确认。"""
        try:
            problem = device_problem(snap, control_now(), gripper=gripper)
            if binding is not None and not binding.same_device(snap):
                problem = problem or "设备或反馈来源已变化"
            if self._link_disconnected or not snap.command_enabled:
                problem = problem or "已失去写入授权"
            if problem:
                if self.arm.has_motion_target() or self.arm.has_pending_motion() or gripper:
                    self.arm.abort_unverified_motion(fault or problem, require_gripper=gripper)
                return self.arm.poll(), problem
            if fault and not self.arm.has_motion_target():
                return self.arm.poll(), None
            try:
                error = self.arm.interrupt(pause=pause, require_gripper=gripper)
            except Exception as exc:
                error = f"停止未确认，中断操作异常 {exc}"
            after = self.arm.poll()
            error = error or interruption_problem(snap.interruption, after.interruption,
                                                  pause=pause, gripper=gripper)
            if error and (self.arm.has_motion_target() or after.interruption.get("status") == "stopping"):
                self.arm.abort_unverified_motion(error, require_gripper=gripper)
                after = self.arm.poll()
                if self.arm.has_motion_target() and after.command_enabled:
                    raise RuntimeError("无法撤销原运动目标")
            return after, error
        except Exception as exc:
            reason = f"停止未确认，中断复核失败 {exc}"
            self.on_estop(reason)
            raise ValueError(reason) from exc

    def _request_program_stop(self, cid, *, pause):
        job = self.program
        if job.status == "preparing" and not pause:
            self._program_session.cancel.set()
            job.stop()
            return job.snapshot()
        if pause and job.status != "running":
            raise ValueError("没有可暂停的运行实例")
        if not isinstance(self.arm, FafuArm) or self._link_disconnected:
            raise ValueError("设备未连接")
        snap = self._stop_snapshot()
        if snap.recording:
            raise ValueError("请在录制面板停止录制")
        if job.status == "stopping":
            return job.snapshot()
        if not job.active:
            if snap.interruption.get("status") == "unknown":
                raise ValueError(snap.interruption.get("reason") or "停止未确认")
            if snap.interruption.get("status") == "stopping":
                return {**job.snapshot(), "interruption": dict(snap.interruption)}
            if not (self._endpoint_hold or self._cart_pending or self.arm.has_motion_target()):
                raise ValueError("当前没有可停止的程序或手动动作")
        if not self.gate.motion_allowed() or not self._claim(cid):
            raise ValueError("急停锁存或控制权已变化")
        self._program_session.touched_at = control_now()
        self._drop_cart()
        endpoint, self._endpoint_hold = self._endpoint_hold, None
        if endpoint and endpoint.pending and not job.active:
            return {**job.snapshot(), "interruption": dict(snap.interruption)}
        binding = job.binding if job.active else (endpoint.binding if endpoint else None)
        after, reason = self._interrupt_target(snap, binding, gripper=job.active and job.needs_grip, pause=pause)
        if reason:
            reason = self._stop_reason(reason, after.writer_error)
            if job.active:
                job.stop(reason, arm=after)
            self._set_cmd_err(reason)
            raise ValueError(reason)
        if job.active:
            job.request_stop(snap, self._program_session.touched_at, after.interruption["id"], pause=pause)
        return {**job.snapshot(), "interruption": after.interruption}

    def _dispatch_program_node(self, node, operation, resume):
        if not self.gate.motion_allowed() or self.program.status != "running":
            raise ValueError("急停或作业已中止")
        return dispatch_node(self.arm, node, operation, resume)

    @staticmethod
    def _stop_reason(reason, error):
        if not error or error in reason:
            return reason
        return error if reason in error else f"{reason}，{error}"

    def _fault_program(self, exc, snap):
        self._program_session.cancel.set()
        reason = str(exc) or type(exc).__name__
        job = self.program
        try:
            if self.gate.motion_allowed() and job.status != "preparing":
                snap, error = self._interrupt_target(snap, job.binding, gripper=job.needs_grip, fault=reason)
                reason = self._stop_reason(self._stop_reason(reason, error), snap.writer_error)
        finally:
            # 在同一份终态上发布原始故障和中断结果，不能先写日志再改错误文本。
            job.stop(reason, arm=snap)
            self._set_cmd_err(job.error or reason)
        return snap

    def wait_snap(self, last_seq: int, timeout_s: float = 0.25) -> tuple[int, dict]:
        """Block until world.seq moves past last_seq, then return (seq, snapshot)."""
        deadline = control_now() + max(0.0, float(timeout_s))
        seq = last_seq
        with self._pub:
            while not self._stop.is_set():
                with self._lock:
                    seq = int(self.world.seq)
                if seq != last_seq:
                    break
                remaining = deadline - control_now()
                if remaining <= 0:
                    break
                self._pub.wait(remaining)
        return seq, self.snapshot()

    def _set_cmd_err(self, err: str | None) -> None:
        with self._lock:
            self._cmd_err = str(err or "")

    def handle(self, msg: dict[str, Any], *, registration=None) -> dict[str, Any] | None:
        """网络请求在实际出队后再核对会话，急停和保活不等待普通 RPC。"""
        if not isinstance(msg, dict):
            return rejected({}, "命令必须是对象")
        lock = False
        session = getattr(self._request, "session", None)
        previous = getattr(self._request, "registration", None)
        try:
            self._request.session = self._request.registration = None
            if emergency_message(msg):
                self.on_estop(str(msg.get("reason") or "operator")[:128])
                return {"t": "ack", "op": "e", "ok": True, "accepted": True}
            kind = msg.get("t")
            if registration is not None:
                with self._lock:
                    if self.clients.get(msg.get("cid")) is not registration:
                        return rejected(msg, "窗口已断开或重新登记")
            self._request.registration = registration
            if needs_session(msg):
                if kind != "touch":
                    busy = self._acquire_command()
                    if busy:
                        return rejected(msg, busy)
                    lock = True
                if self._retiring:
                    return rejected(msg, "站控正在退出")
                if self._arm_switching and kind != "touch":
                    return rejected(msg, "连接操作正在进行，请等待完成")
                if self._session_required and msg.get("session") != self._connection_session:
                    if kind in ("touch", "park"):
                        return None
                    return rejected(msg, "连接会话已变化，请等待最新设备状态后重试，旧指令未执行")
                if kind not in ("clear", "touch", "release") and not self.gate.motion_allowed():
                    self._set_cmd_err("急停锁存中")
                    return rejected(msg, "急停锁存中")
                if not msg.get("cid"):
                    return rejected(msg, "缺少控制客户端")
                if self._session_required:
                    with self._lock:
                        current = self.clients.get(msg["cid"])
                        if current is None or (registration is not None and registration is not current):
                            return rejected(msg, "控制客户端未注册或已断开")
                        self._request.registration = current
                    if kind == "grav_urdf" and not msg.get("source_sha256"):
                        return rejected(msg, "缺少模型版本，请刷新并核对重力 URDF")
                    if kind in ("rec_delete", "rec_rename", "replay") and not msg.get("source_sha256"):
                        return rejected(msg, "缺少录制文件版本，请重新预览")
                    self._request.session = msg["session"]
            discrete = kind in ("path", "home") or (kind in ("arm", "cart_go") and not msg.get("stream"))
            arm = self.arm
            before = arm.submission_mark() if discrete and isinstance(arm, FafuArm) else None
            result = self._handle(msg)
            # 在普通指令独占区内核对提交来源，界面按编号关联稍后到达的状态。
            if before is not None and result and result.get("ok") is True:
                if arm is not self.arm:
                    raise ValueError("关节目标所属设备已变化")
                result["data"] = {"joint_id": arm.joint_receipt(after=before)["joint_id"]}
            if result is not None and "request_id" in msg:
                result["request_id"] = msg["request_id"]
            return result
        except (ValueError, KeyError, TypeError, IndexError, OverflowError) as exc:
            return rejected(msg, str(exc) or "命令格式不正确")
        except Exception as exc:
            logger.exception("运动指令失败")
            return rejected(msg, str(exc))
        finally:
            self._request.session, self._request.registration = session, previous
            if lock:
                self._commands.release()

    def _handle(self, msg: dict[str, Any]) -> dict[str, Any] | None:
        kind = msg.get("t")
        cid = str(msg.get("cid") or "")
        if self._arm_switching and kind not in ("add", "drop", "touch", "rtt", "e", "park", "arm_src"):
            return {"t": "ack", "ok": False, "error": "连接操作正在进行", "op": str(kind or "")}
        if kind == "release":
            released = self._release_owner(cid, "已释放控制权")
            return {"t": "ack", "ok": released, "op": "release",
                    "error": None if released else "当前窗口没有控制权"}
        if kind == "add":
            if cid:
                self.add_client(cid)
        elif kind == "workbench":
            return self.on_workbench(cid, msg)
        elif kind == "drop":
            if cid:
                self.drop_client(cid)
        elif kind == "touch":
            self.on_touch(cid)
        elif kind == "park":
            self.on_park(cid)
        elif kind == "arm_src":
            err = self.on_arm_src(cid, str(msg.get("mode") or ""))
            self._set_cmd_err(err)
            return {"t": "ack", "ok": err is None, "error": err, "op": "arm_src"}
        elif kind == "e":
            self.on_estop(str(msg.get("reason") or "operator"))
        elif kind == "clear":
            err = self.on_clear_estop(cid)
            return {"t": "ack", "ok": err is None, "error": err, "op": "clear"}
        elif kind == "arm":
            q = msg.get("q") or []
            speed = finite(msg.get("speed", self.cfg.arm_speed_deg_s), "速度", lo=.01, hi=180)
            stream = _boolean(msg.get("stream", False), "跟随")
            err = self.on_arm_targets(
                cid, six(q), speed, stream=stream, t0=msg.get("t0")
            )
            self._set_cmd_err(err)
            return {"t": "ack", "ok": err is None, "error": err, "op": "arm"}
        elif kind == "home":
            speed = finite(msg.get("speed", self.cfg.arm_speed_deg_s), "速度", lo=.01, hi=180)
            err = self.on_home(cid, speed)
            self._set_cmd_err(err)
            return {"t": "ack", "ok": err is None, "error": err, "op": "home"}
        elif kind == "grip":
            deg = msg.get("deg")
            effort = msg.get("effort")
            open_raw = msg.get("open")
            receipt = {}
            err = self.on_gripper(
                cid,
                None if open_raw is None else _boolean(open_raw, "夹爪开合"),
                None if deg is None else finite(deg, "夹爪角度"),
                None if effort is None else gripper_effort(effort),
                receipt=receipt,
            )
            self._set_cmd_err(err)
            return {"t": "ack", "ok": err is None, "error": err, "op": "grip", **(receipt if err is None else {})}
        elif kind == "mode":
            err = self.on_mode(cid, msg.get("mode"))
            self._set_cmd_err(err)
            return {"t": "ack", "ok": err is None, "error": err, "op": "mode"}
        elif kind == "grav_urdf":
            err = self.on_grav_urdf(cid, str(msg.get("name") or msg.get("urdf") or ""),
                                    expected_sha256=msg.get("source_sha256"))
            self._set_cmd_err(err)
            return {"t": "ack", "ok": err is None, "error": err, "op": "grav_urdf"}
        elif kind == "teach":
            q = msg.get("q") or []
            err = self.on_teach(cid, six(q), t0=msg.get("t0"))
            self._set_cmd_err(err)
            return {"t": "ack", "ok": err is None, "error": err, "op": "teach"}
        elif kind == "cart":
            dxyz = vector(msg.get("dxyz", [0, 0, 0]), 3, "笛卡尔增量")
            drpy = vector(msg.get("drpy", [0, 0, 0]), 3, "姿态增量")
            err = self.on_cartesian(cid, dxyz, drpy, t0=msg.get("t0"), speed=msg.get("speed"))
            self._set_cmd_err(err)
            return {"t": "ack", "ok": err is None, "error": err, "op": "cart"}
        elif kind == "cart_go":
            xyz = vector(msg.get("xyz"), 3, "xyz")
            rpy = vector(msg.get("rpy"), 3, "rpy")
            speed = finite(msg.get("speed", self.cfg.arm_speed_deg_s), "速度", lo=.01, hi=180)
            err = self.on_cartesian_pose(cid, xyz, rpy, speed, t0=msg.get("t0"), stream=_boolean(msg.get("stream", False), "跟随"))
            self._set_cmd_err(err)
            return {"t": "ack", "ok": err is None, "error": err, "op": "cart_go"}
        elif kind == "path":
            raw = msg.get("q") or []
            speed = finite(msg.get("speed", self.cfg.arm_speed_deg_s), "速度", lo=.01, hi=180)
            wps = [six(row, "路径目标") for row in raw]
            dt_raw = msg.get("dt")
            durations = vector(dt_raw, len(wps), "分段时间") if dt_raw is not None else None
            err = self.on_path(cid, wps, speed, durations=durations)
            return {"t": "ack", "ok": err is None, "error": err, "op": "path"}
        elif kind == "rec_start":
            teach = msg.get("teach")
            err = self.on_rec_start(cid, msg.get("name"), None if teach is None else str(teach),
                                    include_gripper=msg.get("include_gripper"))
            self._set_cmd_err(err)
            return {"t": "ack", "ok": err is None, "error": err, "op": "rec_start"}
        elif kind == "rec_stop":
            err = self.on_rec_stop(cid)
            self._set_cmd_err(err)
            return {"t": "ack", "ok": err is None, "error": err, "op": "rec_stop"}
        elif kind == "rec_delete":
            err = self.on_rec_delete(cid, str(msg.get("file") or msg.get("path") or ""),
                                     expected_sha256=msg.get("source_sha256"))
            self._set_cmd_err(err)
            return {"t": "ack", "ok": err is None, "error": err, "op": "rec_delete"}
        elif kind == "rec_rename":
            err = self.on_rec_rename(
                cid,
                str(msg.get("file") or msg.get("path") or ""),
                str(msg.get("name") or msg.get("to") or msg.get("dest") or ""),
                expected_sha256=msg.get("source_sha256"),
            )
            self._set_cmd_err(err)
            return {"t": "ack", "ok": err is None, "error": err, "op": "rec_rename"}
        elif kind == "replay":
            err = self.on_replay(
                cid,
                str(msg.get("file") or msg.get("path") or ""),
                finite(msg.get("rate", 1.0), "回放倍率", lo=.5, hi=1.0),
                msg.get("speed"), expected_sha256=msg.get("source_sha256"), request_id=msg.get("request_id"),
            )
            self._set_cmd_err(err)
            return {"t": "ack", "ok": err is None, "error": err, "op": "replay"}
        elif kind == "link":
            err = self.on_link(cid, str(msg.get("action") or ""), msg.get("kind"), msg.get("port"))
            return {"t": "ack", "ok": err is None, "error": err, "op": "link", "request_id":msg.get("request_id")}
        elif kind == "script":
            err = self.on_script(cid, str(msg.get("name") or ""))
            return {"t": "ack", "ok": err is None, "error": err, "op": "script"}
        elif kind == "power":
            err = self.on_power(cid, _boolean(msg.get("on"), "使能动作"))
            return {"t": "ack", "ok": err is None, "error": err, "op": "power"}
        elif kind == "rtt":
            self.note_rtt_ms(finite(msg.get("ms", 0), "延时", lo=0))
        else:
            return rejected(msg, "不支持的操作")
        return None

    def _tick_loop(self) -> None:
        # Linux 的 pid=0 作用于调用线程。启动线程和停止线程不能代替控制线程设置调度。
        self._rt_armed = _linux_rt_begin()
        try:
            self._run_ticks()
        finally:
            if self._rt_armed:
                _linux_rt_end()
                self._rt_armed = False

    def _run_ticks(self):
        period = 1.0 / self.cfg.control_hz
        next_tick = time.perf_counter()
        last = next_tick
        while not self._stop.is_set():
            now_pc = time.perf_counter()
            dt = now_pc - last
            last = now_pc
            try:
                self._step(control_now(), dt)
            except Exception:
                self._note_tick_error()
            # 正常时沿用绝对期限。唤醒或执行过晚时重新排期，不能紧挨着连发旧拍。
            # 预留下半个周期。下一拍仍按两次实际开始的间隔推进，不虚构经过时间。
            next_tick = max(next_tick + period, time.perf_counter() + .5 * period)
            _sleep_until(next_tick)

    def _note_tick_error(self) -> None:
        """Keep the loop alive and make the failure visible to the HUD.

        ``_set_cmd_err`` alone is not enough: telemetry waits for ``world.seq``
        to move, and a persistent failure would freeze the page with no error.
        Logging is rate limited so a 100 Hz failure cannot flood the host log.
        """
        now = control_now()
        # 设备状态未知时，旧的手动、轨迹或示教任务都不能在下一拍自动恢复。
        if self.gate.motion_allowed() and (
                self.program.active or self._endpoint_hold or self._cart_pending or self._cart_follow_owner
                or (isinstance(self.arm, FafuArm) and self.arm.has_pending_motion())):
            self.on_estop("运动拍异常，已撤销普通写入")
        self._tick_err_count += 1
        if now - self._tick_err_last_log >= TICK_ERR_LOG_EVERY_S:
            self._tick_err_last_log = now
            if self._tick_err_count == 1:
                logger.exception("控制拍异常，已跳过本拍")
            else:
                logger.error(
                    "控制拍仍在异常（累计 %d 次），已跳过本拍",
                    self._tick_err_count,
                )
        with self._lock:
            self._cmd_err = TICK_ERR_TEXT
            self.world.seq += 1
            self.world.skipped_ticks += 1
        with self._pub:
            self._pub.notify_all()

    def _step(self, now: float, dt: float) -> None:
        with self._lock:
            ncli = len(self.clients)
            hits = self._cmd_hits
            elapsed = now - self._cmd_t
            if elapsed >= 1.0:
                self.world.cmd_hz = hits / elapsed
                self._cmd_hits = 0
                self._cmd_t = now
            moving = bool(self.world.arm.moving)
        got = self._arm_lock.acquire(blocking=False)
        if not got or self._arm_switching:
            if got:
                self._arm_lock.release()
            with self._lock:
                self.world.skipped_ticks += 1
                if not got:
                    self.world.lock_misses += 1
                self.world.seq += 1
                # 本次没有采集新反馈，不得刷新设备采样时间。
            with self._pub:
                self._pub.notify_all()
            return
        try:
            self._step_arm(now, dt, ncli, moving)
        finally:
            self._arm_lock.release()

    def _step_arm(self, now: float, dt: float, ncli: int, moving: bool) -> None:
        if self.gate.owner and (ncli or self._had_clients):
            self._release_owner(self.gate.owner, "操作者保活超时", timeout_at=now-OWNER_TIMEOUT_S)
        self._tick_endpoint(now)
        if self.program.active and now - self._program_session.touched_at > OWNER_TIMEOUT_S:
            self._fault_program("程序控制连接超时", self.arm.poll())
        self._had_clients = ncli > 0
        if not self.gate.motion_allowed():
            self._drop_cart()
            if self.program.active:
                self.program.stop("急停已触发，程序停止")
        elif (self.arm.activity.manual_stream and not self.program.active
              and self.gate.tick_watchdog(now, moving)):
            self.arm.hold()
            self._drop_cart()
        else:
            try:
                self._flush_cart()
            except Exception as exc:
                logger.exception("笛卡尔增量失败")
                self._ik_err = f"笛卡尔失败 {exc}"
        if self.program.active and self.program.status != "preparing" and self.gate.motion_allowed():
            before = self.arm.poll()
            try:
                self._validate_binding(before)
                self.program.check_health(before, control_now())
            except (ValueError, RuntimeError) as exc:
                self._fault_program(exc, before)
        self.arm.servo(dt)
        executed = control_now()
        with self._lock:
            self.world.executed_ticks += 1
            if self._last_executed_at is not None:
                interval = (executed-self._last_executed_at)*1000
                self.world.last_interval_ms = interval
                peak = self.world.max_interval_ms
                if peak is None or interval > peak:
                    self.world.max_interval_ms = interval
                # 一次长间隔可能跨过多拍，也可能包含抢锁失败。两个计数不可相加。
                if interval >= 2000 / self.cfg.control_hz:
                    self.world.late_intervals += 1
            self._last_executed_at = executed
        arm = self.arm.poll()
        writer_err = arm.writer_error
        if self._link_disconnected:
            arm.online = arm.enabled = arm.moving = False
        elif not arm.online and self.world.connection.get("status") == "connected":
            self._rotate_session()
            self._program_session.cancel.set()
            self._enable_required = True
            self._link_disconnected = True
            self._drop_cart()
            self._endpoint_hold = None
            if self.program.active:
                self.program.stop("设备连接已断开，程序已停止")
            self._publish_connection("error", arm.link_err or "设备连接已断开，请检查后重新连接")
        if self.world.connection.get("status") == "connected":
            self._publish_connection("connected")
        if self.program.active and self.program.status != "preparing" and self.gate.motion_allowed():
            try:
                self._validate_binding(arm)
                if self.program.tick(control_now(), arm, self._dispatch_program_node) == "pause":
                    self._request_program_stop(self._program_session.owner, pause=True)
            except Exception as exc:
                arm = self._fault_program(exc, arm)
        if writer_err:
            self._set_cmd_err(writer_err)
            if not arm.command_enabled:
                self._enable_required = True
        elif self._cmd_err == TICK_ERR_TEXT:
            self._set_cmd_err("")
        if self._ik_err:
            arm.ik_err = self._ik_err
        cam = self.camera.poll() if self.camera is not None else self.world.camera
        with self._lock:
            self.world.seq += 1
            self.world.t_mono = now
            self.world.safety = self.gate.state.name
            self.world.safety_reason = self.gate.reason
            self.world.clients = ncli
            if not self.gate.motion_allowed():
                arm.command_enabled = False
            self.world.arm = arm
            self.world.camera = cam
        with self._pub:
            self._pub.notify_all()
        self._tick_err_count = 0


def run_motion_process(cfg: StationConfig, stop: threading.Event) -> None:
    from robot_station.lock import ExclusiveLock, MOTION_LOCK
    from robot_station.maintenance import ServiceLease

    lock = ExclusiveLock(MOTION_LOCK)
    lock.acquire()
    srv = None
    core: MotionCore | None = None
    boot: threading.Thread | None = None
    try:
        try:
            srv = motion_socket(cfg.motion_host, cfg.motion_port)
        except OSError as exc:
            raise RuntimeError(
                f"运动端口 {cfg.motion_port} 绑不上：{exc}。"
                "已有一份站控在跑就不要再开；确认没人用可加 --replace。"
            ) from exc
        core = MotionCore(cfg, camera=None)
        core._session_required = core._arm_switching = True
        startup_errors = []

        def _boot() -> None:
            try:
                core.start()
            except Exception as exc:
                logger.exception("运动服务未能完成启动")
                startup_errors.append(exc)
                stop.set()

        boot = threading.Thread(target=_boot, name="motion-boot", daemon=True)
        boot.start()
        def retire():
            return not boot.is_alive() and core.begin_retirement()

        with ServiceLease("motion", cfg.motion_port, stop, retire):
            serve_motion(core, cfg.motion_host, cfg.motion_port, stop, srv=srv, already_listening=True)
            srv = None
        if startup_errors:
            raise RuntimeError("运动进程启动失败") from startup_errors[0]
    finally:
        if core is not None:
            core.request_shutdown()
        if boot is not None and boot.is_alive():
            # 控制器构造可能仍在回传设备句柄。保留进程锁和设备引用直到交接结束。
            boot.join()
        if core is not None:
            core.stop()
        if srv is not None:
            try:
                srv.close()
            except OSError:
                pass
        lock.release()
