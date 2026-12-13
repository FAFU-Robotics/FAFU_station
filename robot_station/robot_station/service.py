"""Launcher: motion process + web process. Tests use Station in-process.

Arm and cameras on the customer PC; USB serial to the arm debug board.
"""

from __future__ import annotations

import argparse
import errno
import logging
import os
from contextlib import nullcontext
import signal
import subprocess
import sys
import threading
import time
from pathlib import Path
from typing import Any

from robot_station import APP_TITLE
from robot_station.adapters.camera import CameraBank, build_camera
from robot_station.bridge import MotionClient
from robot_station.config import ROOT, StationConfig, load_config
from robot_station.connection import (
    CONTROL_PROTOCOL, PROTOCOL_ERROR, emergency_message, is_stream, needs_session, rejected,
)
from robot_station.lock import MOTION_LOCK, ExclusiveLock, port_open, wait_lock_free
from robot_station.maintenance import ServiceLease, request_exit
from robot_station.motion import MotionCore, run_motion_process
from robot_station.runtime import RuntimeStatus, inspect_runtime, plan_startup, should_open_browser, station_code_rev

logger = logging.getLogger("station")

TELEOP_HOLD_S = 0.25

def _mark_teleop(owner: object) -> None:
    setattr(owner, "_teleop_mono", time.monotonic())


def _teleop_hot(owner: object) -> bool:
    last = float(getattr(owner, "_teleop_mono", 0.0) or 0.0)
    hot = (time.monotonic() - last) < TELEOP_HOLD_S
    cam = getattr(owner, "camera", None)
    setter = getattr(cam, "set_paused", None)
    if callable(setter):
        setter(hot)
    return hot


class _CommandEndpoints:
    """本进程显式调用的便捷接口。外来命令始终保留发送端原会话，不能自动补领。"""

    def _local_command(self, cid, operation, **fields):
        session = self._current_session()
        if not session:
            return "当前没有可用的控制会话"
        result = self.on_command(cid, {"t": operation, "session": session, **fields})
        if result is not None and not result.get("ok"):
            return str(result.get("error") or "指令被拒绝")
        return None

    def on_workbench(self, cid: str, msg: dict) -> dict:
        return self.on_command(cid, {**msg, "t": "workbench"})

    def on_touch(self, cid):
        return self._local_command(cid, "touch")

    def on_park(self, cid):
        return self._local_command(cid, "park")

    def on_arm_src(self, cid, kind):
        return self._local_command(cid, "arm_src", mode=kind)

    def on_clear_estop(self, cid):
        return self._local_command(cid, "clear")

    def on_arm_targets(self, cid, q_deg, speed, stream=False, t0=None):
        return self._local_command(cid, "arm", q=q_deg, speed=speed, stream=stream, t0=t0)

    def on_home(self, cid, speed):
        return self._local_command(cid, "home", speed=speed)

    def on_gripper(self, cid, open_=None, deg=None, effort=None):
        return self._local_command(cid, "grip", open=open_, deg=deg, effort=effort)

    def on_mode(self, cid, mode):
        return self._local_command(cid, "mode", mode=mode)

    def on_grav_urdf(self, cid, name, *, source_sha256=None):
        return self._local_command(cid, "grav_urdf", name=name, source_sha256=source_sha256)

    def on_teach(self, cid, q_deg, t0=None):
        return self._local_command(cid, "teach", q=q_deg, t0=t0)

    def on_cartesian(self, cid, dxyz, drpy_deg, t0=None, speed=None):
        return self._local_command(cid, "cart", dxyz=dxyz, drpy=drpy_deg, speed=speed, t0=t0)

    def on_cartesian_pose(self, cid, xyz_m, rpy_deg, speed, t0=None, *, stream=False):
        return self._local_command(cid, "cart_go", xyz=xyz_m, rpy=rpy_deg, speed=speed, t0=t0, stream=stream)

    def on_path(self, cid, waypoints, speed, durations=None):
        return self._local_command(cid, "path", q=waypoints, speed=speed, dt=durations)

    def on_rec_start(self, cid, name=None, teach=None, *, include_gripper=None):
        return self._local_command(cid, "rec_start", name=name, teach=teach, include_gripper=include_gripper)

    def on_rec_delete(self, cid, path, *, expected_sha256=None):
        return self._local_command(cid, "rec_delete", file=path, source_sha256=expected_sha256)

    def on_rec_rename(self, cid, path, dest, *, expected_sha256=None):
        return self._local_command(cid, "rec_rename", file=path, name=dest, source_sha256=expected_sha256)

    def on_rec_stop(self, cid):
        return self._local_command(cid, "rec_stop")

    def on_replay(self, cid, path, rate=1.0, speed=None, *, expected_sha256=None):
        return self._local_command(cid, "replay", file=path, rate=rate, speed=speed, source_sha256=expected_sha256)

    def on_link(self, cid, action, kind=None, port=None):
        return self._local_command(cid, "link", action=action, kind=kind, port=port)

    def on_script(self, cid, name):
        return self._local_command(cid, "script", name=name)

    def on_power(self, cid, on):
        return self._local_command(cid, "power", on=on)


class Station(_CommandEndpoints):
    """In-process motion + cameras (unit tests / --in-process)."""

    def __init__(self, cfg: StationConfig) -> None:
        self.cfg = cfg
        self.camera: CameraBank = build_camera(
            cfg.camera, cfg.camera_count, cfg.camera_width, cfg.camera_height, cfg.video_hz
        )
        self.core = MotionCore(cfg, camera=self.camera)
        self._teleop_mono = 0.0

    @property
    def host_ip(self) -> str:
        return self.cfg.listen_host

    @property
    def arm(self):
        return self.core.arm

    def begin_retirement(self) -> bool:
        return self.core.begin_retirement()

    def start(self) -> None:
        self.core.start()

    def stop(self) -> None:
        self.core.stop()

    def add_client(self, cid: str) -> None:
        self.core.add_client(cid)

    def drop_client(self, cid: str) -> None:
        self.core.drop_client(cid)

    def _current_session(self):
        return self.core._connection_session

    def on_command(self, cid: str, msg: dict) -> dict | None:
        if msg.get("t") in ("cart", "arm", "teach", "cart_go"):
            _mark_teleop(self)
        return self.core.handle({**msg, "cid":cid})

    def on_estop(self, reason: str = "operator") -> None:
        self.core.on_estop(reason)

    def note_rtt_ms(self, ms: float) -> None:
        self.core.note_rtt_ms(ms)

    def snapshot(self) -> dict:
        return self.core.snapshot()

    def wait_snap(self, last_seq: int, timeout_s: float = 0.25, decorate: bool = True) -> tuple[int, dict]:
        return self.core.wait_snap(last_seq, timeout_s)

    def teleop_hot(self) -> bool:
        return _teleop_hot(self)


class WebFront(_CommandEndpoints):
    """Web process: cameras + TCP to motion. Same methods as Station for the HTTP server."""

    def __init__(self, cfg: StationConfig, *, expected_motion_config: str | None = None) -> None:
        self.cfg = cfg
        self.camera: CameraBank = build_camera(
            cfg.camera, cfg.camera_count, cfg.camera_width, cfg.camera_height, cfg.video_hz
        )
        self.motion = MotionClient(
            cfg.motion_host, cfg.motion_port,
            boot_rev=station_code_rev(sdk_root=cfg.arm_sdk, cfg_path=cfg.arm_cfg),
            motion_config_rev=expected_motion_config,
        )
        self.clients: set[str] = set()
        self._retiring = False
        self._rtt: float | None = None
        self._lock = threading.Lock()
        self._teleop_mono = 0.0
        self._watch: Any | None = None
        self._camera_boot: threading.Thread | None = None
        self._shutdown = threading.Event()
        self._lifecycle = threading.Lock()

    @property
    def host_ip(self) -> str:
        return self.cfg.listen_host

    def start(self) -> None:
        with self._lifecycle:
            if self._retiring or self._camera_boot is not None:
                raise RuntimeError("网页服务已启动或正在退出")
            self._camera_boot = threading.Thread(target=self._boot_camera, name="cam-boot", daemon=True)
            self._camera_boot.start()
            self._start_camera_watch()
        self.motion.connect(timeout_s=15.0, cancel=self._shutdown)

    def _boot_camera(self) -> None:
        if self._shutdown.is_set():
            return
        try:
            self.camera.start()
        except Exception:
            logger.exception("作业相机启动失败")

    def _start_camera_watch(self) -> None:
        """Hot-plug the work camera in the web process (that is where video lives)."""
        if not getattr(self.cfg, "camera_watch", False):
            return
        try:
            from robot_station.usb_watch import UsbWatcher, camera_signature

            self._watch = UsbWatcher(
                serial_fn=lambda: ((),),
                camera_fn=camera_signature,
                on_camera=self._watch_camera,
            )
            self._watch.start()
            logger.info("作业相机 USB 监视已开启（网页进程）")
        except Exception:
            logger.warning("作业相机 USB 监视启动失败，启动时识别仍可用", exc_info=True)
            self._watch = None

    def _stop_camera_watch(self) -> None:
        watch = self._watch
        if watch is not None:
            watch.stop(timeout=4.0)
            self._watch = None

    def _watch_camera(self, attached: bool) -> None:
        if self._retiring:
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

    def stop(self) -> None:
        with self._lock:
            self._retiring = True
            self._shutdown.set()
        with self._lifecycle:
            # 先关运动连接，慢相机探测不能延长网页指令的存活期。
            try:
                self.motion.close()
            finally:
                self._shutdown_camera()

    def _shutdown_camera(self):
        if hasattr(self.camera, "request_stop"):
            self.camera.request_stop()
        try:
            self._stop_camera_watch()
        finally:
            boot = self._camera_boot
            if boot is not None and boot.is_alive():
                boot.join(timeout=4.0)
                if boot.is_alive():
                    raise RuntimeError("相机启动线程未退出，保留引用")
            self._camera_boot = None
            self.camera.stop()

    def begin_retirement(self) -> bool:
        with self._lock:
            if self.clients:
                return False
            self._retiring = True
            return True

    def add_client(self, cid: str) -> None:
        with self._lock:
            if self._retiring:
                raise RuntimeError("网页服务正在退出")
            self.clients.add(cid)
        self.motion.send({"t": "add", "cid": cid})

    def drop_client(self, cid: str) -> None:
        with self._lock:
            self.clients.discard(cid)
        self.motion.send({"t": "drop", "cid": cid})

    def _current_session(self):
        return (self.motion.latest().get("connection") or {}).get("session")

    def on_command(self, cid: str, msg: dict) -> dict | None:
        if needs_session(msg) and not emergency_message(msg):
            if not self.motion.supports_control():
                return rejected(msg, PROTOCOL_ERROR)
        packet = {"control_protocol": CONTROL_PROTOCOL, **msg, "cid": cid}
        # 笛卡尔绝对目标需要逐次应答以限制网页在途请求数。
        streaming = msg.get("t") in ("touch", "park") or (is_stream(msg) and msg.get("t") != "cart_go")
        if msg.get("t") in ("cart", "arm", "teach", "cart_go"):
            _mark_teleop(self)
        if streaming:
            with self._lock:
                if cid not in self.clients:
                    return rejected(msg, "控制客户端未注册或已断开")
            if not msg.get("session") or self.motion.send(packet) is False:
                return rejected(msg, "跟随请求未发送，请核对连接和会话")
            return None
        return self.motion.call(packet, timeout_s=25.0)

    def on_estop(self, reason: str = "operator") -> None:
        response = self.motion.emergency_stop(reason)
        if not response.get("ok"):
            raise RuntimeError(response.get("error") or "急停受理未知")

    def note_rtt_ms(self, ms: float) -> None:
        self._rtt = float(ms)
        self.motion.send({"t": "rtt", "ms": ms})

    def snapshot(self) -> dict:
        return self._decorate(self.motion.latest())

    def wait_snap(self, last_seq: int, timeout_s: float = 0.25, decorate: bool = True) -> tuple[int, dict]:
        seq, data = self.motion.wait_snap(last_seq, timeout_s)
        if decorate:
            return seq, self._decorate(data)
        return seq, data

    def _decorate(self, data: dict) -> dict:
        if not data:
            data = {}
        else:
            data = dict(data)
        cam = self.camera.poll()
        data["camera"] = {
            "online": list(cam.online),
            "fps": [round(x, 1) for x in cam.fps],
            "roles": list(cam.roles),
            "backend": cam.backend,
            "device": cam.device,
            "reason": cam.reason,
        }
        with self._lock:
            n = len(self.clients)
            data["clients"] = n
            if self._rtt is not None:
                data["rtt_ms"] = round(self._rtt, 2)
        return data

    def teleop_hot(self) -> bool:
        return _teleop_hot(self)


def _setup_logging() -> None:
    logging.basicConfig(
        level=logging.INFO,
        format="%(asctime)s %(levelname)s %(name)s %(message)s",
        datefmt="%H:%M:%S",
    )


def wait_port_closed(port: int, timeout_s: float = 3.0, *, host="127.0.0.1", http=False) -> bool:
    deadline = time.monotonic() + max(0.05, float(timeout_s))
    while time.monotonic() < deadline:
        if not port_open(port, host, http=http):
            return True
        time.sleep(0.05)
    return not port_open(port, host, http=http)


def wait_port(host: str, port: int, timeout_s: float, proc: subprocess.Popen | None = None) -> bool:
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        if proc is not None and proc.poll() is not None:
            return False
        if port_open(port, host):
            return True
        time.sleep(0.1)
    return False


def motion_argv(cfg: StationConfig, config_path: Path | None) -> list[str]:
    """Child must get ``--arm``: yaml stays ``mock``, parent override would otherwise be lost."""
    cmd = [sys.executable, "-m", "robot_station.service", "--motion-only", "--no-browser"]
    if config_path is not None:
        cmd += ["--config", str(config_path)]
    kind = (cfg.arm or "mock").strip().lower() or "mock"
    cmd += ["--arm", kind, "--expected-motion-config", cfg.motion_hash()]
    if cfg.arm_allow_motion:
        cmd.append("--allow-motion")
    if getattr(cfg, "arm_watch", False):
        cmd.append("--arm-watch")
    if getattr(cfg, "camera_watch", False):
        cmd.append("--camera-watch")
    return cmd


def spawn_motion(cfg: StationConfig, config_path: Path | None) -> subprocess.Popen:
    cmd = motion_argv(cfg, config_path)
    from robot_station.portable import bundle_child_options, child_env

    env = child_env(ROOT)
    logger.info("拉起运动进程 arm=%s", cfg.arm)
    return subprocess.Popen(cmd, cwd=str(ROOT), env=env, **bundle_child_options())


def _release_motion_child(proc: subprocess.Popen | None, port: int) -> None:
    if proc is None or proc.poll() is not None:
        return
    # 已连接的真机可能仍需控制拍。网页离开不能异步终止它。
    if not request_exit("motion", port, expected_pid=proc.pid):
        logger.warning("运动进程 %s 未确认空闲或身份，保留进程", proc.pid)
        return
    try:
        proc.wait(timeout=4.0)
    except subprocess.TimeoutExpired:
        logger.warning("运动进程 %s 仍在释放资源，保留进程", proc.pid)


def _maybe_open_browser(cfg: StationConfig, url: str, status: RuntimeStatus) -> None:
    if not should_open_browser(cfg, status):
        return
    from robot_station.web.server import _open_browser

    _open_browser(url, wait=True)


def _replace_old(cfg: StationConfig, *, motion: bool = True, web: bool = True) -> bool:
    """请求同一用户的空闲实例自行退出。不能按监听端口终止未知进程。"""
    if motion and port_open(cfg.motion_port, cfg.motion_host):
        if not request_exit("motion", cfg.motion_port) or not wait_port_closed(cfg.motion_port, host=cfg.motion_host):
            logger.error("无法确认运动进程空闲。请先核对设备、断开真机并关闭控制窗口")
            return False
    if web and port_open(cfg.http_port, cfg.listen_host, http=True):
        if not request_exit("web", cfg.http_port) or not wait_port_closed(cfg.http_port, host=cfg.listen_host, http=True):
            logger.error("网页端口仍被占用或存在活动窗口，已取消替换")
            return False
    if motion and not wait_lock_free(MOTION_LOCK, 5.0):
        logger.error("运动锁尚未释放，已取消启动")
        return False
    return True


def _serve_http_loop(front: Station | WebFront, cfg: StationConfig, stop: threading.Event) -> int:
    """Rebind 9400 if the web loop dies. Never touch the motion process here."""
    from robot_station.web.server import serve_http

    while not stop.is_set():
        try:
            serve_http(front, cfg, stop)
            return 0
        except OSError as exc:
            if exc.errno == errno.EADDRINUSE:
                logger.error(
                    "端口 %s 已被占用。若站控已在跑，直接打开网页即可；确认没人用再：python run_station.py --replace",
                    cfg.http_port,
                )
                return 1
            logger.exception("网页端口异常，稍后重绑（运动进程不动）")
        except Exception:
            logger.exception("网页服务异常，稍后重绑（运动进程不动）")
        if stop.wait(0.6):
            return 0
    return 0


def main(argv: list[str] | None = None) -> int:
    from robot_station.portable import apply_bundled_runtime

    apply_bundled_runtime()
    _setup_logging()
    parser = argparse.ArgumentParser(description=APP_TITLE)
    parser.add_argument("--config", type=Path, default=None)
    parser.add_argument("--expected-motion-config", help=argparse.SUPPRESS)
    parser.add_argument("--host", default=None)
    parser.add_argument("--port", type=int, default=None)
    parser.add_argument(
        "--replace",
        action="store_true",
        default=False,
        help="请求已断开设备且无活动窗口的旧站控自行退出，不强制终止进程",
    )
    parser.add_argument("--stop-idle", action="store_true", help="只请求已空闲的站控自行退出，不启动新进程")
    parser.add_argument("--no-replace", action="store_false", dest="replace")
    parser.add_argument("--no-browser", action="store_true", help="不要自动打开本机浏览器")
    parser.add_argument(
        "--service",
        action="store_true",
        help="无界面：不弹浏览器；若站控已在别的进程里跑则失败退出（不要 attach）",
    )
    parser.add_argument("--motion-only", action="store_true", help="只跑运动进程（内部用）")
    parser.add_argument("--web-only", action="store_true", help="只跑网页（运动进程须已在）")
    parser.add_argument("--in-process", action="store_true", help="单进程（调试）；真车不要用")
    parser.add_argument(
        "--arm",
        choices=["mock", "sim", "fafu", "auto"],
        default=None,
        help="覆盖配置里的 arm（sim=进程内假控制器，不开串口）",
    )
    parser.add_argument(
        "--allow-motion",
        action="store_true",
        help="允许真臂下发运动（仍须 STATION_ALLOW_LIVE_ARM=1 才能开串口）",
    )
    parser.add_argument(
        "--camera",
        choices=["mock", "auto", "live", "usb", "realsense"],
        default=None,
        help="覆盖配置里的 camera（auto=识别 RealSense 作业相机，跳过笔记本内置摄像头）",
    )
    parser.add_argument(
        "--arm-watch",
        action="store_true",
        help="USB 热插拔：记录机械臂设备变化，不自动连接或切换目标",
    )
    parser.add_argument(
        "--camera-watch",
        action="store_true",
        help="USB 热插拔：作业相机插上/拔掉时自动重认相机",
    )
    args = parser.parse_args(argv)
    try:
        cfg = load_config(args.config).for_launch(
            host=args.host, port=args.port, arm=args.arm, camera=args.camera,
            allow_motion=args.allow_motion, arm_watch=args.arm_watch, camera_watch=args.camera_watch,
        )
        from robot_station.serial_guard import apply_live_arm_policy

        cfg.arm = apply_live_arm_policy(cfg.arm)
        if args.expected_motion_config is not None and args.expected_motion_config != cfg.motion_hash():
            raise ValueError("启动期间运动配置或串口权限已变化，请核对后重新启动")
    except (ValueError, OSError) as exc:
        logger.error("启动配置错误 %s", exc)
        return 1
    if args.stop_idle:
        if args.replace or args.service or args.motion_only or args.web_only or args.in_process:
            logger.error("--stop-idle 不能与启动或替换选项合用")
            return 1
        return 0 if _replace_old(cfg) else 1
    if args.service:
        args.no_browser = True
    if args.no_browser:
        cfg.open_browser = False
    if os.environ.get("STATION_NO_BROWSER"):
        cfg.open_browser = False

    stop = threading.Event()

    def _quit(*_args: object) -> None:
        stop.set()

    signal.signal(signal.SIGINT, _quit)
    signal.signal(signal.SIGTERM, _quit)

    status = inspect_runtime(cfg)
    if (
        status.lock_held
        and not status.http_up
        and not status.motion_up
        and not args.replace
        and not args.motion_only
    ):
        logger.info("检测到站控可能正在启动，等它起来而不另开一份…")
        deadline = time.monotonic() + 4.0
        while time.monotonic() < deadline:
            time.sleep(0.1)
            status = inspect_runtime(cfg)
            if status.http_up and status.motion_up:
                break
    plan = plan_startup(
        status,
        replace=args.replace,
        web_only=args.web_only,
        motion_only=args.motion_only,
        in_process=args.in_process,
    )
    logger.info("%s", plan.reason)

    if plan.action == "refuse":
        logger.error("%s", plan.reason)
        if status.http_up:
            logger.info("本机地址 %s", cfg.local_url)
        return 1

    if plan.action == "attach":
        if args.service:
            logger.error(
                "站控已在别的进程里跑。无界面模式不会 attach。"
                "请先关掉已有窗口，或去掉 --service 直接打开已有页面。"
            )
            return 1
        logger.info("站控已经运行，本机地址 %s", cfg.local_url)
        _maybe_open_browser(cfg, cfg.local_url, status)
        return 0

    if plan.action == "replace_then_start":
        if not _replace_old(cfg, web=not args.motion_only):
            return 1
        status = inspect_runtime(cfg)
    elif plan.action == "replace_web_then_start":
        if not _replace_old(cfg, motion=False):
            return 1
        status = inspect_runtime(cfg)

    if args.motion_only:
        cfg.open_browser = False
        try:
            run_motion_process(cfg, stop)
        except RuntimeError as exc:
            logger.error("%s", exc)
            return 1
        return 0

    want_web_only = args.web_only or plan.action in ("web_only", "replace_web_then_start")
    if want_web_only and not args.in_process:
        args.web_only = True

    if not should_open_browser(cfg, status):
        cfg.open_browser = False

    motion_proc: subprocess.Popen | None = None
    if args.in_process:
        front: Station | WebFront = Station(cfg)
    else:
        if not args.web_only:
            motion_proc = spawn_motion(cfg, args.config)
            if not wait_port(cfg.motion_host, cfg.motion_port, 20.0, motion_proc):
                if motion_proc.poll() is not None:
                    logger.error("运动进程启动失败，退出码 %s。看上面的日志。", motion_proc.returncode)
                else:
                    logger.error("运动进程没有在 %s:%s 听起来", cfg.motion_host, cfg.motion_port)
                _release_motion_child(motion_proc, cfg.motion_port)
                return 1
        expected = args.expected_motion_config if args.web_only else cfg.motion_hash()
        front = WebFront(cfg, expected_motion_config=expected)

    motion_lock = ExclusiveLock(MOTION_LOCK) if args.in_process else nullcontext()
    lease = ServiceLease("web", cfg.http_port, stop, front.begin_retirement)
    try:
        with motion_lock:
            try:
                front.start()
                with lease:
                    return _serve_http_loop(front, cfg, stop)
            finally:
                front.stop()
    except (OSError, RuntimeError):
        logger.exception("站控启动或退出失败")
        return 1
    finally:
        # 单独替换网页时，新网页仍要接入这个运动进程。
        if not lease.accepted:
            _release_motion_child(motion_proc, cfg.motion_port)


if __name__ == "__main__":
    sys.exit(main())
