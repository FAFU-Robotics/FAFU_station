"""力矩控制线程。每次交接使用独立的撤销事件、启动结果、反馈和滤波器。"""
from __future__ import annotations

import logging
import math
import threading
from dataclasses import dataclass
from typing import Callable

from robot_station.adapters.fafu_dyn import (
    TAU_LIMIT_NM, TEACH_RATE_HZ, ImpedanceControl, apply_vel_damping, clip_tau,
    compensation_torque, startup_damping_kd,
)
from robot_station.control_clock import now
from robot_station.control_data import six
from robot_station.control_session import Revoked, Ticket, WriteAccess, writer_problem
from robot_station.feedback import MAX_AGE_MS, MIT, POSITION, MotorSample, native_feedback
from robot_station.grav_urdf import ModelBinding

log = logging.getLogger("station.arm.torque")
FLOAT_MODES = frozenset({"Gravity", "Gra+Fri", "Impedance"})


def require_mit_backend(robot):
    """逐轴力矩帧仍使用位置模式，不能用于本站要求 MIT 的连续补偿。"""
    if native_feedback(robot):
        mode = getattr(robot, "compensation_mode", None)
        if type(mode) is not int or mode != MIT:
            raise ValueError("SDK 未提供可核验的 MIT 组发送能力")


@dataclass(frozen=True, slots=True)
class TorqueJob:
    mode: str
    access: WriteAccess
    ticket: Ticket
    binding: ModelBinding
    sdk_dynamics: bool
    entry_modes: tuple[int, ...]
    samples: Callable[[object], dict[int, MotorSample]]
    encode: Callable[[list[float], object], list[float]]
    publish_modes: Callable[[dict], None]

    @property
    def device(self):
        return self.ticket.device

    def feedback(self, *, entered):
        """采样和最后写入边界分别调用。所有速度统一为 rad/s。"""
        robot = self.device
        self.access.check(robot, self.ticket)
        conflict = writer_problem(robot, servo_owned=False)
        if conflict:
            raise RuntimeError(conflict)
        if native_feedback(robot):
            require_mit_backend(robot)
            if robot.model_sha256 != self.binding.model.sha256:
                raise ValueError("SDK 当前模型与站控不一致")
            q, v = robot.joint_feedback((MIT,) if entered else self.entry_modes)
        else:
            samples = self.samples(robot)
            q, v = [], []
            at = now()
            for mid in range(1, 7):
                state = samples[mid]
                error = state.problem(at, (POSITION, MIT))
                if error:
                    raise RuntimeError(f"J{mid} {error}")
                q.append(math.radians(state.degrees))
                v.append(math.radians(state.deg_s))
        q, v = six(q), six(v, "六轴速度 rad/s")
        if max(map(abs, v)) > 4.0:
            raise RuntimeError("关节速度超过 4 rad/s")
        return q, v

    def write(self, values, damping, *, first):
        robot = self.device
        self.access.check(robot, self.ticket)
        try:
            if robot.apply_compensation_torque(values, damping_kd=damping) is False:
                raise RuntimeError("驱动拒绝力矩写入")
            self.access.check(robot, self.ticket)
        finally:
            # 即使 SDK 抛异常也要保留失败轴。撤销后不得覆盖急停结果。
            if first and native_feedback(robot):
                with self.access.commit(robot):
                    rows = dict(robot.mode_results)
                    self.publish_modes(rows)
        if first and native_feedback(robot):
            if set(rows) != set(range(1, 7)) or any(
                row.get("target") != MIT or row.get("measured") != MIT or row.get("status") != "confirmed"
                for row in rows.values()
            ):
                raise RuntimeError("首帧 MIT 逐轴模式未确认")
            # 状态记录和当前反馈都要核验，避免复用上次会话记录。
            self.feedback(entered=True)

    def run(self, session: TorqueSession):
        model = self.binding.model
        if self.binding.error or model is None:
            raise ValueError(self.binding.error or "模型未加载")
        if self.mode not in FLOAT_MODES:
            raise ValueError("未指定有效力矩模式")
        robot = self.device
        configured = robot.torque_limits if native_feedback(robot) else getattr(robot, "_dyn_tau_limit", TAU_LIMIT_NM)
        limits = [min(x, y) for x, y in zip(six(configured, "关节力矩限制"), TAU_LIMIT_NM)]
        clip_tau([0.0]*6, limits)
        impedance = self.mode == "Impedance"
        friction = self.mode != "Gravity"
        period = 1.0 / (200.0 if impedance else TEACH_RATE_HZ)
        t0 = last = now()
        control = None
        while not session.stop.is_set():
            tick = now()
            q, v = self.feedback(entered=session.verified)
            if self.sdk_dynamics:
                tau = six(robot.compute_compensation_torque(q, v, friction=friction), "SDK 力矩")
            else:
                tau = compensation_torque(q, v, friction=friction, tau_limit=limits,
                                          masses=model.masses, coms=model.coms, joints=model.joints)
            damping = 0.
            if impedance:
                if control is None:
                    control = ImpedanceControl(q, period)
                tau = control.step(q, v, tau, tick-last, limits)
            else:
                damping = startup_damping_kd(tick-t0, max(map(abs, v)))
                tau = clip_tau(apply_vel_damping(tau, v, damping), limits)
            last = tick
            if session.stop.is_set():
                return
            self.feedback(entered=session.verified)
            values = self.encode(tau, robot)
            if (now()-tick)*1000 > MAX_AGE_MS:
                raise RuntimeError("本次力矩计算超过反馈时限")
            if session.stop.is_set():
                return
            self.write(values, damping, first=not session.verified)
            if not session.verified:
                session.confirm()
            session.stop.wait(max(0., period-(now()-tick)))


class TorqueSession:
    """启动完成通知包括失败，只有 confirm 能把首帧标为已验证。"""

    def __init__(self):
        self.stop = threading.Event()
        self._settled = threading.Event()
        self.verified = False
        self.error = ""
        self.thread: threading.Thread | None = None

    @property
    def active(self):
        return self.thread is not None and self.thread.is_alive()

    @property
    def ready(self):
        return self.verified and self.active and not self.stop.is_set() and not self.error

    def confirm(self):
        self.verified = True
        self._settled.set()

    def start(self, job: TorqueJob):
        if self.thread is not None or self.stop.is_set():
            raise RuntimeError("力矩会话不能重复使用")
        name = "fafu-impedance" if job.mode == "Impedance" else "fafu-gravity"
        self.thread = threading.Thread(target=self._run, args=(job,), name=name, daemon=True)
        try:
            self.thread.start()
        except RuntimeError as exc:
            self.error = str(exc) or "无法启动写线程"
            self._settled.set()

    def _run(self, job):
        try:
            with job.access.use(job.device, job.ticket):
                if not self.stop.is_set():
                    job.run(self)
        except Revoked as exc:
            self.error = str(exc)
        except Exception as exc:
            self.error = str(exc) or type(exc).__name__
            log.error("力矩线程退出 %s", self.error)
        finally:
            self._settled.set()

    def startup_error(self, timeout=.5):
        settled = self._settled.wait(timeout)
        if not settled:
            return "首帧写入超时"
        if not self.ready:
            return self.error or "力矩启动未完成或已取消"
        return None

    def shutdown(self, *, join=True, timeout=2.5):
        self.stop.set()
        if self.active:
            if not join:
                return True
            if self.thread is threading.current_thread():
                return False
            self.thread.join(timeout=timeout)
            if self.active:
                log.error("力矩线程未能在超时内退出，保留撤销信号和线程引用")
                return False
        self.thread = None
        return True
