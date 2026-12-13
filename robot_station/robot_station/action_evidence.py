"""动作完成判据。只累计同一设备、指令发送之后的新实测采样。"""
from __future__ import annotations

from dataclasses import dataclass, field
import threading
import uuid

from robot_station.control_data import six
from robot_station.feedback import (
    GRIP_TOL_DEG, JOINT_TOL_DEG, MAX_AGE_MS, STABLE_S, STILL_DEG_S, MotorSample,
)

CONTACT_TIME_S = 0.30
CONTACT_TRAVEL_DEG = 0.008 * 360
CONTACT_EFFORT_FRACTION = 0.80
GRIP_TIMEOUT_S = 15.0
ARRIVAL_TIMEOUT_S = 2.0


@dataclass
class StableWindow:
    interval: float = STABLE_S
    since: float | None = None
    last: tuple[MotorSample, ...] = ()
    last_time: float | None = None
    count: int = 0

    def reset(self):
        self.since = self.last_time = None
        self.last = ()
        self.count = 0

    def update(self, samples, now, valid, *, after, fields=(1, 2)):
        samples = tuple(samples)
        if not samples or not valid or any(s.problem(now) for s in samples):
            self.reset()
            return False
        if self.last:
            for before, current in zip(self.last, samples, strict=True):
                if (before.motor_id != current.motor_id or before.source != current.source
                        or any(current.seq[i] < before.seq[i] for i in fields)):
                    raise ValueError("动作反馈的来源或序号变化")
            if not all(s.newer(p, fields) for s, p in zip(samples, self.last)):
                return False
        # 稳定时间只按最早的相关字段样本推进，轮询同一个缓存不会增加时长。
        t = min(s.observed_s - max(s.ages_ms[i] for i in fields)/1000 for s in samples)
        if t < after:
            self.reset()
            return False
        if self.last_time is not None and t - self.last_time > MAX_AGE_MS/1000:
            self.reset()
        if self.last_time is not None and t <= self.last_time:
            return False
        self.last_time = t
        self.last = samples
        self.count += 1
        if self.since is None:
            # 还须覆盖最晚进入容差的轴。不同轴未同时稳定不能算作整臂稳定。
            self.since = max(s.observed_s - min(s.ages_ms[i] for i in fields)/1000 for s in samples)
        return self.count >= 2 and t - self.since >= self.interval - 1e-9


def at_pose(samples, goal_deg):
    for mid, goal in enumerate(six(goal_deg), 1):
        sample = samples.get(mid)
        if (sample is None or sample.motor_id != mid or sample.reason or sample.fault or sample.limit_error
                or not abs(sample.degrees - goal) <= JOINT_TOL_DEG + 1e-9
                or not abs(sample.deg_s) <= STILL_DEG_S):
            return False
    return True


def joint_arrival(window, samples, goal_deg, now, after):
    valid = at_pose(samples, goal_deg)
    return window.update([samples.get(i) for i in range(1, 7)], now, valid, after=after)


def interruption_problem(before, after, *, pause, gripper):
    """运动锁内还没有下一拍，只有此次受理的停止可以等待后续实测确认。"""
    if (after.get("status") != "stopping" or not after.get("id")
            or after.get("pause") is not pause or (gripper and not after.get("need_gripper"))):
        return "停止未确认，未取得本次中断回执"
    # 正在暂停时可直接要求停止。它沿用已经开始的停车过程，撤销保留的回放。
    if after["id"] == before.get("id") and (before.get("status") != "stopping" or pause):
        return "停止未确认，中断编号已使用"
    return ""


@dataclass(frozen=True, slots=True)
class SubmissionMark:
    """本次调用前，同一提交线程在两个动作通道上最后取得的编号。"""

    joint_id: str | None
    grip_id: int | None


class ActionOrigin(threading.local):
    """旧事件仍需用于诊断。只有调用期间由本线程新建、未被取代的事件能生成本次回执。"""

    identifier: str | int | None = None

    def require_new(self, current, previous, channel):
        if not current or current == previous or current != self.identifier:
            raise ValueError(f"未获得本次{channel}动作编号")


class JointAction:
    """一次关节路径的回执。保持帧不能刷新末帧发送时间或延长到位期限。"""

    def __init__(self):
        self.event = {}
        self.origin = ActionOrigin()
        self.window = StableWindow()

    @property
    def active(self):
        return self.event.get("status") in ("queued", "moving", "confirming")

    @property
    def confirming(self):
        return self.event.get("status") == "confirming"

    def begin(self, goal, now):
        self.event = {"id": uuid.uuid4().hex, "target_deg": six(goal), "status": "queued", "requested_at": now}
        self.origin.identifier = self.event["id"]
        self.window.reset()

    def sent(self, serial, now, final):
        if self.event.get("status") == "queued":
            self.event.update(status="moving", first_serial=serial, first_at=now)
        if final and self.event.get("status") == "moving":
            self.event.update(status="confirming", serial=serial, sent_at=now)

    def observe(self, samples, now):
        if not self.confirming:
            return
        event = self.event
        if now - event["sent_at"] > ARRIVAL_TIMEOUT_S:
            raise ValueError("关节到位超时，末帧目标未获实测确认")
        if joint_arrival(self.window, samples, event["target_deg"], now, event["sent_at"]):
            event.update(status="confirmed", confirmed_at=now, confirmed_seq=[list(s.seq) for s in self.window.last])

    def end(self, reason, *, failed=False):
        if self.active:
            self.event.update(status="failed" if failed else "interrupted", reason=reason)
            self.window.reset()


@dataclass
class GripMonitor:
    command_id: int
    baseline: MotorSample
    sent_at: float
    endpoint: StableWindow = field(default_factory=StableWindow)
    contact: StableWindow = field(default_factory=lambda: StableWindow(CONTACT_TIME_S))

    def observe(self, action, sample: MotorSample, now: float) -> dict:
        if action["id"] != self.command_id or sample.source != self.baseline.source:
            raise ValueError("夹爪操作或连接已变化")
        reason = sample.problem(now)
        if reason:
            return {"status": "unknown", "reason": "夹爪 M7 " + reason}
        if now - self.sent_at > GRIP_TIMEOUT_S:
            return {"status": "failed", "result": "timeout", "reason": "夹爪动作超时"}
        fields = (1, 2, 3)
        if not sample.newer(self.baseline, fields):
            return {}
        target, effort = action["target_deg"], action["effort"]
        reached = abs(sample.degrees - target) <= GRIP_TOL_DEG
        still = abs(sample.deg_s) <= STILL_DEG_S
        if self.endpoint.update((sample,), now, reached and still, after=self.sent_at, fields=fields):
            return self._result(sample, now, "at_angle")
        threshold = effort * CONTACT_EFFORT_FRACTION
        loaded = abs(sample.torque) >= threshold
        if self.contact.update((sample,), now, still and loaded and not reached,
                               after=self.sent_at, fields=fields):
            if abs(self.baseline.torque) >= threshold:
                return {"status": "failed", "result": "preloaded", "reason": "夹爪起始已有载荷，无法确认本次接触"}
            if (action["kind"] == "close" and self.baseline.degrees - sample.degrees >= CONTACT_TRAVEL_DEG
                    and sample.degrees > target):
                return self._result(sample, now, "contact")
            return {"status": "failed", "result": "stalled", "reason": "夹爪卡滞或无有效闭合行程"}
        return {}

    @staticmethod
    def _result(sample, now, result):
        return {"status": "confirmed", "result": result, "confirmed_at": now,
                "actual_deg": sample.degrees, "actual_torque": sample.torque,
                "confirmed_seq": list(sample.seq)}


@dataclass(frozen=True)
class GripRequest:
    command_id: int
    kind: str
    target_deg: float
    effort: int
    requested_at: float


class GripAction:
    """一次夹爪请求只有一个编号。撤销队列和取消在途动作分开取证。"""

    def __init__(self):
        self._lock = threading.Lock()
        self.origin = ActionOrigin()
        self._serial = 0
        self._request: GripRequest | None = None
        self._event = {}
        self._monitor: GripMonitor | None = None
        self._inflight: int | None = None
        self._cancelling = False

    def reset(self):
        """只在重新连接或复核制动成功后使用，不复用旧编号。"""
        with self._lock:
            self._request = self._monitor = self._inflight = None
            self._event = {}

    @property
    def serial(self):
        return self._serial

    @property
    def inflight(self):
        return self._inflight is not None

    @property
    def monitoring(self):
        return self._monitor is not None

    @property
    def pending(self):
        with self._lock:
            return self._request if self._event.get("status") == "queued" else None

    def snapshot(self):
        with self._lock:
            return {k: list(v) if isinstance(v, list) else v for k, v in self._event.items()}

    def queue(self, kind, target, effort, now):
        with self._lock:
            if self._cancelling or self._event.get("status") == "sending":
                raise ValueError("夹爪正在发送或取消，请等待本次调用返回")
            self._serial += 1
            self._monitor = None
            self._request = GripRequest(self._serial, kind, target, effort, now)
            self._event = {"id": self._serial, "target_deg": target, "kind": kind, "effort": effort,
                           "status": "queued", "requested_at": now}
            self.origin.identifier = self._serial
            return self._serial

    def dispatch(self, request):
        with self._lock:
            if self._request is not request or self._event.get("status") != "queued" or self._cancelling:
                return False
            # 进入 SDK 之后，异常或短写都不能证明设备没有收到目标。
            self._inflight = request.command_id
            self._event["status"] = "sending"
            return True

    def sent(self, request, baseline, now):
        with self._lock:
            if self._request is not request or self._event.get("status") != "sending":
                return False
            self._monitor = GripMonitor(request.command_id, baseline, now)
            self._event.update(status="sent", sent_at=now, initial_deg=baseline.degrees,
                               initial_torque=baseline.torque, initial_seq=list(baseline.seq), source=baseline.source)
            return True

    def failed(self, request, reason):
        with self._lock:
            if self._request is request and self._event.get("status") in ("queued", "sending"):
                self._event.update(status="failed", reason=reason)

    def observe(self, sample, now, *, simulated):
        with self._lock:
            if self._monitor is None:
                return
            outcome = self._monitor.observe(self._event, sample, now)
            if not outcome:
                return
            self._event.update(outcome)
            self._monitor = None
            if outcome["status"] != "confirmed":
                raise ValueError(outcome["reason"])
            # 实物接触后设备仍可能追踪原闭合目标。
            if simulated or outcome["result"] != "contact":
                self._inflight = None

    def revoke(self, reason="已撤销未下发指令"):
        with self._lock:
            self._monitor = None
            if self._event.get("status") == "queued":
                self._event.update(status="cancelled", reason=reason)
            elif self._event.get("status") in ("sending", "sent"):
                self._event.update(status="unknown", reason="夹爪动作中断，停止结果未知")

    def cancel(self, cancel_device):
        """返回取消状态和错误。设备调用不占用状态锁，急停可立即使回执失效。"""
        with self._lock:
            self._monitor = None
            event = self._event
            queued = event.get("status") == "queued"
            if queued:
                event.update(status="cancelled", reason="夹爪指令尚未发送")
            if not self.inflight:
                return ("cancelled" if queued else "idle"), ""
            if self._cancelling or event.get("status") == "sending":
                return self._unknown("夹爪发送或取消尚未返回")
            if cancel_device is None:
                return self._unknown("当前设备缺少已验证的夹爪取消能力")
            self._cancelling = True
        try:
            try:
                error = "" if cancel_device() is True else "设备拒绝取消夹爪目标"
            except Exception as exc:
                error = f"取消夹爪目标失败 {exc}"
            with self._lock:
                if error:
                    return self._unknown(error)
                event.update(cancel_id=self._inflight, cancel_status="cancelled")
                self._inflight = None
                if event.get("status") == "sent":
                    event.update(status="cancelled", reason="已撤销夹爪在途目标")
                return "cancelled", ""
        finally:
            with self._lock:
                self._cancelling = False

    def _unknown(self, error):
        # 仅写撤销结果，保留原始写入失败、接触、卡滞和未发送目标的证据。
        if self._event.get("status") in ("sending", "sent"):
            self._event.update(status="unknown", reason=error)
        self._event.update(cancel_id=self._inflight, cancel_status="unknown", cancel_error=error)
        return "unknown", error
