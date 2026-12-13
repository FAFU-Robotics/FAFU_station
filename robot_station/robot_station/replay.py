"""回放进度只在真实发送和确认后交接。准备轨迹与本次运行的游标分开。"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

from robot_station.action_evidence import ARRIVAL_TIMEOUT_S, GRIP_TIMEOUT_S, StableWindow, joint_arrival
from robot_station.feedback import GRIP_TOL_DEG, STILL_DEG_S
from robot_station.trajectory_data import GRIPPER_MOTION_TOL_DEG
from robot_station.trajectory_playback import PreparedTrajectory

REPLAY_SETTLE_S = 0.25


@dataclass
class Replay:
    path: PreparedTrajectory
    operation: str
    rate: float
    approach_speed: float
    deadline: float
    phase: str = "approach"
    cursor: float = 0.0
    paused_at: float | None = None
    started: float | None = None
    after: float | None = None
    event: int = 0
    grip_id: int | None = None
    grip_goal: float | None = None
    verified_grip: int | None = None
    _window: StableWindow = field(default_factory=StableWindow)
    _last_play: float = 0
    _playing_time: float = 0

    def snapshot(self, status="running", reason=""):
        return {"id": self.operation, "file": self.path.name, "sha256": self.path.sha256,
                "channel": self.path.channel.kind, "rate": self.rate, "cursor": self.cursor,
                "approach_speed": self.approach_speed, "duration": self.path.duration,
                "phase": self.phase, "event": self.event, "gripper_id": self.grip_id,
                "verified_grip": self.verified_grip, "status": status, "reason": reason,
                "play_seconds": self._playing_time, "duplicates": self.path.duplicates}

    def _transition(self, phase, now, duration):
        self.phase = phase
        self._window = StableWindow(REPLAY_SETTLE_S if phase == "settling" else 0.05)
        self.deadline = now + duration
        self.after = None

    def sent(self, now, *, approaching):
        if self.paused_at is not None:
            return
        if self.phase == "approach" and not approaching:
            self._transition("settling", now, ARRIVAL_TIMEOUT_S)
        if self.after is None:
            self.after = now

    def resume(self, now):
        if self.paused_at is None:
            raise ValueError("没有暂停的回放")
        self.deadline += now - self.paused_at
        self.paused_at = None
        self._window.reset()
        self._last_play = now
        self.after = None

    def _play(self, now):
        self._last_play = now
        self.phase = "playing"
        self.deadline = now + self.path.duration/self.rate * 1.25 + ARRIVAL_TIMEOUT_S - self._playing_time

    def advance(self, now, dt, samples, action, queue_grip):
        """返回本拍要发的六轴目标。暂停期间不推进，终点要在发送之后重新取证。"""
        if self.paused_at is not None:
            return None
        for mid in range(1, 8 if self.path.channel.active else 7):
            reason = samples[mid].problem(now)
            if reason:
                raise ValueError(f"回放 M{mid} {reason}")
        if now > self.deadline:
            raise ValueError(f"回放 {self.phase} 超时，未确认到位")
        if self.phase == "approach":
            return None
        if self.phase in ("settling", "confirming"):
            q, _ = self.path.sample(self.cursor)
            if self.after is None:
                return q
            if self.phase == "confirming" and self.path.channel.active:
                self._require_grip(samples[7], action)
            if not joint_arrival(self._window, samples, list(map(math.degrees, q)), now, self.after):
                return q
            if self.phase == "confirming":
                self.phase = "completed"
                return None
            self.started = now
            self._play(now)
            dt = 0.0
        if self.phase == "wait_gripper":
            if not self._require_grip(samples[7], action):
                return None
            self.verified_grip = self.grip_id
            self.event += 1
            if self.cursor >= self.path.duration:
                self._transition("confirming", now, ARRIVAL_TIMEOUT_S)
            else:
                self._play(now)
            return None
        self._playing_time += now - self._last_play
        self._last_play = now
        end = self.path.stops[self.event] if self.path.channel.active else self.path.duration
        self.cursor = min(end, self.cursor + dt*self.rate)
        if end - self.cursor < 1e-10:
            self.cursor = end
        q, g = self.path.sample(self.cursor)
        if g is not None:
            target = math.degrees(g)
            if self.grip_goal is None or abs(self.grip_goal - target) > GRIPPER_MOTION_TOL_DEG:
                self.grip_id = queue_grip(target)
                self.grip_goal = target
            if self.cursor == end:
                self._transition("wait_gripper", now, GRIP_TIMEOUT_S)
        elif self.cursor == end:
            self._transition("confirming", now, ARRIVAL_TIMEOUT_S)
        return q

    def _require_grip(self, sample, action):
        if not self.grip_id or action.get("id") != self.grip_id:
            raise ValueError("轨迹夹爪动作已被替换")
        if action["status"] in ("queued", "sending", "sent"):
            if self.phase == "confirming":
                raise ValueError("终点夹爪尚未确认")
            return False
        if (action["status"] != "confirmed" or action.get("result") != "at_angle"
                or abs(sample.degrees - self.grip_goal) > GRIP_TOL_DEG
                or abs(sample.deg_s) > STILL_DEG_S or action.get("source") != sample.source):
            raise ValueError(action.get("reason") or "轨迹夹爪未保持到位")
        return True
