"""示教会话。先独占新文件，再切换模式。控制拍只取实测并投递带时间戳的帧。"""
from __future__ import annotations

import math
import queue
import threading
from pathlib import Path

from robot_station.control_data import checked_degrees
from robot_station.feedback import GRIP_TOL_DEG, POSITION, STILL_DEG_S
from robot_station.traj import TrajectoryWriter, make_traj_path, resolve_traj_path
from robot_station.trajectory_data import MAX_FRAMES, read_trajectory
from robot_station.trajectory_playback import PLAYBACK_DT

ENDPOINT_TOLERANCE_DEG = 0.25
QUEUE_LIMIT = 512


class Recording:
    """临时文件仅由后台写入。丢帧、采样无效和落盘异常均撤销整份新录制。"""

    def __init__(self, name, teach, mode, prior_mode, spec, has_gripper, *, append_from=None,
                 include_gripper=None, expected_sha256=None):
        if include_gripper is not None and not isinstance(include_gripper, bool):
            raise ValueError("是否录制夹爪必须为布尔值")
        self.prior_mode, self.spec = prior_mode, spec
        self.teach, self.mode = teach, mode
        self.with_grip = has_gripper if include_gripper is None else include_gripper
        self.joint_end = self.grip_end = None
        self.t0 = self.offset = 0.0
        prefix = continuation = None
        source = ""
        position_source = gripper_source = "measured"
        if append_from:
            data = read_trajectory(resolve_traj_path(append_from), limits=spec.limits)
            data.channel.require_resolved()
            if expected_sha256 is not None and data.sha256 != expected_sha256:
                raise ValueError("续录源文件已变化，请刷新预览")
            header = data.header or {}
            if header.get("model_sha256", spec.model.sha256) != spec.model.sha256:
                raise ValueError("续录源文件与当前模型不一致")
            if include_gripper is not None and include_gripper != data.channel.active:
                raise ValueError("续录不允许隐式增加或丢弃夹爪动作，请分段录制")
            self.with_grip = data.channel.active
            prefix = data.frames
            if len(prefix) >= MAX_FRAMES or prefix[-1]["t"] >= (MAX_FRAMES-1)*PLAYBACK_DT:
                raise ValueError("续录源文件已达长度上限")
            self.joint_end = list(map(math.degrees, prefix[-1]["pos"]))
            if self.with_grip:
                lo, hi = spec.gripper
                if math.degrees(data.channel.low) < lo-1e-9 or math.degrees(data.channel.high) > hi+1e-9:
                    raise ValueError("续录源文件夹爪超出限位")
                self.grip_end = math.degrees(prefix[-1]["gpos"])
                if data.channel.source != "measured":
                    gripper_source = "derived"
            else:
                # 旧的平坦通道不能因续录时实测开度不同而产生新的开合动作。
                for row in prefix:
                    row.pop("gpos", None)
                    row.pop("gvel", None)
            if header.get("position_source") != "measured":
                position_source = "derived"
            source = data.sha256
            continuation = {"frames": len(prefix), "channel": data.channel.kind,
                            "new_samples": "measured", "duplicates": data.duplicates}
            self.offset = prefix[-1]["t"] + PLAYBACK_DT
            name = name or Path(append_from).stem + "_续录"
        if self.with_grip and not has_gripper:
            raise ValueError("录制要求 M7 但未配置夹爪")
        self.path = make_traj_path(name)
        self.frames = queue.Queue(maxsize=QUEUE_LIMIT)
        self._guard = threading.Lock()
        self._end = threading.Event()
        self.thread = threading.Thread(target=self._save, name="station-record", daemon=True)
        self.error = ""
        self.previous = ()
        self.count = len(prefix or ())
        self.last = None
        self.writer = TrajectoryWriter(self.path, teach=teach, mode=mode, n=6, prefix=prefix,
                                       channel="required" if self.with_grip else "none",
                                       position_source=position_source, gripper_source=gripper_source,
                                       model_sha256=spec.model.sha256, source_sha256=source,
                                       continuation=continuation)

    @property
    def accepting(self):
        return not self._end.is_set()

    def validate(self, samples, now, modes, *, start=False):
        ids = range(1, 8 if self.with_grip else 7)
        group = tuple(samples[i] for i in ids)
        for mid, sample in zip(ids, group):
            problem = sample.problem(now, (POSITION,) if mid == 7 else modes)
            if problem:
                raise ValueError(f"录制 M{mid} {problem}")
        q = checked_degrees([s.degrees for s in group[:6]], self.spec.limits, "录制位置")
        if start and self.joint_end is not None:
            if (max(abs(a-b) for a, b in zip(self.joint_end, q)) > ENDPOINT_TOLERANCE_DEG
                    or any(abs(s.deg_s) > STILL_DEG_S for s in group[:6])):
                raise ValueError(f"请先稳定到达末点，关节偏差须在 {ENDPOINT_TOLERANCE_DEG:g}° 内")
            if self.with_grip and (abs(group[6].degrees-self.grip_end) > GRIP_TOL_DEG
                                   or abs(group[6].deg_s) > STILL_DEG_S):
                raise ValueError("请先确认夹爪到达轨迹末点角度")
        return group

    def begin(self, samples, now, modes):
        self.t0 = now-self.offset
        self.capture(samples, now, modes, start=True)
        self.thread.start()

    def simulated_interval(self, now):
        """仿真只能推进上次实测以来的时间。启动录制前和提前唤醒的时间不可计入。"""
        with self._guard:
            if self.last is None:
                return 0.
            return max(0., (now-self.t0)-self.last)

    def capture(self, samples, now, modes, *, start=False):
        group = self.validate(samples, now, modes, start=start)
        with self._guard:
            if self.error:
                raise ValueError(self.error)
            if not self.accepting:
                return
            elapsed = self.offset if start else now - self.t0
            if self.previous:
                for old, new in zip(self.previous, group, strict=True):
                    if old.source != new.source or any(n < p for n, p in zip(new.seq, old.seq)):
                        raise ValueError("录制中设备或反馈序号发生变化")
                # 只在全部位置和速度都有新样本后取一帧，不把轮询频率当成设备采样率。
                if not all(new.newer(old) for new, old in zip(group, self.previous)):
                    return
                if elapsed <= self.last:
                    return
            if self.count >= MAX_FRAMES or elapsed > (MAX_FRAMES-1)*PLAYBACK_DT:
                raise ValueError("录制超过帧数或时间上限")
            try:
                self.frames.put_nowait((elapsed, group))
            except queue.Full as exc:
                raise ValueError("录制写入队列已满，文件未发布") from exc
            self.last, self.previous = elapsed, group
            self.count += 1

    def request_end(self, error=""):
        with self._guard:
            if error:
                self.error = self.error or str(error)
            self._end.set()
            try:
                self.frames.put_nowait(None)
            except queue.Full:
                pass

    def _save(self):
        try:
            while not self.error:
                if self._end.is_set() and self.frames.empty():
                    break
                item = self.frames.get()
                if item is None:
                    break
                elapsed, group = item
                self.writer.log([math.radians(s.degrees) for s in group[:6]],
                                [math.radians(s.deg_s) for s in group[:6]],
                                math.radians(group[6].degrees) if self.with_grip else None,
                                math.radians(group[6].deg_s) if self.with_grip else None,
                                elapsed=elapsed)
            if self.error:
                self.writer.abort()
            elif self.count < 2:
                self.request_end("不足两帧有效实测，未保存录制")
                self.writer.abort()
            else:
                self.writer.close()
        except Exception as exc:
            self.request_end(f"录制落盘失败 {exc}")
            self.writer.abort()

    def finish(self, timeout=2.0):
        if self.thread.ident is None:
            self.writer.abort()
        else:
            self.thread.join(timeout)
            if self.thread.is_alive():
                raise RuntimeError("录制线程尚未退出，文件发布状态未知")
        return self.error
