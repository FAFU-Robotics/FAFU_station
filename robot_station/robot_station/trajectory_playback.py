"""在控制拍外完成重采样、模型核对和容量检查。控制拍只查询冻结的字节表。"""
from __future__ import annotations

import math
from bisect import bisect_right
from dataclasses import dataclass, field

import numpy as np

from robot_station.control_data import DEFAULT_GRIPPER_EFFORT, bounds, gripper_effort, integer, joint_limits, number
from robot_station.grav_urdf import UrdfDynamics
from robot_station.path_geometry import HOME_Z_FLOOR_M, JointGeometry, tool_heights
from robot_station.trajectory_data import (
    Channel, MAX_BYTES, MAX_FRAMES, PackedRows, check_cancel, classify, read_trajectory, validate_frames,
)

PLAYBACK_DT = 0.01
SMOOTH_WINDOW = 7
LIVE_TELEOP_MAX_DEG_S = 120.0
REPLAY_APPROACH_RATIO = 0.35


def approach_speed(base_deg_s, scale=1.0):
    """保留接近段原有 35% 限速，状态、日志与实际插补使用同一个值。"""
    return (number(base_deg_s, "接近基准速度", lo=0.1, hi=180)
            * number(scale, "总倍率", lo=0.1, hi=1) * REPLAY_APPROACH_RATIO)


def _finite(data, what):
    if not np.isfinite(data).all():
        raise ValueError(f"{what}出现非有限数")
    return data


def moving_average(rows, window):
    window = integer(window, "平滑窗口", lo=1, hi=101)
    if window == 1 or len(rows) < 3:
        return rows.copy()
    width = window | 1
    padded = np.pad(rows, ((width//2, width//2), (0, 0)), mode="edge")
    kernel = np.full(width, 1 / width)
    out = np.column_stack([np.convolve(col, kernel, mode="valid") for col in padded.T])
    # 对首尾使用对称缩小的窗口，避免恢复精确端点时出现速度尖峰。
    for i in range(min(width//2, len(rows)//2 + 1)):
        out[i] = rows[:2*i+1].mean(axis=0)
        out[-i-1] = rows[-2*i-1:].mean(axis=0)
    return _finite(out, "平滑后")


def _arrays(frames, channel, cancel=None):
    if isinstance(frames, PackedRows):
        raw = np.frombuffer(frames.values, dtype=np.float64).reshape(-1, 8)
        times, joints = raw[:, 0], raw[:, 1:7]
        grip = raw[:, 7] if channel.low is not None else None
    else:
        n = len(frames)
        times, joints = np.empty(n), np.empty((n, 6))
        grip = np.empty(n) if channel.low is not None else None
        for i, frame in enumerate(frames):
            if not i % 1024:
                check_cancel(cancel)
            times[i], joints[i] = frame["t"], frame["pos"]
            if grip is not None:
                grip[i] = frame["gpos"]
    if times[0] != 0 or not (np.diff(times) > 0).all():
        raise ValueError("轨迹采样时钟无效")
    return times, joints, grip


def _grip_turns(t, g):
    # 保留开合方向反转和停留的起止，不允许短于采样间隔的动作在重采样中消失。
    direction = np.sign(np.diff(g))
    corners = np.flatnonzero(np.diff(direction)) + 1
    return t[corners], t[corners[direction[corners-1] != 0]]


def _resample(t, q, g, channel, dt, window, limit, cancel=None):
    dt = number(dt, "重采样间隔", lo=0)
    if dt <= 0 or t[-1] > dt * (limit - 1) + 1e-10:
        raise ValueError("重采样超过帧数预算")
    n = max(2, 1 + math.ceil(float(t[-1]) / dt - 1e-10))
    if n > limit:
        raise ValueError("重采样超过帧数预算")
    times = np.linspace(0.0, t[-1], n)
    check_cancel(cancel)
    joint = np.column_stack([np.interp(times, t, col) for col in q.T])
    joint = moving_average(joint, window)
    stops = ()
    if channel.active:
        corners, arrivals = _grip_turns(t, g)
        if len(corners):
            new_t = np.union1d(times, corners)
            if len(new_t) > limit:
                raise ValueError("含夹爪动作的重采样超过帧数预算")
            joint = np.column_stack([np.interp(new_t, times, col) for col in joint.T])
            times = new_t
        stops = (0.0, *map(float, arrivals), float(t[-1]))
    grip = None if g is None else _finite(np.interp(times, t, g), "夹爪重采样")
    check_cancel(cancel)
    if not (np.diff(times) > 0).all():
        raise ValueError("重采样时间间隔无效")
    return times, _finite(joint, "关节重采样"), grip, stops


def prepare_playback(samples, playback_dt=PLAYBACK_DT, smooth_window=SMOOTH_WINDOW):
    """供离线编辑使用。运动入口另须经过 prepare_file 的配置、路径和容量校验。"""
    rows = validate_frames(samples)
    channel = classify(rows)
    channel.require_resolved()
    with np.errstate(over="ignore", invalid="ignore", divide="ignore"):
        t, q, g, _ = _resample(*_arrays(rows, channel), channel, playback_dt, smooth_window, MAX_FRAMES)
        velocity = _finite(np.gradient(q, t, axis=0), "关节导数")
        gv = _finite(np.gradient(g, t), "夹爪导数") if g is not None else None
    result = []
    for i, ts in enumerate(t):
        item = {"t": float(ts), "pos": q[i].tolist(), "vel": velocity[i].tolist()}
        if g is not None:
            item.update(gpos=float(g[i]), gvel=float(gv[i]))
        result.append(item)
    return result


@dataclass(frozen=True, slots=True)
class PathSpec:
    limits: tuple
    gripper: tuple
    model: UrdfDynamics
    max_speed: float = LIVE_TELEOP_MAX_DEG_S
    gripper_effort_limit: int = DEFAULT_GRIPPER_EFFORT

    def __post_init__(self):
        object.__setattr__(self, "limits", joint_limits(self.limits))
        object.__setattr__(self, "gripper", bounds(self.gripper, "夹爪限位"))
        object.__setattr__(self, "gripper_effort_limit", gripper_effort(self.gripper_effort_limit))
        number(self.max_speed, "轨迹速度限制", lo=0.01, hi=LIVE_TELEOP_MAX_DEG_S)
        if not isinstance(self.model, UrdfDynamics):
            raise ValueError("轨迹需要已核验的机械臂模型")


@dataclass(slots=True)
class Budget:
    raw: int = MAX_FRAMES
    prepared: int = MAX_FRAMES
    size: int = MAX_BYTES


@dataclass(frozen=True, slots=True)
class PreparedTrajectory:
    name: str
    sha256: str
    version: int
    model_sha256: str
    channel: Channel
    position_source: str
    raw_count: int
    duplicates: int
    duration: float
    peak_deg_s: float
    stops: tuple[float, ...] = field(repr=False)
    data: bytes = field(repr=False)

    @property
    def count(self):
        return len(self.data) // 64

    def sample(self, elapsed):
        """表中每行是时间、六个关节角、夹爪角（无通道时最后一列不用）。"""
        t = number(elapsed, "播放时刻", lo=0)
        view = memoryview(self.data).cast("d")
        i = min(self.count-2, bisect_right(view[::8], t) - 1) * 8
        u = min(1.0, (t - view[i]) / (view[i+8] - view[i]))
        if u >= 1.0:
            i += 8
            return list(view[i+1:i+7]), view[i+7] if self.channel.active else None
        values = [view[k] + (view[k+8] - view[k])*u for k in range(i+1, i+8)]
        return values[:6], values[6] if self.channel.active else None

    def check_rate(self, rate, spec):
        speed = self.peak_deg_s * number(rate, "有效回放倍率", lo=0.05, hi=1)
        if speed > spec.max_speed + 1e-7:
            raise ValueError(f"{self.name} 峰值 {speed:.3f}°/s 超过 {spec.max_speed:g}°/s")


def _check_path(q, spec, phase, cancel):
    limits = np.radians(spec.limits)
    geometry = JointGeometry(spec.limits, spec.model)
    for start in range(0, len(q), 4096):
        check_cancel(cancel)
        # 重叠一帧，避免漏检相邻块之间的插值段。
        block = q[start:start+4097]
        if (block < limits[:, 0]-1e-11).any() or (block > limits[:, 1]+1e-11).any():
            raise ValueError(f"{phase}关节超出限位")
        z = tool_heights(block, spec.model)
        if z.min() < HOME_Z_FLOOR_M:
            i = int(z.argmin())
            raise ValueError(f"{phase}第 {start+i+1} 帧工具高度 {z[i]:.4f} m 低于 {HOME_Z_FLOOR_M} m")
        geometry.check_block(block, z, phase, start, cancel)


def prepare_file(path, spec: PathSpec, *, rate=1.0, budget=None, cancel=None):
    budget = budget if budget is not None else Budget()
    source = read_trajectory(path, cancel=cancel, limits=spec.limits, packed=True,
                             max_frames=budget.raw, max_bytes=budget.size)
    header, channel = source.header or {}, source.channel
    channel.require_resolved()
    if header.get("model_sha256", spec.model.sha256) != spec.model.sha256:
        raise ValueError("录制模型与本次运行模型不一致")
    if channel.active:
        lo, hi = spec.gripper
        if math.degrees(channel.low) < lo-1e-9 or math.degrees(channel.high) > hi+1e-9:
            raise ValueError(f"轨迹夹爪超出 [{lo}, {hi}]°")
    t, q, g = _arrays(source.frames, channel, cancel)
    _check_path(q, spec, "原始轨迹", cancel)
    with np.errstate(over="ignore", invalid="ignore", divide="ignore"):
        t, q, g, stops = _resample(t, q, g, channel, PLAYBACK_DT, SMOOTH_WINDOW,
                                    budget.prepared, cancel)
        _check_path(q, spec, "重采样", cancel)
        slopes = _finite(np.diff(q, axis=0) / np.diff(t)[:, None], "关节速度")
        peak = number(math.degrees(float(np.max(np.abs(slopes)))), "峰值速度")
        if channel.active:
            _finite(np.diff(g)/np.diff(t), "夹爪速度")
    table = np.zeros((len(t), 8))
    table[:, 0] = t
    table[:, 1:7] = q
    if channel.active:
        table[:, 7] = g
    raw_count = len(source.frames) + source.duplicates
    prepared = PreparedTrajectory(
        path.name, source.sha256, int(header.get("v", 1)), spec.model.sha256, channel,
        header.get("position_source", "legacy"), raw_count, source.duplicates,
        float(t[-1]), peak, stops, table.tobytes(),
    )
    prepared.check_rate(rate, spec)
    check_cancel(cancel)
    budget.raw -= raw_count
    budget.size -= source.size
    budget.prepared -= len(t)
    return prepared
