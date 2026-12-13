"""录制、编辑和执行共享的 JSONL 帧契约。解析时保留字段缺失与显式 null 的区别。"""
from __future__ import annotations

import hashlib
import math
import re
import time
from array import array
from dataclasses import dataclass
from pathlib import Path
from threading import Event

from robot_station import control_json
from robot_station.asset_io import stable_reader
from robot_station.control_data import integer, number, six

MAX_FRAMES = 360_000
MAX_BYTES = 160 * 1024 * 1024
MAX_LINE = 1024 * 1024
GRIPPER_MOTION_TOL_DEG = 1e-6
GRIP_EPS = math.radians(GRIPPER_MOTION_TOL_DEG)


def check_cancel(cancel: Event | None):
    if cancel is not None and cancel.is_set():
        raise InterruptedError("已取消轨迹准备")


def validate_header(header):
    if header is None:
        return
    version = integer(header.get("v", 1), "轨迹版本", lo=1, hi=2)
    integer(header.get("n", 6), "轨迹轴数", lo=6, hi=6)
    if header.get("kind") != "traj" or "pos" in header or "t" in header:
        raise ValueError("轨迹文件头无效")
    if version == 2 or "gripper_channel" in header:
        if header.get("gripper_channel") not in ("none", "required"):
            raise ValueError("轨迹缺少有效的夹爪通道声明")
    for key in ("model_sha256", "source_sha256"):
        if key in header and not re.fullmatch("[0-9a-f]{64}", str(header[key])):
            raise ValueError(f"轨迹 {key} 无效")
    for key in ("position_source", "gripper_source"):
        if header.get(key, "legacy") not in ("measured", "command", "derived", "legacy", "none"):
            raise ValueError(f"轨迹 {key} 无效")


def checked_row(item):
    if not isinstance(item, dict) or "t" not in item or "pos" not in item or "kind" in item:
        raise ValueError("采样帧缺少 t、pos 或格式错误")
    row = {"t": number(item["t"], "轨迹时间", lo=0), "pos": six(item["pos"], "轨迹位置")}
    if "vel" in item:
        row["vel"] = six(item["vel"], "轨迹速度")
    if "gpos" in item:
        row["gpos"] = None if item["gpos"] is None else number(item["gpos"], "夹爪位置")
    # 旧独立 SDK 在未录夹爪时同时写入 gpos=null 和 gvel=null。
    # 保留未声明通道的歧义，不能把空值当成角度、速度或静止证据。
    both_null = "gpos" in item and item["gpos"] is None and item.get("gvel") is None
    if "gvel" in item and not both_null:
        row["gvel"] = number(item["gvel"], "夹爪速度")
        if row.get("gpos") is None and row["gvel"] != 0:
            raise ValueError("夹爪速度没有对应的位置")
    return row


@dataclass(frozen=True, slots=True)
class Channel:
    kind: str
    source: str
    low: float | None
    high: float | None

    @property
    def active(self):
        return self.kind == "motion"

    def require_resolved(self):
        if self.kind == "ambiguous":
            raise ValueError("旧轨迹夹爪采样全空，请确认仅回放关节并另存迁移副本")


class _ChannelScan:
    def __init__(self):
        self.keys = self.finite = self.total = 0
        self.low = math.inf
        self.high = -math.inf
        self.velocity = False

    def add(self, item):
        self.total += 1
        self.keys += int("gpos" in item)
        if item.get("gpos") is not None:
            value = number(item["gpos"], "夹爪位置")
            self.finite += 1
            self.low = min(self.low, value)
            self.high = max(self.high, value)
        self.velocity |= bool(item.get("gvel"))

    def result(self, header):
        meta = header or {}
        declaration = meta.get("gripper_channel")
        source = meta.get("gripper_source", "legacy")
        if declaration == "required" and (not self.finite or self.finite != self.total):
            raise ValueError("声明 required 的夹爪通道必须每帧完整")
        if declaration == "none" and (self.finite or self.velocity):
            raise ValueError("无夹爪通道声明与采样矛盾")
        if self.finite:
            if self.finite != self.total:
                raise ValueError("夹爪采样部分缺失，禁止插值或补零")
            if source == "none":
                raise ValueError("夹爪来源声明与采样矛盾")
            kind = "motion" if self.high - self.low > GRIP_EPS else "flat"
            return Channel(kind, source, self.low, self.high)
        if declaration == "none":
            return Channel("none", "none", None, None)
        return Channel("ambiguous" if self.keys else "legacy_none", "legacy", None, None)


def classify(frames, header=None):
    validate_header(header)
    scan = _ChannelScan()
    for row in frames:
        scan.add(row)
    return scan.result(header)


class PackedRows:
    """执行预检只保留已校验的时间、角度和夹爪列。避免长路径同时留存全部 JSON 对象。"""

    def __init__(self):
        self.values = array("d")

    def append(self, row):
        # 空列只在 channel 已确定不参与执行时忽略，缺失与数值混合由 _ChannelScan 拒绝。
        grip = row.get("gpos")
        self.values.extend((row["t"], *row["pos"], grip if grip is not None else math.nan))

    def __len__(self):
        return len(self.values)//8

    def replace_last(self, row):
        del self.values[-8:]
        self.append(row)


@dataclass(frozen=True)
class TrajectoryFile:
    header: dict | None
    frames: list[dict] | PackedRows
    channel: Channel
    sha256: str
    size: int
    duplicates: int


class _Collector:
    def __init__(self, limit, limits, packed=False):
        self.limit = min(MAX_FRAMES, limit)
        self.limits = limits
        self.rows = PackedRows() if packed else []
        self.last = None
        self.scan = _ChannelScan()

    def append(self, item):
        if self.scan.total >= self.limit:
            raise ValueError("轨迹超过帧数预算")
        row = checked_row(item)
        if self.limits is not None:
            for axis, (value, (lo, hi)) in enumerate(zip(row["pos"], self.limits), 1):
                if not lo - 1e-9 <= math.degrees(value) <= hi + 1e-9:
                    raise ValueError(f"轨迹 J{axis} 超出 [{lo}, {hi}]°")
        self.scan.add(row)
        if self.last and row["t"] < self.last["t"]:
            raise ValueError("轨迹时间倒退")
        if self.last and row["t"] == self.last["t"]:
            old = self.last.get("gpos")
            if old is not None and row.get("gpos") is not None and abs(old - row["gpos"]) > GRIP_EPS:
                raise ValueError("同一时间戳的夹爪采样冲突")
            if isinstance(self.rows, PackedRows):
                self.rows.replace_last(row)
            else:
                self.rows[-1] = row
        else:
            self.rows.append(row)
        self.last = row

    def finish(self, *, normalize):
        if normalize:
            if len(self.rows) < 2:
                raise ValueError("轨迹需要至少两个不同时间的采样点")
            if isinstance(self.rows, PackedRows):
                import numpy as np
                t = np.frombuffer(self.rows.values, dtype=np.float64)[::8]
                t -= t[0]
                return self.rows
            origin = self.rows[0]["t"]
            for row in self.rows:
                row["t"] -= origin
        return self.rows


def validate_frames(frames):
    collector = _Collector(MAX_FRAMES, None)
    for i, item in enumerate(frames, 1):
        try:
            collector.append(item)
        except ValueError as exc:
            raise ValueError(f"第 {i} 帧 {exc}") from exc
    collector.scan.result(None)
    return collector.finish(normalize=True)


def read_trajectory(path, *, normalize=True, max_frames=MAX_FRAMES, max_bytes=MAX_BYTES,
                    limits=None, cancel=None, packed=False) -> TrajectoryFile:
    """边读边计算同一份内容的哈希。原始帧也要通过校验，再折叠旧文件的重复时间戳。"""
    path = Path(path)
    digest = hashlib.sha256()
    header = None
    size = line = 0
    collector = _Collector(max_frames, limits, packed)
    check_cancel(cancel)
    with stable_reader(path) as (fh, _):
        yielded_at = time.perf_counter()
        while raw := fh.readline(MAX_LINE + 1):
            line += 1
            if line % 64 == 1:
                check_cancel(cancel)
                # Windows 上 sleep(0) 可能立即拿回 GIL。每约 4 ms 主动让出 1 ms，
                # 避免几万行 JSON 校验连续挤占控制线程，短文件无需等待。
                if line > 1:
                    if time.perf_counter() - yielded_at >= .004:
                        time.sleep(.001)
                        yielded_at = time.perf_counter()
                    else:
                        time.sleep(0)
                    check_cancel(cancel)
            size += len(raw)
            if size > min(MAX_BYTES, max_bytes) or len(raw) > MAX_LINE:
                raise ValueError(f"{path.name} 文件或单行超过字节预算")
            digest.update(raw)
            if not raw.strip():
                continue
            try:
                item = control_json.loads(raw)
                if isinstance(item, dict) and item.get("kind") == "traj":
                    if header is not None or collector.rows:
                        raise ValueError("轨迹头只能在第一帧前出现一次")
                    validate_header(item)
                    header = item
                else:
                    collector.append(item)
            except (ValueError, RecursionError, TypeError) as exc:
                raise ValueError(f"{path.name} 第 {line} 行 {exc}") from exc
    check_cancel(cancel)
    channel = collector.scan.result(header)
    frames = collector.finish(normalize=normalize)
    return TrajectoryFile(header, frames, channel, digest.hexdigest(), size,
                          collector.scan.total - len(frames))
