"""Continuous teach trajectories: jsonl on disk, timed servo_j playback.

Drag (Gravity, pure G(q)) and Position software teleop share one sampler.
Playback is Position-only timestamped ``servo_j``, not MIT and not the sparse
waypoint panel.
"""
from __future__ import annotations

from robot_station.control_clock import now as control_now

import hashlib
import json
import os
import re
import threading
import time
from functools import lru_cache
from pathlib import Path
from typing import Any

from robot_station import APP_ID
from robot_station.control_data import integer, number, six
from robot_station.asset_io import file_version as _version, stable_reader
from robot_station.trajectory_data import (
    GRIPPER_MOTION_TOL_DEG as GRIPPER_MOTION_TOL_DEG,
    MAX_BYTES, MAX_FRAMES, MAX_LINE, checked_row, classify,
    read_trajectory, validate_frames, validate_header,
)

from robot_station.trajectory_playback import (
    PLAYBACK_DT, SMOOTH_WINDOW as SMOOTH_WINDOW, moving_average, prepare_playback as prepare_playback,
)


REPLAY_RATE_MIN = 0.5
REPLAY_RATE_MAX = 1.0
_UNSAFE_NAME = re.compile(r'[\\/:*?"<>|\x00-\x1f]+')


def source_recordings_dir() -> Path:
    """Repo folder next to ``run_station.py``, outside the importable package.

    Packaging copies the package tree and must not ship this directory.
    """
    return Path(__file__).resolve().parents[1] / "recordings"


def user_recordings_dir() -> Path:
    """Customer install data. Outside the exe zip; updates keep this folder."""
    local = (os.environ.get("LOCALAPPDATA") or "").strip()
    if local:
        return Path(local) / APP_ID / "recordings"
    xdg = (os.environ.get("XDG_DATA_HOME") or "").strip()
    if xdg:
        return Path(xdg) / APP_ID / "recordings"
    return Path.home() / ".local" / "share" / APP_ID / "recordings"


def recordings_dir() -> Path:
    override = (os.environ.get("STATION_RECORDINGS_DIR") or "").strip()
    if override:
        return Path(override)
    from robot_station.portable import install_root

    if install_root() is not None:
        return user_recordings_dir()
    return source_recordings_dir()


def sanitize_traj_name(name: str | None) -> str:
    raw = (name or "").strip()
    if not raw:
        return ""
    base = Path(raw).name
    if base.lower().endswith(".jsonl"):
        stem = base[:-6]
        suffix = ".jsonl"
    else:
        stem, suffix = base, ".jsonl"
    stem = _UNSAFE_NAME.sub("", stem).strip(" ._")
    if not stem or stem in {".", ".."}:
        return ""
    return stem + suffix


def default_traj_name() -> str:
    return time.strftime("traj_%Y%m%d_%H%M%S.jsonl")


def make_traj_path(name: str | None = None) -> Path:
    root = recordings_dir()
    root.mkdir(parents=True, exist_ok=True)
    raw = sanitize_traj_name(name)
    if not raw:
        raw = default_traj_name()
    path = root / raw
    if not path.exists() and not path.with_suffix(".jsonl.partial").exists():
        return path
    stem = path.stem
    i = 2
    while True:
        cand = root / f"{stem}_{i}.jsonl"
        if not cand.exists() and not cand.with_suffix(".jsonl.partial").exists():
            return cand
        i += 1


def resolve_traj_path(name: str) -> Path:
    raw = (name or "").strip()
    if not raw:
        raise FileNotFoundError("没有轨迹文件")
    root = recordings_dir().resolve()
    cand = Path(raw)
    if not cand.is_absolute():
        if raw != cand.name or _UNSAFE_NAME.search(raw):
            raise FileNotFoundError("轨迹名称不能包含路径")
        cand = root / raw
    if cand.suffix.lower() != ".jsonl":
        cand = cand.with_name(cand.name + ".jsonl")
    if cand.is_symlink():
        raise FileNotFoundError("不能通过符号链接访问录制")
    resolved = cand.resolve()
    if resolved.parent != root or _UNSAFE_NAME.search(resolved.name):
        raise FileNotFoundError("只能访问录制目录顶层的轨迹文件")
    if not resolved.is_file():
        raise FileNotFoundError(f"找不到轨迹 {resolved.name}")
    return resolved


_recording_changes = threading.RLock()


def _verify_source(path: Path, expected_sha256):
    if expected_sha256 is None:
        return
    if not isinstance(expected_sha256, str) or not re.fullmatch(r"[a-f0-9]{64}", expected_sha256):
        raise ValueError("请重新预览，核对录制文件版本")
    digest = hashlib.sha256()
    with stable_reader(path) as (stream, size):
        if size > MAX_BYTES:
            raise ValueError("轨迹文件超过字节预算")
        total = 0
        while chunk := stream.read(1024*1024):
            total += len(chunk)
            if total > size:
                raise ValueError("录制文件已变化，请重新预览")
            digest.update(chunk)
    if total != size or digest.hexdigest() != expected_sha256:
        raise ValueError("录制文件已变化，请重新预览")


def download_recording(name, expected_sha256=None):
    path = resolve_traj_path(name)
    with stable_reader(path) as (stream, size):
        if size > MAX_BYTES:
            raise OverflowError("轨迹超过下载字节预算")
        data = stream.read(size+1)
    if len(data) != size or (expected_sha256 is not None and hashlib.sha256(data).hexdigest() != expected_sha256):
        raise ValueError("下载轨迹已变化，请重新加载")
    return path, data


def delete_recording(name: str, *, expected_sha256=None) -> Path:
    with _recording_changes:
        path = resolve_traj_path(name)
        _verify_source(path, expected_sha256)
        path.unlink()
        return path


def rename_recording(src: str, dest: str, *, expected_sha256=None) -> Path:
    with _recording_changes:
        old = resolve_traj_path(src)
        new_name = sanitize_traj_name(dest)
        if not new_name:
            raise ValueError("请输入有效的文件名")
        new = old.with_name(new_name)
        _verify_source(old, expected_sha256)
        if new == old:
            return old
        if new.is_symlink() or new.exists() or new.with_suffix(".jsonl.partial").exists():
            raise FileExistsError(f"已有同名轨迹或正在录制 {new.name}")
        if os.name == "nt":
            old.rename(new)
        else:
            os.link(old, new)
            old.unlink()
        return new


def clip_replay_rate(rate: float) -> float:
    value = number(rate, "直接回放倍率", lo=0)
    if value == 0:
        raise ValueError("回放倍率必须大于零")
    return max(REPLAY_RATE_MIN, min(REPLAY_RATE_MAX, value))


class TrajectoryWriter:
    """先写不可回放的临时文件，成功关闭后才独占发布。上层必须报告采样和落盘失败。"""

    def __init__(self, path: Path, *, teach: str, mode: str, n: int, prefix: list[dict] | None = None,
                 edit_history: dict | None = None, channel: str | None = None,
                 position_source="command", gripper_source="command", model_sha256="",
                 source_sha256="", migration=False, continuation=None) -> None:
        self.n = integer(n, "轨迹轴数", lo=6, hi=6)
        self.path, self.teach, self.mode = path, teach, mode
        self._header = {"v": 2, "kind": "traj", "teach": teach, "mode": mode, "n": self.n,
                        "position_source": position_source, "gripper_source": gripper_source}
        if edit_history is not None:
            self._header["edit_history"] = edit_history
        if model_sha256:
            self._header["model_sha256"] = model_sha256
        if source_sha256:
            self._header["source_sha256"] = source_sha256
        if continuation:
            self._header["continuation"] = dict(continuation)
        if migration:
            if not source_sha256 or channel != "none":
                raise ValueError("迁移副本需要原文件哈希和仅关节声明")
            self._header["migration"] = "operator_confirmed_joints_only"
        if channel not in (None, "none", "required"):
            raise ValueError("无效的夹爪通道声明")
        if prefix is not None:
            prefix = validate_frames(prefix)
            intent = classify(prefix)
            if channel is None:
                intent.require_resolved()
                channel = "required" if intent.low is not None else "none"
            classify(prefix, {**self._header, "gripper_channel": channel})
        self._channel = channel
        self._lock = threading.Lock()
        self._closed = self._failed = self._headed = False
        self._last_t = -1.0
        self.count = self._size = 0
        self._digest = hashlib.sha256()
        path.parent.mkdir(parents=True, exist_ok=True)
        if path.exists():
            raise FileExistsError(f"轨迹已存在 {path.name}")
        self._temp = path.with_suffix(".jsonl.partial")
        self._fh = self._temp.open("xb")
        try:
            if channel:
                self._start_header(channel)
            if prefix:
                for row in prefix:
                    self._write_json(row)
                self.count = len(prefix)
                self._last_t = prefix[-1]["t"]
            self._fh.flush()
            self.reset_clock()
        except BaseException:
            self.abort()
            raise

    def reset_clock(self):
        # 设备准备和写入续录前缀不占用新的录制时间。
        start = self._last_t + PLAYBACK_DT if self.count else 0.0
        self.t0 = control_now() - start
        self._perf0 = time.perf_counter() - start

    def _write_json(self, row):
        line = (json.dumps(row, ensure_ascii=False, allow_nan=False, separators=(",", ":")) + "\n").encode()
        self._size += len(line)
        if len(line) > MAX_LINE or self._size > MAX_BYTES:
            raise ValueError("录制超出字节预算")
        if self._fh.write(line) != len(line):
            raise OSError("录制写入不完整")
        self._digest.update(line)

    @property
    def file_sha256(self):
        return self._digest.hexdigest()

    def _start_header(self, channel):
        self._channel = channel
        self._header["gripper_channel"] = channel
        if channel == "none":
            self._header["gripper_source"] = "none"
        validate_header(self._header)
        self._write_json(self._header)
        self._headed = True

    def log(self, pos, vel, gripper_pos=None, gripper_vel=None, *, elapsed=None) -> None:
        with self._lock:
            if self._closed or self._failed:
                raise ValueError("录制已关闭或采样失败")
            try:
                if self.count >= MAX_FRAMES:
                    raise ValueError("录制超过帧数上限")
                channel = "none" if gripper_pos is None else "required"
                if not self._headed:
                    self._start_header(channel)
                if self._channel != channel:
                    raise ValueError("录制中夹爪通道缺失或发生变化")
                stamp = time.perf_counter() - self._perf0 if elapsed is None else elapsed
                record = {"t": stamp, "pos": pos, "vel": vel}
                if gripper_pos is not None:
                    record["gpos"] = gripper_pos
                if gripper_vel is not None:
                    record["gvel"] = gripper_vel
                row = checked_row(record)
                if row["t"] <= self._last_t:
                    raise ValueError("录制时钟未递增")
                self._write_json(row)
                self._last_t = row["t"]
                self.count += 1
                if self.count % 10 == 0:
                    self._fh.flush()
            except BaseException:
                self._failed = True
                raise

    def abort(self):
        with self._lock:
            if not self._closed:
                self._closed = self._failed = True
                try:
                    self._fh.close()
                finally:
                    self._temp.unlink(missing_ok=True)

    def close(self):
        with self._lock:
            if self._closed:
                return
            self._closed = True
            try:
                with self._fh:
                    if self._failed:
                        raise ValueError("录制中断，未发布不完整轨迹")
                    if not self._headed:
                        self._start_header("none")
                    self._fh.flush()
                # Windows rename 不会覆盖旧文件。POSIX 使用硬链接做无覆盖提交。
                if os.name == "nt":
                    self._temp.rename(self.path)
                else:
                    os.link(self._temp, self.path)
            finally:
                self._temp.unlink(missing_ok=True)


def load_traj(path: str | Path) -> tuple[dict[str, Any] | None, list[dict[str, Any]]]:
    data = read_trajectory(path, normalize=False)
    return data.header, data.frames


def _moving_average(rows, window):
    import numpy as np
    return moving_average(np.asarray([six(row) for row in rows]), window).tolist()


def _gradient(y, t):
    if len(y) != len(t) or len(t) < 2:
        raise ValueError("轨迹求导需要至少两个不同时间的值")
    out = []
    for i in range(len(y)):
        a, b = max(i-1, 0), min(i+1, len(y)-1)
        if i and t[i] <= t[i-1]:
            raise ValueError("轨迹求导时间戳必须递增")
        out.append(number((y[b]-y[a])/(t[b]-t[a]), "轨迹导数"))
    return out


def gripper_motion(frames):
    return classify(frames).active


def sample_at(frames: list[dict], t: float) -> dict:
    """已校验轨迹的裁剪边界。只对完整的通道插值。"""
    from bisect import bisect_right
    if not frames:
        raise ValueError("空轨迹不能采样")
    t = number(t, "采样时间")
    if t <= frames[0]["t"]:
        return checked_row(frames[0])
    if t >= frames[-1]["t"]:
        return checked_row(frames[-1])
    hi = bisect_right(frames, t, key=lambda row: row["t"])
    a, b = checked_row(frames[hi-1]), checked_row(frames[hi])
    if b["t"] <= a["t"]:
        raise ValueError("采样时间间隔无效")
    u = (t-a["t"]) / (b["t"]-a["t"])
    row = {"t": t, "pos": [x+(y-x)*u for x, y in zip(a["pos"], b["pos"])]}
    if "vel" in a and "vel" in b:
        row["vel"] = [x+(y-x)*u for x, y in zip(a["vel"], b["vel"])]
    ga, gb = a.get("gpos"), b.get("gpos")
    if (ga is None) != (gb is None):
        raise ValueError("夹爪采样部分缺失")
    if ga is not None:
        row["gpos"] = ga+(gb-ga)*u
    return checked_row(row)


@lru_cache(maxsize=512)
def _catalog_entry(path: Path, version):
    # 仅缓存目录展示。编辑、执行、删除和重命名都独立读取并校验内容。
    data = read_trajectory(path, normalize=False, packed=True)
    if _version(path.stat()) != version:
        raise ValueError("轨迹文件读取期间已变化，请刷新")
    frames = data.frames
    row = dict(frames=len(frames), teach=str((data.header or {}).get("teach") or ""),
               s=round(frames.values[-8]-frames.values[0], 2) if frames else 0.0,
               channel=data.channel.kind, sha256=data.sha256, duplicates=data.duplicates)
    if len(frames) < 2:
        row["error"] = "轨迹帧数不足"
    return row


def list_recordings(directory: str | Path | None = None) -> list[dict[str, Any]]:
    root = Path(directory) if directory is not None else recordings_dir()
    if not root.is_dir():
        return []
    out = []
    for path in root.glob("*.jsonl"):
        if path.is_symlink() or not path.is_file():
            continue
        row = {"name": path.name, "mtime": 0, "frames": 0, "s": 0.0, "teach": ""}
        try:
            stat = path.stat()
            row["mtime"] = stat.st_mtime
            row.update(_catalog_entry(path.resolve(), _version(stat)))
        except (OSError, ValueError) as exc:
            row["error"] = str(exc)
        out.append(row)
    return sorted(out, key=lambda row: row["mtime"], reverse=True)
