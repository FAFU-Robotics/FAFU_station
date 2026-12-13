"""Non-destructive trajectory editing. Operations are replayed against the source.

The browser receives a bounded preview; saves always retain every edited sample.
No editing operation commands the robot.
"""
from __future__ import annotations

import math
import re
import uuid
from collections import deque
from contextlib import ExitStack
from typing import Any

from robot_station.control_data import integer, number
from robot_station.trajectory_data import GRIP_EPS, MAX_FRAMES, classify, read_trajectory, validate_frames
from robot_station.traj import (
    PLAYBACK_DT, TrajectoryWriter, _gradient, _moving_average,
    make_traj_path, prepare_playback, recordings_dir, resolve_traj_path, sample_at,
)

MAX_OPERATIONS = 200
EDITOR_VERSION = 4


def snapshot_path(key: str):
    if not isinstance(key, str) or not re.fullmatch(r"[0-9a-f]{32}", key):
        raise ValueError("编辑历史快照标识无效")
    root = recordings_dir().resolve()
    path = (root / "workspace" / "trajectory_history" / (key + ".jsonl")).resolve()
    if not path.is_relative_to(root):
        raise ValueError("编辑历史快照不在录制目录内")
    return path


def _joint_rows(rows):
    return [{k: v for k, v in row.items() if k not in ("gpos", "gvel")} for row in rows]


def _resolved(data):
    data.channel.require_resolved()
    return data.frames if data.channel.low is not None else _joint_rows(data.frames)


def store_snapshot(data) -> tuple[str, str]:
    rows = _resolved(data)
    key = uuid.uuid4().hex
    writer = TrajectoryWriter(snapshot_path(key), teach="soft", mode="Position", n=6, prefix=rows,
                              position_source=(data.header or {}).get("position_source", "legacy"),
                              gripper_source=data.channel.source, source_sha256=data.sha256,
                              model_sha256=(data.header or {}).get("model_sha256", ""))
    writer.close()
    return key, writer.file_sha256


def migrate_joints(name, source_sha256, confirm):
    """只为旧全空夹爪文件生成独立的、可溯源的仅关节副本。"""
    path = resolve_traj_path(name)
    data = read_trajectory(path)
    if data.channel.kind != "ambiguous":
        raise ValueError("只有未声明且全空的旧夹爪通道需要迁移")
    if confirm is not True or source_sha256 != data.sha256:
        raise ValueError("请重新查看原文件，核对哈希并确认仅回放关节")
    dest = make_traj_path(path.stem + "_仅关节")
    meta = data.header or {}
    writer = TrajectoryWriter(dest, teach=meta.get("teach", "soft"), mode=meta.get("mode", "Position"),
                              n=6, prefix=_joint_rows(data.frames), channel="none", migration=True,
                              source_sha256=data.sha256, model_sha256=meta.get("model_sha256", ""),
                              position_source=meta.get("position_source", "legacy"))
    writer.close()
    return {"name": dest.name, "source_sha256": data.sha256, "channel": "none"}


def finite(value: Any) -> float:
    return number(value, "轨迹参数")


def velocities(frames: list[dict]) -> list[dict]:
    channel = classify(frames)
    times = [x["t"] for x in frames]
    cols = [_gradient([x["pos"][j] for x in frames], times) for j in range(6)]
    g = _gradient([x["gpos"] for x in frames], times) if channel.low is not None else None
    for i, frame in enumerate(frames):
        frame["vel"] = [col[i] for col in cols]
        if g is not None:
            frame["gvel"] = g[i]
    return frames


def join_frames(left: list[dict], right: list[dict], seconds: float) -> list[dict]:
    """A minimum-jerk bridge has zero first/second derivatives at its ends."""
    seconds = finite(seconds)
    if not 0.2 <= seconds <= 30:
        raise ValueError("过渡时长应在 0.2–30 秒之间")
    a, b = left[-1], right[0]
    steps = max(2, math.ceil(seconds / PLAYBACK_DT))
    if len(left) + len(right) + steps > MAX_FRAMES:
        raise ValueError("合并后的轨迹超过帧数上限")
    bridge = []
    for i in range(1, steps):
        u = i / steps
        blend = 10 * u**3 - 15 * u**4 + 6 * u**5
        g0, g1 = a.get("gpos"), b.get("gpos")
        point = {"t": a["t"] + u * seconds,
                 "pos": [x + (y-x)*blend for x, y in zip(a["pos"], b["pos"])]}
        if g0 is not None and g1 is not None:
            point["gpos"] = g0 + (g1-g0)*blend
        bridge.append(point)
    offset = a["t"] + seconds - b["t"]
    return left + bridge + [{**row, "t": row["t"] + offset} for row in right]


RANGE_TOOLS = {"smooth", "idle", "speed", "reverse", "resample"}


def selection_bounds(frames: list[dict], op: dict) -> tuple[float, float]:
    duration = frames[-1]["t"]
    start = finite(op.get("start", 0))
    end = finite(op.get("end", duration))
    if not 0 <= start < end <= duration + 1e-6:
        raise ValueError("请选择有效的起止时间")
    return start, min(end, duration)


def clip_frames(frames: list[dict], start: float, end: float) -> list[dict]:
    rows = [sample_at(frames, start)] + [x for x in frames if start < x["t"] < end] + [sample_at(frames, end)]
    return validate_frames(rows)


def edit_selection(frames: list[dict], op: dict) -> list[dict]:
    """Edit only the selected clip; ripple later times when its length changes.

    Outside joint/gripper positions are retained. Reversing a middle clip
    adds explicit transitions rather than jumping between swapped endpoints.
    """
    start, end = selection_bounds(frames, op)
    clip = clip_frames(frames, start, end)
    local = {key: value for key, value in op.items() if key not in ("scope", "start", "end")}
    edited = edit_frames(clip, local)
    prefix = [x for x in frames if x["t"] < start]
    suffix = [x for x in frames if x["t"] > end]
    if op["type"] == "reverse" and prefix:
        boundary = {**sample_at(frames, start), "t": start}
        result = join_frames(prefix + [boundary], edited, op.get("transition", 1))
    else:
        result = prefix + [{**x, "t": x["t"] + start} for x in edited]
    if op["type"] == "reverse" and suffix:
        boundary = {**sample_at(frames, end), "t": end}
        result = join_frames(result, [boundary] + suffix, op.get("transition", 1))
    else:
        delta = result[-1]["t"] - end
        result += [{**x, "t": x["t"] + delta} for x in suffix]
    return validate_frames(result)


def _remove_idle(frames, threshold, minimum):
    """各轴相对首帧的最大偏差必须连续合格。每一帧仅进入、离开滑动窗口一次。"""
    with_grip = frames[0].get("gpos") is not None
    limits = [threshold]*6 + ([GRIP_EPS] if with_grip else [])
    extrema = [(deque(), deque()) for _ in limits]

    def coordinates(row):
        return (*row["pos"], row["gpos"]) if with_grip else row["pos"]

    def extend(index):
        for (low, high), x in zip(extrema, coordinates(frames[index])):
            while low and low[-1][1] >= x:
                low.pop()
            while high and high[-1][1] <= x:
                high.pop()
            pair = (index, x)
            low.append(pair)
            high.append(pair)

    start = end = 0
    removed = 0.0
    result = [dict(frames[0])]
    while start+1 < len(frames):
        t0 = frames[start]["t"]
        if frames[-1]["t"] - t0 < minimum:
            result.extend({**row, "t": row["t"] - removed} for row in frames[start+1:])
            break
        for low, high in extrema:
            for queue in (low, high):
                while queue and queue[0][0] <= start:
                    queue.popleft()
        # [start+1, end] 是从锚点出发刚好够最短静止时长的一段。
        while frames[end]["t"] - t0 < minimum:
            end += 1
            extend(end)
        base = coordinates(frames[start])
        still = all(x - low[0][1] <= tol and high[0][1] - x <= tol
                    for (low, high), x, tol in zip(extrema, base, limits))
        if still:
            # 仅在确定可压缩后扩展到最后一帧，夹爪任何实际变化都保留。
            while end+1 < len(frames) and all(
                    abs(a-b) <= tol for a, b, tol in zip(base, coordinates(frames[end+1]), limits)):
                end += 1
            removed += max(0.0, frames[end]["t"] - t0 - PLAYBACK_DT)
            start = end
        else:
            start += 1
        row = frames[start]
        result.append({**row, "t": row["t"] - removed})
    return result


def edit_frames(frames: list[dict], op: dict, *, model_sha256="") -> list[dict]:
    frames = validate_frames(frames)
    intent = classify(frames)
    intent.require_resolved()
    kind = op.get("type")
    if kind == "select":
        selection_bounds(frames, op)
        return frames
    scope = op.get("scope", "all")  # Old saved histories retain their original global behavior.
    if scope not in ("all", "selection"):
        raise ValueError("处理范围必须是选区或整条轨迹")
    if scope == "selection" and kind in RANGE_TOOLS:
        return edit_selection(frames, op)
    if scope == "selection" and kind == "merge":
        raise ValueError("合并将追加到整条轨迹末尾，请使用整条轨迹范围")
    duration = frames[-1]["t"]
    if kind in ("trim", "delete"):
        start, end = selection_bounds(frames, op)
        if kind == "trim":
            frames = clip_frames(frames, start, end)
        else:
            left = [x for x in frames if x["t"] < start]
            right = [x for x in frames if x["t"] > end]
            if left and right:
                frames = join_frames(left, right, op.get("transition", 1))
            else:
                frames = left or right
    elif kind == "smooth":
        window = integer(op.get("window", 9), "平滑窗口", lo=3, hi=101)
        if not 3 <= window <= 101:
            raise ValueError("平滑窗口应在 3–101 帧之间")
        # Preserve endpoints, including the gripper. Convex averaging cannot
        # introduce a joint position outside the source position range.
        rows = _moving_average([x["pos"] for x in frames], window)
        for i in range(1, len(frames)-1):
            frames[i] = {**frames[i], "pos": rows[i]}
    elif kind == "idle":
        threshold = math.radians(finite(op.get("threshold", 0.5)))
        minimum = finite(op.get("minimum", 0.5))
        if not 0 < threshold <= math.radians(10) or not 0.1 <= minimum <= 10:
            raise ValueError("静止阈值应在 0–10°，最短静止时长应在 0.1–10 秒")
        frames = _remove_idle(frames, threshold, minimum)
    elif kind == "speed":
        factor = finite(op.get("factor", 1))
        if not 0.1 <= factor <= 2:
            raise ValueError("编辑倍率应在 0.1–2 之间")
        frames = [{**x, "t": x["t"] / factor} for x in frames]
    elif kind == "reverse":
        frames = [{**x, "t": duration-x["t"]} for x in reversed(frames)]
    elif kind == "resample":
        hz = finite(op.get("hz", 100))
        if not 10 <= hz <= 100 or duration * hz > MAX_FRAMES:
            raise ValueError("重采样频率应在 10–100 Hz，且不超过帧数上限")
        # Keep the endpoint exactly; prepare_playback rounds the time grid.
        frames = prepare_playback(frames, 1/hz, 1)
    elif kind == "merge":
        data = read_trajectory(snapshot_path(op["merge_source"]) if op.get("merge_source")
                               else resolve_traj_path(str(op.get("file") or "")))
        if op.get("merge_sha256", data.sha256) != data.sha256:
            raise ValueError("合并轨迹或快照内容已变化，请重新选择")
        # 将本次预览实际读取的追加文件版本交给浏览器。后续撤销、重做和保存都按此版本核对。
        op["merge_sha256"] = data.sha256
        other = _resolved(data)
        if (data.header or {}).get("model_sha256", model_sha256) != model_sha256:
            raise ValueError("合并的轨迹模型不一致")
        if data.channel.active != intent.active:
            raise ValueError("有夹爪动作和无动作的轨迹不能隐式合并，请在程序中分段调用")
        if not intent.active and (intent.low is None or data.channel.low is None
                                  or abs(intent.low - data.channel.low) > GRIP_EPS):
            # 两条平坦采样的静态值不同时，不能借过渡段生成一次开合。
            frames, other = _joint_rows(frames), _joint_rows(other)
        frames = join_frames(frames, other, op.get("transition", 1))
    else:
        raise ValueError("未知轨迹编辑操作")
    return validate_frames(frames)


def process_trajectory(name: str, operations: list[dict] | None = None, *, save: bool = False, dest: str = "",
                       future: list[dict] | None = None, expected_sha256=None) -> dict:
    if type(save) is not bool:
        raise ValueError("保存标志必须是布尔值")
    with ExitStack() as rollback:
        result = _process(name, operations, save, dest, future, expected_sha256, rollback)
        rollback.pop_all()
        return result


def _process(name, operations, save, dest, future, expected_sha256, rollback):
    data = read_trajectory(resolve_traj_path(name))
    if expected_sha256 is not None and expected_sha256 != data.sha256:
        raise ValueError("编辑源文件已变化，请重新载入")
    opening = operations is None
    header = data.header or {}
    if data.channel.kind == "ambiguous":
        if save or operations or future:
            data.channel.require_resolved()
        return _preview(data, data.frames, name, [], [], "旧夹爪通道全空，执行前需另存仅关节副本",
                        {"start": 0.0, "end": data.frames[-1]["t"]}, "ambiguous")
    frames = _resolved(data)
    original = data
    model_sha256 = header.get("model_sha256", "")
    history = header.get("edit_history")
    source = source_sha256 = ""
    warning = ""
    if isinstance(history, dict):
        try:
            original = read_trajectory(snapshot_path(history.get("source")))
            if (original.header or {}).get("model_sha256", "") != model_sha256:
                raise ValueError("编辑快照模型与轨迹不一致")
            if history.get("source_sha256", original.sha256) != original.sha256:
                raise ValueError("编辑历史快照内容已变化")
            frames = _resolved(original)
            source, source_sha256 = history["source"], original.sha256
        except FileNotFoundError:
            # Exported JSONL is a complete playable trajectory. Its history
            # archive may be absent on a different PC; keep the file usable.
            warning = "历史源快照缺失；当前轨迹可正常使用，此前的编辑历史无法恢复。"
            history = None
    if operations is None:
        timeline = history.get("operations", []) if history else []
        cursor = history.get("cursor", len(timeline)) if history else 0
        if not isinstance(timeline, list) or type(cursor) is not int or not 0 <= cursor <= len(timeline):
            raise ValueError("编辑历史损坏")
        operations = timeline[:cursor]
        future = timeline[cursor:]
    future = [] if future is None else future
    if not isinstance(operations, list) or not isinstance(future, list) or len(operations) + len(future) > MAX_OPERATIONS:
        raise ValueError(f"每份轨迹最多支持 {MAX_OPERATIONS} 步编辑历史")
    operations = [dict(op) if isinstance(op, dict) else op for op in operations]
    future = [dict(op) if isinstance(op, dict) else op for op in future]
    snapshots = {}

    def archive(content):
        if content.sha256 not in snapshots:
            key, version = store_snapshot(content)
            # 清理范围仅限本次刚创建的 UUID 文件。已提交的历史快照不注册回滚。
            rollback.callback(snapshot_path(key).unlink, missing_ok=True)
            snapshots[content.sha256] = (key, version)
        return snapshots[content.sha256]

    for op in operations + future:
        if not isinstance(op, dict):
            raise ValueError("轨迹编辑步骤必须是有效的操作对象")
        if save and op.get("type") == "merge" and not op.get("merge_source"):
            other = read_trajectory(resolve_traj_path(str(op.get("file") or "")))
            if op.get("merge_sha256", other.sha256) != other.sha256:
                raise ValueError("合并轨迹已被替换，请重新选择")
            op["merge_source"], op["merge_sha256"] = archive(other)
    selection = {"start": 0.0, "end": frames[-1]["t"]}
    for op in operations:
        before = frames[-1]["t"]
        frames = edit_frames(frames, op, model_sha256=model_sha256)
        after = frames[-1]["t"]
        if op["type"] == "select":
            start, end = selection_bounds(frames, op)
            selection = {"start": start, "end": end}
        elif op.get("scope") == "selection" and op["type"] in RANGE_TOOLS:
            selection = {"start": float(op.get("start", 0)),
                         "end": min(after, float(op.get("end", before)) + after - before)}
        elif op["type"] == "delete":
            start = min(float(op.get("start", 0)), max(0.0, after - PLAYBACK_DT))
            selection = {"start": start, "end": min(after, start + float(op.get("transition", 1)))}
        else:
            selection = {"start": 0.0, "end": after}
    if opening and history:
        # 旧历史可能没有哈希，重算后的时间、关节和夹爪必须与真正可执行的帧相符。
        if len(frames) != len(data.frames) or any(
                a["t"] != b["t"] or a["pos"] != b["pos"] or a.get("gpos") != b.get("gpos")
                for a, b in zip(frames, data.frames)):
            raise ValueError("编辑历史重算结果与文件内容不一致")
    if save and future:
        # 保证保存在光标后的步骤也能按顺序重做，不能把坏历史写进可分发文件。
        redo = frames
        for op in future:
            redo = edit_frames(redo, op, model_sha256=model_sha256)
        del redo
    velocities(frames)
    saved = ""
    if save:
        if not source:
            source, source_sha256 = archive(original)
        path = make_traj_path(dest or name.removesuffix(".jsonl") + "_编辑")
        saved_history = {"v": 2, "source": source, "source_sha256": source_sha256,
                         "operations": operations + future, "cursor": len(operations)}
        writer = TrajectoryWriter(path, teach=(header or {}).get("teach", "soft"), mode="Position", n=6,
                                  prefix=frames, edit_history=saved_history,
                                  position_source="derived", gripper_source="derived",
                                  model_sha256=model_sha256, source_sha256=data.sha256)
        writer.close()
        saved = path.name
    channel = classify(frames)
    kind = "none" if channel.low is None and (saved or header.get("gripper_channel") == "none") else channel.kind
    result = _preview(data, frames, saved or name, operations, future, warning, selection, kind)
    if saved:
        result.update(file_sha256=writer.file_sha256, position_source="derived",
                      gripper_source="none" if kind == "none" else "derived")
    return result


def _preview(data, frames, name, operations, future, warning, selection, kind):
    header = data.header or {}
    count, duration = len(frames), frames[-1]["t"]
    stride = max(1, math.ceil((count-1)/2999))
    preview = frames[::stride]
    if preview[-1] is not frames[-1]:
        preview.append(frames[-1])
    return {"name": name, "channel": kind, "source_sha256": data.sha256, "duplicates": data.duplicates,
            "file_sha256": data.sha256,
            "position_source": header.get("position_source", "legacy"), "gripper_source": data.channel.source,
            "frames": preview, "count": count, "duration": duration,
            "editor_version": EDITOR_VERSION,
            "endpoint_hold": True,
            "operations": operations, "future": future, "history_warning": warning, "selection": selection,
            "teach": (header or {}).get("teach", ""), "preview_stride": stride,
            "max_speed_deg_s": max(abs(math.degrees(v)) for x in frames for v in x.get("vel", (0,)))}
