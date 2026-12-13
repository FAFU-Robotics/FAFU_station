"""离线复查「回放、开爪、等待、闭合、回放」的分发顺序及原生数据包。

仅用于开发仓库，依赖与当前 SDK 配对的 CMake 内存串口模块。参数不提供物理端口入口。
"""
from __future__ import annotations

import argparse
import json
import math
import os
import shutil
import struct
import sys
import tempfile
import time
from pathlib import Path
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from robot_station.adapters.fafu_arm import import_fafu_sdk
from robot_station.asset_io import stable_reader
from robot_station.config import StationConfig
from robot_station.motion import MotionCore
from robot_station.programs import MAX_ASSET_BYTES, WorkbenchStore, asset_name
from robot_station.sdk_loader import file_hash, preflight
from robot_station.traj import resolve_traj_path
from robot_station.trajectory_data import MAX_BYTES, read_trajectory
from tests.native_device import load_test_stream, new_arm

CASES = ("normal", "offline_before", "offline_after", "position_only", "stalled",
         "preloaded", "contact", "timeout", "write_error")
MODEL = "fafu_baseV2.urdf"


def require(ok, detail):
    if not ok:
        raise RuntimeError(str(detail))


def copy_input(source, target, limit):
    require(source.is_file() and not source.is_symlink(), f"缺少普通文件 {source}")
    target.parent.mkdir(parents=True, exist_ok=True)
    with stable_reader(source, label="输入文件") as (src, size):
        require(size <= limit, f"输入文件过大 {source}")
        with target.open("xb") as output:
            shutil.copyfileobj(src, output)


def sample(folder):
    """没有现场文件时，构造时间短、两段关节目标不同的对照样本。"""
    for name, start, end in (("a.jsonl", 0, 2), ("b.jsonl", 2, -1)):
        with (folder / name).open("x", encoding="utf-8") as stream:
            for index in range(21):
                angle = start + (end - start) * index / 20
                row = {"t": index / 100, "pos": [math.radians(angle), 0, 0, 0, 0, 0], "gpos": 0}
                print(json.dumps(row), file=stream)
    store = WorkbenchStore(folder / "workspace")
    store.save("probe", [{"type": "replay", "file": "a.jsonl"},
                         {"type": "gripper", "open": True, "effort": 300},
                         {"type": "wait", "seconds": .5},
                         {"type": "gripper", "open": False, "effort": 300},
                         {"type": "replay", "file": "b.jsonl"}])


def prepare(folder, source, program):
    path = folder / "workspace/programs/probe.json"
    if source is None:
        sample(folder)
    else:
        copy_input(source / "workspace/programs" / (asset_name(program) + ".json"), path, MAX_ASSET_BYTES)
    nodes = WorkbenchStore(folder / "workspace").load("probe")["nodes"]
    require([n["type"] for n in nodes] == ["replay", "gripper", "wait", "gripper", "replay"],
            "仅支持五步作业，依次为回放、开爪、等待、闭合、回放")
    require(nodes[1]["open"] and not nodes[3]["open"] and "release_at" not in nodes[3]
            and nodes[2]["seconds"] >= .5 and nodes[1]["effort"] == nodes[3]["effort"] == 300,
            "此夹具要求开合 effort 均为 300、等待至少 0.5 秒且不要求持物")
    inputs = []
    for name in dict.fromkeys([nodes[0]["file"], nodes[4]["file"]]):
        require(Path(name).name == name and name == name.strip(), "需要录制根目录中的单个文件名")
        if source is not None:
            with patch.dict(os.environ, STATION_RECORDINGS_DIR=str(source)):
                copy_input(resolve_traj_path(name), folder / name, MAX_BYTES)
        data = read_trajectory(folder / name, packed=True)
        require(data.channel.kind == "flat", "此夹具要求两条路径均带完整平坦的 M7 通道")
        inputs.append({"file": name, "sha256": data.sha256, "frames": len(data.frames)})
    return nodes, {"synthetic": source is None, "program_sha256": file_hash(path), "paths": inputs}


def observe(core, fixture, case, nodes):
    core.add_client("probe")
    require(core.arm._robot.driver is fixture.driver and core.arm._robot.port == "memory-only"
            and not fixture.controls, "未注入内存驱动或连接时已产生写入")
    error = core.on_power("probe", True)
    require(error is None, error)
    ack = core.on_workbench("probe", {
        "action": "run", "session": core.snapshot()["connection"]["session"],
        "request_id": "probe-" + case, "name": "probe", "nodes": nodes,
    })
    require(ack["ok"], ack)
    cursor = None
    injected = False
    deadline = time.monotonic() + 90
    while time.monotonic() < deadline:
        core.on_touch("probe")
        snapshot = core.snapshot()
        job, action = snapshot["program"], snapshot["arm"]["gripper_action"]
        if job["status"] in ("completed", "error", "stopped"):
            require(cursor is not None and injected == (case != "normal"), (case, job))
            return job, action, cursor
        if cursor is None and job["completed"] == 2 and job["phase"] == "waiting":
            cursor = len(fixture.controls)
            if case == "offline_before":
                fixture.alter(7, {"silent": 1})
                injected = True
            elif case == "write_error":
                fixture.fail_next(7)
                injected = True
            elif case != "normal":
                fixture.alter(7, {"stuck": 1, "torque": -300 if case == "preloaded" else 0})
        if (cursor is not None and not injected and case != "normal" and job["completed"] == 3
                and action.get("id") == 2 and action.get("status") == "sent"):
            fixture.alter(7, {
                "offline_after": {"silent": 1}, "position_only": {"only_position": 1},
                "stalled": {"torque": -300}, "preloaded": {"position": 1500},
                "contact": {"position": 1500, "torque": -300}, "timeout": {},
            }[case])
            injected = True
        time.sleep(.005)
    raise TimeoutError("五步参考程序在 90 秒验证预算内未结束")


def verify(case, job, action, nodes, sent, cursor, events):
    steps = [row for row in events if row["event"] in ("dispatch", "verified")]
    pairs = [(row["event"], row["node"]) for row in steps]
    expected = [(event, node["id"]) for node in nodes for event in ("dispatch", "verified")]
    groups = [bytes.fromhex(h) for mid, h in sent if mid == 0x90]
    jaw = [struct.unpack_from("<hh", bytes.fromhex(h), 11) for mid, h in sent
           if mid == 7 and h.startswith("01000A0620")]
    require(groups and all(p[36:42] == b"\x00\x80" * 3 for p in groups), "六轴组写混入 M7")
    closing = [] if case in ("offline_before", "write_error") else [(300, 0)]
    require(jaw == [(0, 0), (300, 2916)] + closing, ("M7 帧", jaw))
    require(all(event["run"] == job["run_id"] for event in steps), "事件来自不同作业")
    # 速度和限矩可能变化。逐轴比对位置，连一次偏离等待起点的指令也必须记录。
    targets = [(i, struct.unpack_from("<h4xh4xh4xh4xh4xh", bytes.fromhex(h)))
               for i, (mid, h) in enumerate(sent) if mid == 0x90]
    anchor = next(q for index, q in reversed(targets) if index < cursor)
    positions = {q for index, q in targets if index >= cursor}
    interval = None
    if case == "normal":
        require(job["status"] == "completed" and job["completed"] == 5 and pairs == expected, (job, pairs))
        require(steps[7].get("result") == "closed_endpoint" and steps[7]["t"] < steps[8]["t"], steps)
        interval = round(1000 * (steps[8]["t"] - steps[7]["t"]), 3)
    else:
        require(job["status"] == "error" and job["error"] and job["completed"] == 3, job)
        require(pairs == expected[:6 if case == "offline_before" else 7], pairs)
        require(positions <= {anchor}, ("故障后关节目标偏离等待起点", anchor, list(positions)[:5]))
        if case in ("contact", "stalled", "preloaded"):
            require(action.get("result") == case, action)
        elif case in ("offline_before", "offline_after", "position_only"):
            require("已过期" in job["error"] and ("position 已过期" in job["error"]) == (case != "position_only"),
                    job["error"])
        else:
            require(("超时" if case == "timeout" else "发送失败") in job["error"], job["error"])
    return {"case": case, "steps": job["completed"], "error": job["error"], "run_id": job["run_id"],
            "events": pairs, "groups": len(groups), "m7": jaw, "post_wait_targets": len(positions),
            "confirm_to_dispatch_ms": interval}


def exercise(folder, case, nodes, native):
    pm, controller, stream = native
    with tempfile.TemporaryDirectory(prefix="job-", dir=folder) as work, patch.dict(
            os.environ, STATION_RECORDINGS_DIR=work):
        for path in folder.glob("*.jsonl"):
            shutil.copyfile(path, Path(work) / path.name)
        fixture = stream.Fixture()
        core = MotionCore(StationConfig(arm="sim", camera="mock", control_hz=100))
        core.arm = new_arm(pm, controller, fixture)
        try:
            core.start()
            job, action, cursor = observe(core, fixture, case, nodes)
            sent = fixture.controls
        finally:
            core.stop()
        require(not fixture.driver.is_open(), "内存驱动未正常关闭")
        require(not core._trace.dropped and not core._trace.last_error, "诊断事件不完整")
        logs = (Path(work) / "workspace/diagnostics").glob("*.jsonl")
        events = [json.loads(line) for path in sorted(logs) for line in path.read_text(encoding="utf-8").splitlines()]
        return verify(case, job, action, nodes, sent, cursor, events)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--offline", action="store_true", required=True, help="确认仅使用内存设备")
    parser.add_argument("--recordings", type=Path, help="录制目录，默认临时合成样本")
    parser.add_argument("--program", help="workspace/programs 下的程序名称，不带 .json")
    parser.add_argument("--case", choices=(*CASES, "all"), default="normal")
    args = parser.parse_args()
    if (args.recordings is None) != (args.program is None):
        parser.error("--recordings 和 --program 必须成对指定")
    with tempfile.TemporaryDirectory(prefix="gripper-probe-") as tmp:
        folder = Path(tmp)
        model = folder / "models" / MODEL
        copy_input(ROOT / "urdf" / MODEL, model, 4 * 1024 * 1024)
        with patch.dict(os.environ, STATION_ALLOW_LIVE_ARM="0", STATION_ARM_WATCH="0", STATION_CAMERA_WATCH="0",
                        STATION_RECORDINGS_DIR=tmp, STATION_URDF_DIR=str(model.parent)):
            nodes, info = prepare(folder, args.recordings, args.program)
            pm, controller = import_fafu_sdk()
            stream = load_test_stream()
            print(json.dumps({**info, "sdk": preflight(), "model_sha256": file_hash(model),
                              "memory_stream": stream.__file__, "stream_sha256": file_hash(Path(stream.__file__))},
                             ensure_ascii=False), flush=True)
            for case in (CASES if args.case == "all" else [args.case]):
                result = exercise(folder, case, nodes, (pm, controller, stream))
                print(json.dumps(result, ensure_ascii=False), flush=True)


if __name__ == "__main__":
    main()
