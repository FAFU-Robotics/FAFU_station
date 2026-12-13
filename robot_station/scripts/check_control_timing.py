"""仅限离线。用临时合成轨迹测实际控制拍、模拟写入、停止和预检取消，不枚举或打开硬件。"""
from __future__ import annotations

import argparse
import json
import math
import os
import statistics
import sys
import tempfile
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))


def require(ok, detail):
    if not ok:
        raise RuntimeError(str(detail))


def stats(samples):
    periods = sorted((b - a) * 1000 for a, b in zip(samples, samples[1:]))
    if not periods:
        return {"count": len(samples)}
    return {"count": len(samples), "min_ms": round(periods[0], 3),
            "under_5ms": sum(t < 5 for t in periods), "mean_ms": round(statistics.mean(periods), 3),
            "p95_ms": round(periods[math.ceil(.95 * len(periods))-1], 3),
            "p99_ms": round(periods[math.ceil(.99 * len(periods))-1], 3),
            "max_ms": round(periods[-1], 3), "over_20ms": sum(t > 20 for t in periods)}


def peak_mib():
    if os.name != "nt":
        import resource
        divisor = 1024**2 if sys.platform == "darwin" else 1024
        return round(resource.getrusage(resource.RUSAGE_SELF).ru_maxrss/divisor, 2)
    import ctypes

    class Memory(ctypes.Structure):
        _fields_ = [("cb", ctypes.c_ulong), ("page_faults", ctypes.c_ulong),
                    ("peak", ctypes.c_size_t), ("other", ctypes.c_size_t * 7)]
    m = Memory()
    m.cb = ctypes.sizeof(m)
    if ctypes.windll.psapi.GetProcessMemoryInfo(ctypes.c_void_p(-1), ctypes.byref(m), m.cb):
        return round(m.peak/(1024**2), 2)
    return None


def write_trajectory(path, size, sign=1):
    with path.open("x", encoding="ascii", newline="\n") as stream:
        stream.write('{"v":2,"kind":"traj","gripper_channel":"none","n":6}\n')
        for i in range(size):
            q = sign * math.sin(2 * math.pi * i / min(600, size-1)) * .03
            stream.write('{"t":%.2f,"pos":[%.12f,0,0,0,0,0],"vel":[0,0,0,0,0,0]}\n' % (i/100, q))


def exercise(tmp, quick):
    from robot_station.adapters.fafu_sim import FakeFafuController
    from robot_station.config import StationConfig
    from robot_station.motion import MotionCore
    from robot_station.trajectory_data import MAX_FRAMES

    for name, size, sign in (("short", 6001, 1), ("follow", 81, -1), ("limit", MAX_FRAMES, 1)):
        write_trajectory(tmp / (name + ".jsonl"), size, sign)

    def replay(name):
        return {"type": "replay", "file": name + ".jsonl", "speed": 15, "rate": 1}

    core = MotionCore(StationConfig(arm="sim", camera="mock", arm_watch=False, camera_watch=False,
                                    arm_connect_on_start=False, control_hz=100, open_browser=False))
    require(core.arm.backend == "sim", "禁止非仿真后端")
    core.start()
    cid = "offline-timing"
    ticks, sent = [], []

    def until(condition, timeout=10):
        deadline = time.perf_counter() + timeout
        while not condition():
            core.on_touch(cid)
            require(time.perf_counter() < deadline, core.snapshot().get("program"))
            time.sleep(.005)

    def submit(*paths):
        result = core.handle({"t": "workbench", "action": "run", "cid": cid,
                              "session": core._connection_session, "name": "离线时序",
                              "nodes": [replay(p) for p in paths]})
        require(result and result.get("ok"), result)

    def wait_job(timeout):
        until(lambda: not core.program.active, timeout)
        job = core.program.snapshot()
        require(job["status"] == "completed", job)
        return job

    def checkpoint():
        return len(ticks), len(sent), core.snapshot()["control"]

    def measure(label, start, **data):
        tick_index, sent_index, before = start
        current = core.snapshot()["control"]
        changes = {key: current[key] - before[key] for key in ("skipped", "late_intervals", "lock_misses")}
        record = {"case": label, "ticks": stats(ticks[tick_index:]), "writes": stats(sent[sent_index:]),
                  **changes, "peak_mib": peak_mib(), **data}
        print(json.dumps(record, ensure_ascii=False), flush=True)

    def stop():
        response = core.handle({"t": "workbench", "action": "stop", "cid": cid,
                                "session": core._connection_session, "run_id": core.program.run_id})
        require(response.get("ok"), response)
        until(lambda: not core.program.active)
        require(core.program.status == "stopped" and
                core.arm.poll().interruption.get("status") == "confirmed", core.program.snapshot())

    try:
        robot = core.arm._robot
        require(isinstance(robot, FakeFafuController), "未加载内存设备")
        core.add_client(cid)
        # 只在禁用的内存设备上配置合成起始姿态。
        robot.teleport([0]*6, is_radians=True)
        require(core.on_power(cid, True) is None, "仿真使能失败")
        original_servo, original_send = core.arm.servo, robot.servo_j

        def tick(dt):
            original_servo(dt)
            ticks.append(time.perf_counter())

        def write(q):
            accepted = original_send(q)
            if accepted:
                sent.append(time.perf_counter())
            return accepted

        core.arm.servo, robot.servo_j = tick, write
        until(lambda: len(ticks) >= 10)
        print(json.dumps({"python": sys.version.split()[0], "backend": core.arm.backend,
                          "revision": core.world.code_rev, "model": core.arm.poll().model_sha256,
                          "control_hz": core.cfg.control_hz, "max_frames": MAX_FRAMES}), flush=True)

        for repeat in range(3):
            start_mark = checkpoint()
            submit("limit")
            until(lambda: len(ticks) >= start_mark[0]+20)
            require(core.program.status == "preparing", core.program.snapshot())
            start = time.perf_counter()
            core.on_estop("离线预检取消")
            accepted = time.perf_counter()
            count = len(sent)
            until(lambda: not any(thread and thread.is_alive()
                                  for thread in (core._prepare_th, core.arm._brake_th)))
            cancelled = time.perf_counter()
            until(lambda: len(ticks) > start_mark[0]+28)
            require(not core.gate.motion_allowed() and not core.program.active and
                    len(sent) == count, "锁存后有普通写入或旧作业复活")
            require(core.arm.poll().brake_confirmed, "未确认模拟制动模式")
            measure("cancel-precheck", start_mark, repeat=repeat+1,
                    latch_ms=round((accepted-start)*1000, 3),
                    cancel_and_simulated_mode_ms=round((cancelled-start)*1000, 3),
                    writes_after_latch=len(sent)-count)
            require(core.on_clear_estop(cid) is None, "无法重置仿真急停")
            require(core.on_power(cid, True) is None, "仿真重新授权失败")

        for name in ("limit", "short"):
            start_mark = checkpoint()
            started = time.perf_counter()
            finish = name == "short" and not quick
            if finish:
                submit(name, "follow")
            else:
                submit(name)
            until(lambda: core.program.status != "preparing", 90)
            require(core.program.status == "running", core.program.snapshot())
            measure("prepared-"+name, start_mark, elapsed_s=round(time.perf_counter()-started, 3))
            start_mark = checkpoint()
            if finish:
                result = wait_job(85)
                require(result["completed"] == 2 and len(sent)-start_mark[1] >= 5500, result)
            else:
                until(lambda: len(sent)-start_mark[1] >= 80)
                stop()
            measure("play-"+name, start_mark, result=core.program.status)
            require(not core._prepare_th.is_alive(), "准备线程仍在运行")

        # 停止/正常结束后交替启动不同实例，不能沿用前次文件、进度和完成信号。
        identities = set()
        for _ in range(3):
            submit("follow")
            job = wait_job(5)
            require(job["completed"] == 1, job)
            identities.add(job["run_id"])
        require(len(identities) == 3, "重复使用作业标识")
        require(core._tick_err_count == 0, "控制拍出现未处理异常")
        print(json.dumps({"restarts": len(identities), "control": core.snapshot()["control"]}), flush=True)
    finally:
        core.stop()
    require(not core._trace.dropped and not core._trace.last_error, "诊断记录丢失")
    require(core._tick_th is None and core.arm._robot is None, "旧线程或设备未释放")
    print("PASS: simulation only", flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="离线控制拍和预检取消检查")
    parser.add_argument("--quick", action="store_true", help="6001 帧也只播放开头，完整预检不省略")
    args = parser.parse_args()
    os.environ["STATION_ALLOW_LIVE_ARM"] = "0"
    os.environ["STATION_URDF_DIR"] = str(ROOT / "urdf")
    with tempfile.TemporaryDirectory(prefix="station-timing-") as name:
        os.environ["STATION_RECORDINGS_DIR"] = name
        exercise(Path(name), args.quick)
