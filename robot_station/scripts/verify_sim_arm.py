"""单机离线自检，运行 python scripts/verify_sim_arm.py。只创建内存控制器。"""
from __future__ import annotations

import os
import sys
import tempfile
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))


def require(condition, message):
    if not condition:
        raise RuntimeError(message)


def verify(core):
    from robot_station.adapters.fafu_sim import FakeFafuController
    from robot_station.feedback import BRAKE, GRIP_TOL_DEG, JOINT_TOL_DEG

    cid = "verify-sim"
    core.add_client(cid)
    session = core.snapshot()["connection"]["session"]

    def command(kind, **fields):
        return core.handle({"t": kind, "cid": cid, "session": session, **fields})

    def accept(kind, **fields):
        answer = command(kind, **fields)
        require(answer and answer.get("ok") is True, f"{kind} 未获受理 {answer}")

    def wait_for(label, check, seconds=3.):
        seq, deadline = -1, time.monotonic() + seconds
        while time.monotonic() < deadline:
            command("touch")
            seq, snap = core.wait_snap(seq, .1)
            arm = snap["arm"]
            if arm["writer_error"] or snap["connection"]["session"] != session:
                raise RuntimeError(f"{label} 写入或连接异常 {arm['writer_error'] or arm['link_err']}")
            if check(arm, snap):
                return arm
        raise RuntimeError(f"{label} 未确认，{snap.get('cmd_err') or arm['joint_action'] or arm['gripper_action']}")

    fake = core.arm._robot
    require(isinstance(fake, FakeFafuController) and core.arm_kind() == "sim", "未加载指定的内存设备")
    require(fake.kwargs.get("auto_enable") is False, "模拟设备不应自动使能")
    initial = wait_for("初始姿态", lambda arm, _: arm["feedback_valid"] and arm["gripper_deg"] is not None)
    require(not initial["command_enabled"], "连接时已意外开放运动")
    accept("power", on=True)
    ready = wait_for("使能", lambda arm, _: arm["command_enabled"] and arm["gripper_authorized"])
    require(all(row["ok"] for row in ready["motors"]), "七轴反馈不完整")
    target = [8., 40., 40., 0., 0., 0.]
    accept("arm", q=target, speed=80.)
    joint = wait_for("六轴稳定到位", lambda arm, _: arm["joint_action"].get("status") == "confirmed")
    require(joint["feedback_valid"] and all(abs(a-b) <= JOINT_TOL_DEG for a, b in zip(
        target, joint["feedback_deg"], strict=True)), "关节到位与实测不符")

    accept("grip", open=False, effort=150)
    closed = wait_for("夹爪闭合", lambda arm, _: arm["gripper_action"].get("status") == "confirmed")
    goal, angle = closed["gripper_target_deg"], closed["gripper_deg"]
    require(closed["gripper_action"]["result"] == "at_angle" and closed["gripper_open"] is False
            and abs(angle-goal) <= GRIP_TOL_DEG and initial["gripper_deg"] > angle, "夹爪终点证据不完整")
    x0 = closed["ee_m"][0]
    accept("cart", dxyz=[.02, 0., 0.], drpy=[0.]*3)
    wait_for("笛卡尔位移", lambda arm, _: arm["ee_m"] is not None and arm["ee_m"][0] > x0+.005)
    accept("e", reason="sim self-check")
    old_request = command("arm", q=target, speed=20.)
    require(old_request and old_request.get("ok") is False, "急停后的旧会话仍能发起普通运动")
    previous = session
    session = core.snapshot()["connection"]["session"]
    require(session and session != previous, "急停未撤销旧会话")
    stopped = wait_for("急停锁存及制动模式", lambda arm, snap: snap["safety"] == "ESTOP_LATCHED"
                       and arm["brake_confirmed"] is True and not arm["command_enabled"])
    modes = {m["id"]: m["mode_code"] for m in stopped["motors"] if m["ok"]}
    require(modes == {i: BRAKE for i in range(1, 8)}, f"制动模式回读不一致 {modes}")
    result = command("arm", q=target, speed=20.)
    require(result and result.get("ok") is False, "急停后仍接受普通运动")
    require("servo_j" in fake.calls and "brake" in fake.calls and "emergency_stop" not in fake.calls,
            "模拟下发路径不符合预期")
    print(f"仿真自检通过。六轴到位，M7 目标 {goal:g}°、实测 {angle:g}°，笛卡尔位移已观察。")
    print("七轴制动模式已回读，急停后普通运动被拒绝。未连接真机，未验证物理制动或抓取。")


def main():
    from robot_station.config import StationConfig
    from robot_station.motion import MotionCore
    from robot_station.serial_guard import live_serial_allowed

    if live_serial_allowed():
        print("请在未开放真机串口的环境运行仿真自检。", file=sys.stderr)
        return 2
    name = "STATION_RECORDINGS_DIR"
    previous = os.environ.get(name)
    try:
        with tempfile.TemporaryDirectory(prefix="station-sim-") as temp:
            os.environ[name] = temp
            core = MotionCore(StationConfig(arm="sim", camera="mock", open_browser=False))
            try:
                core.start()
                verify(core)
            finally:
                core.stop()
    except (OSError, ValueError, RuntimeError) as exc:
        print(f"仿真自检失败，{exc}", file=sys.stderr)
        return 1
    finally:
        if previous is None:
            os.environ.pop(name, None)
        else:
            os.environ[name] = previous
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
