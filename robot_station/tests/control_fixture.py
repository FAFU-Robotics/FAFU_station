"""可重复的离线时间与设备记录。测试不启用串口，也不依赖主机睡眠精度。"""
from __future__ import annotations

import math
import time
import unittest
from unittest.mock import patch

from robot_station.adapters.fafu_arm import FafuArm
from robot_station.adapters.fafu_sim import FakeFafuController
from robot_station.traj import TrajectoryWriter
from robot_station.trajectory_playback import approach_speed, prepare_file
from tests.test_traj import recordings_tmpdir


class TestClock:
    def __init__(self):
        self.t = time.monotonic()

    def monotonic(self):
        return self.t

    def __getattr__(self, key):
        return getattr(time, key)


class ControlFixture(unittest.TestCase):
    def setUp(self):
        self.store = recordings_tmpdir()
        self.tmp = self.store.__enter__()
        self.addCleanup(self.store.__exit__, None, None, None)
        self.clock = TestClock()
        self.device_setup()
        self.fake = self.arm._robot
        self.addCleanup(self.arm.stop)
        self.assertIsNone(self.arm.set_powered(True))
        self.fake.teleport([0.0]*6, is_radians=True)
        self.sent = []
        self.grips = []
        for name in ("robot_station.adapters.fafu_arm.control_now", "robot_station.safety.control_now",
                     "robot_station.motion.control_now", "robot_station.world.control_now"):
            p = patch(name, self.clock.monotonic)
            p.start()
            self.addCleanup(p.stop)
        self.wrap_device()

    def device_setup(self):
        self.arm = FafuArm(allow_motion=True, controller_cls=FakeFafuController)
        self.arm.start()

    def wrap_device(self):
        servo = self.fake.servo_j

        def tracked(q):
            sent = servo(q)
            if sent:
                self.sent.append((self.clock.t, list(map(math.degrees, q))))
            return sent

        self.fake.servo_j = tracked

        def track(fn):
            def wrapped(*args, **kwargs):
                result = fn(*args, **kwargs)
                self.grips.append((self.clock.t, self.fake._grip_tgt_deg, kwargs["effort"]))
                return result
            return wrapped

        for key in ("open_gripper", "close_gripper", "gripper_control"):
            setattr(self.fake, key, track(getattr(self.fake, key)))

    def path(self, name="demo", *, start=0, end=5, seconds=0.5, grip=None):
        rows = [{"t": 0.0, "pos": [math.radians(start)]+[0]*5},
                {"t": seconds, "pos": [math.radians(end)]+[0]*5}]
        if grip:
            for q, row in zip(grip, rows):
                row["gpos"] = math.radians(q)
        path = self.tmp/(name+".jsonl")
        w = TrajectoryWriter(path, teach="soft", mode="Position", n=6, prefix=rows)
        w.close()
        return path

    def replay(self, path, rate=1, speed=20):
        prepared = prepare_file(path, self.arm.path_spec(), rate=rate)
        self.assertIsNone(self.arm.replay_prepared(prepared, rate, approach_speed(speed), "example"))
        return prepared

    def step(self, dt):
        self.arm.servo(dt)

    def pump(self, ticks, dt=0.01):
        for _ in range(ticks):
            self.clock.t += dt
            self.step(dt)

    def until(self, check, ticks=400):
        for _ in range(ticks):
            if check():
                return
            self.pump(1)
        self.fail(f"条件未满足 {self.arm._writer_err} {self.arm._replay_result} {self.arm.poll().gripper_action}")


class ProgramFixture(ControlFixture):
    def device_setup(self):
        from robot_station.motion import MotionCore
        from robot_station.config import StationConfig
        self.core = MotionCore(StationConfig(arm="sim", camera="mock"))
        self.arm = self.core.arm
        self.arm.start()
        self.core.add_client("operator")
        self.addCleanup(self.core.stop)

    def step(self, dt):
        self.core.on_touch("operator")
        self.core._step(self.clock.t, dt)

    def command(self, action, **payload):
        return self.core.handle({"t": "workbench", "cid": "operator", "action": action, **payload})

    def accepted(self, action, **payload):
        ack = self.command(action, **payload)
        self.assertTrue(ack["ok"], ack)
        return ack.get("data")

    def refused_program(self, script):
        from robot_station.programs import parse_script
        reply = self.command("run", nodes=parse_script(script))
        if not reply["ok"]:
            reason = reply["error"]
        else:
            worker = self.core._prepare_th
            self.assertIsNotNone(worker)
            worker.join(3)
            self.assertFalse(worker.is_alive())
            self.assertEqual(self.core.program.status, "error", reply)
            reason = self.core.program.error
        self.assertFalse(self.core.program.active)
        self.assertFalse(self.sent or self.grips)
        return reason

    def program(self, script, *, single=False, **payload):
        from robot_station.programs import parse_script
        nodes = parse_script(script) if isinstance(script, str) else script
        self.accepted("step" if single else "run", nodes=nodes, **payload)
        if self.core._prepare_th:
            self.core._prepare_th.join(timeout=5)
            self.assertFalse(self.core._prepare_th.is_alive())
        self.assertEqual(self.core.program.status, "running", self.core.program.error)
        return self.core.program
