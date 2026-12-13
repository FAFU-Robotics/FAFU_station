from __future__ import annotations

import time
import unittest
from types import SimpleNamespace
from unittest.mock import patch

from robot_station.adapters.fafu_sim import FakeFafuController
from robot_station.config import StationConfig
from robot_station.motion import MotionCore
from robot_station.service import WebFront


class ServoOptsSimTests(unittest.TestCase):
    def test_servo_j_lands_this_tick(self) -> None:
        FakeFafuController.last = None
        fake = FakeFafuController("sim://fake", allow_motion=True, auto_enable=False)
        fake.enable()
        fake.servo_start(SimpleNamespace(max_vel=1.5, max_step_rad=0.03, rate_hz=100.0))
        q = list(fake.q_rad)
        q[0] = q[0] + 1.0
        fake.servo_j(q)
        self.assertAlmostEqual(fake.q_rad[0], q[0], places=6)

    def test_impedance_scale_does_not_snap(self) -> None:
        fake = FakeFafuController("sim://fake", allow_motion=True, auto_enable=False)
        fake.enable()
        fake.set_speed_scale(0.35)
        fake.servo_start(SimpleNamespace(max_vel=10.0, max_step_rad=0.20, rate_hz=100.0))
        q = list(fake.q_rad)
        q[0] = q[0] + 1.0
        fake.servo_j(q)
        q0 = fake.q_rad[0]
        fake.step(0.01)
        dq = abs(fake.q_rad[0] - q0)
        self.assertGreater(dq, 0.01)
        self.assertLess(dq, 0.08)

    def test_move_j_still_interpolates(self) -> None:
        fake = FakeFafuController("sim://fake", allow_motion=True, auto_enable=False)
        fake.enable()
        goal = list(fake.q_rad)
        goal[0] = goal[0] + 1.0
        fake.move_j(goal, is_radians=True, speed=50, block=False)
        q0 = fake.q_rad[0]
        fake.step(0.01)
        self.assertGreater(abs(fake.q_rad[0] - q0), 1e-6)
        self.assertLess(abs(fake.q_rad[0] - goal[0]), 1.0)


class TickTimingTests(unittest.TestCase):
    def schedule(self, *, delay=0., busy=.001):
        """控制时钟与消息时钟分开。让第二次唤醒迟到或令第二拍占时过长。"""
        core = MotionCore(StationConfig(arm="sim", camera="mock", control_hz=100))
        timer = SimpleNamespace(t=0.)
        starts = []

        def step(now, dt):
            starts.append((timer.t, dt))
            timer.t += busy if len(starts) == 2 else .001
            if len(starts) == 4:
                core._stop.set()

        def wait(deadline):
            timer.t = max(timer.t, deadline) + (delay if len(starts) == 1 else 0.)

        with patch("robot_station.motion.time", SimpleNamespace(perf_counter=lambda: timer.t)), \
                patch("robot_station.motion._sleep_until", wait), patch.object(core, "_step", step):
            core._run_ticks()
        return starts

    def test_normal_ticks_do_not_drift_with_small_work_or_wakeup_jitter(self):
        starts = self.schedule(delay=.001)
        for (actual, _), expected in zip(starts, (0, .011, .020, .030), strict=True):
            self.assertAlmostEqual(actual, expected)

    def test_late_wakeup_does_not_batch_delayed_control_ticks(self):
        for delay in (.009, .012, .047):
            with self.subTest(delay=delay):
                starts = self.schedule(delay=delay)
                self.assertAlmostEqual(starts[1][1], .010 + delay)
                self.assertGreaterEqual(starts[2][0] - starts[1][0], .0059)
                self.assertAlmostEqual(starts[3][1], .010)

    def test_stalled_step_does_not_immediately_repeat_after_return(self):
        for busy in (.009, .015, .053):
            with self.subTest(busy=busy):
                starts = self.schedule(busy=busy)
                self.assertGreaterEqual(starts[2][0] - starts[1][0] - busy, .00499)
                self.assertAlmostEqual(starts[3][1], .010)

    def test_interval_overruns_are_distinct_from_arm_lock_misses(self):
        core = MotionCore(StationConfig(arm="sim", camera="mock", control_hz=50))
        self.addCleanup(core.stop)
        core.arm.start()

        def tick(t):
            with patch("robot_station.motion.control_now", return_value=t):
                core._step(t, .02)
            return core.snapshot()["control"]

        first = tick(1.)
        self.assertIsNone(first["interval_ms"])
        self.assertIsNone(first["max_interval_ms"])
        self.assertEqual(tick(1.03)["late_intervals"], 0)
        last = tick(1.075)
        self.assertEqual((last["ticks"], last["late_intervals"], last["skipped"]), (3, 1, 0))
        self.assertAlmostEqual(last["max_interval_ms"], 45.)
        with patch.object(core, "_arm_lock") as lock:
            lock.acquire.return_value = False
            blocked = tick(1.09)
            lock.acquire.assert_called_once_with(blocking=False)
            lock.release.assert_not_called()
        self.assertEqual((blocked["ticks"], blocked["late_intervals"], blocked["skipped"],
                          blocked["lock_misses"]), (3, 1, 1, 1))
        core._arm_switching = True
        switched = tick(1.11)
        self.assertEqual((switched["skipped"], switched["lock_misses"]), (2, 1))
        self.assertAlmostEqual(switched["interval_ms"], 45.)


class WaitSnapTests(unittest.TestCase):
    def test_wait_snap_advances_with_tick(self) -> None:
        core = MotionCore(
            StationConfig(arm="sim", open_browser=False, control_hz=50, telemetry_hz=50)
        )
        core.start()
        try:
            seq0, _ = core.wait_snap(-1, 0.4)
            seq1, snap = core.wait_snap(seq0, 0.4)
            self.assertGreater(seq1, seq0)
            self.assertEqual(snap["arm"]["backend"], "sim")
        finally:
            core.stop()

    def test_stream_error_lands_in_cmd_err(self) -> None:
        core = MotionCore(StationConfig(arm="sim", open_browser=False, control_hz=40))
        core.start()
        try:
            core.on_estop("test")
            ack = core.handle({"t": "cart", "cid": "a", "dxyz": [0.01, 0, 0], "drpy": [0, 0, 0],
                               "session":core.snapshot()["connection"]["session"]})
            self.assertFalse(ack.get("ok"))
            self.assertIn("急停", core.snapshot().get("cmd_err") or "")
        finally:
            core.stop()


class StreamSendTests(unittest.TestCase):
    def test_webfront_stream_does_not_wait_ack(self) -> None:
        front = WebFront(
            StationConfig(camera="mock", video_hz=1, camera_width=8, camera_height=8)
        )

        class FakeMotion:
            def __init__(self) -> None:
                self.sent: list[dict] = []
                self.called: list[dict] = []

            def latest(self):
                return {"connection": {"session": "web-session"}, "capabilities": {"control_protocol": 2}}

            def supports_control(self):
                from robot_station.connection import compatible_control
                return compatible_control(self.latest()["capabilities"])

            def send(self, msg: dict) -> bool:
                self.sent.append(msg)
                return True

            def call(self, msg: dict, timeout_s: float = 1.0) -> dict:
                self.called.append(msg)
                return {"t": "ack", "ok": True}

        front.motion = FakeMotion()  # type: ignore[assignment]
        front.clients.add("c")
        self.assertIsNone(front.on_cartesian("c", [0.001, 0.0, 0.0], [0.0, 0.0, 0.0], t0=12.5))
        self.assertEqual(front.motion.called, [])
        self.assertEqual(front.motion.sent[0]["t"], "cart")
        self.assertEqual(front.motion.sent[0]["session"], "web-session")
        self.assertEqual(front.motion.sent[0]["t0"], 12.5)
        self.assertIsNone(front.on_arm_targets("c", [0.0] * 6, 40.0, stream=True))
        self.assertTrue(front.motion.sent[-1].get("stream"))
        self.assertIsNone(front.on_teach("c", [0.0] * 6))
        self.assertEqual(front.motion.sent[-1]["t"], "teach")
        self.assertIsNone(front.on_arm_targets("c", [0.0] * 6, 40.0, stream=False))
        self.assertEqual(len(front.motion.called), 1)
        self.assertTrue(front.teleop_hot())
        n_sent = len(front.motion.sent)
        self.assertIsNone(
            front.on_cartesian_pose("c", [0.25, 0.0, 0.17], [0.0, 0.0, 0.0], 40.0)
        )
        self.assertEqual(len(front.motion.sent), n_sent)
        self.assertEqual(front.motion.called[-1]["t"], "cart_go")
        self.assertEqual(front.motion.called[-1]["speed"], 40.0)


class TickRateTests(unittest.TestCase):
    def test_control_tick_near_configured_hz(self) -> None:
        core = MotionCore(
            StationConfig(arm="sim", open_browser=False, control_hz=100, telemetry_hz=100)
        )
        core.start()
        try:
            time.sleep(0.05)
            seq0 = core.snapshot()["seq"]
            time.sleep(0.35)
            seq1 = core.snapshot()["seq"]
            hz = (seq1 - seq0) / 0.35
            self.assertGreater(hz, 55)
            self.assertLess(hz, 150)
        finally:
            core.stop()

    def test_mock_stream_lands_within_one_tick(self) -> None:
        core = MotionCore(
            StationConfig(arm="mock", open_browser=False, control_hz=100, telemetry_hz=100)
        )
        core.start()
        try:
            err = core.on_arm_targets("a", [40.0, 40.0, 40.0, 0.0, 0.0, 0.0], 40.0, stream=True)
            self.assertIsNone(err, err)
            time.sleep(0.03)
            self.assertAlmostEqual(core.snapshot()["arm"]["q_deg"][0], 40.0, places=1)
        finally:
            core.stop()

    def test_sim_stream_lands_within_one_tick(self) -> None:
        core = MotionCore(
            StationConfig(arm="sim", open_browser=False, control_hz=100, telemetry_hz=100)
        )
        core.start()
        self.assertIsNone(core.on_power("a", True))
        try:
            err = core.on_arm_targets("a", [20.0, 40.0, 40.0, 0.0, 0.0, 0.0], 40.0, stream=True)
            self.assertIsNone(err, err)
            time.sleep(0.05)
            self.assertAlmostEqual(core.snapshot()["arm"]["q_deg"][0], 20.0, places=1)
        finally:
            core.stop()

    def test_stream_echo_t0_lands_in_snapshot(self) -> None:
        core = MotionCore(
            StationConfig(arm="mock", open_browser=False, control_hz=100, telemetry_hz=100)
        )
        core.start()
        try:
            err = core.on_arm_targets(
                "a", [5.0, 40.0, 40.0, 0.0, 0.0, 0.0], 40.0, stream=True, t0=1234.5
            )
            self.assertIsNone(err, err)
            self.assertAlmostEqual(core.snapshot()["echo_t0"], 1234.5, places=2)
        finally:
            core.stop()


if __name__ == "__main__":
    unittest.main()
