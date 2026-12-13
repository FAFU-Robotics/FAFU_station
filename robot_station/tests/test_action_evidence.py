"""不依赖 UI 显示值、目标缓存或回放布尔标志的动作结果测试。"""
import math
import unittest
from dataclasses import replace

from robot_station.action_evidence import StableWindow, joint_arrival
from robot_station.feedback import MotorSample, mode_rows
from tests.control_fixture import ControlFixture


class WindowTests(unittest.TestCase):
    def sample(self, now, seq, *, error=0.75, speed=1.8, age=0):
        return {i: MotorSample(i, "bench/1", now, 10, error, speed, 0, 0, (seq,)*5, (age,)*5)
                for i in range(1, 7)}

    def test_age_crossing_after_capture_keeps_field_names_and_unknown_time_separate(self):
        sample = replace(self.sample(1., 9)[1], motor_id=7, ages_ms=(249., 0., 249., 249., 249.))
        self.assertEqual(sample.problem(1.), "")
        self.assertEqual(replace(sample, ages_ms=(250.,)*5).problem(1.), "")
        for position, expected in [(0., ("mode", "velocity", "torque", "fault")),
                                   (249., ("mode", "position", "velocity", "torque", "fault"))]:
            row = replace(sample, ages_ms=(249., position, 249., 249., 249.))
            message = "，".join(field + " 已过期" for field in expected)
            self.assertEqual(row.problem(1.002), message)
            self.assertEqual(mode_rows({7: row}, [7], 10, now=1.002)[7]["reason"], message)
        self.assertEqual(sample.problem(.999), "反馈时刻未知")
        self.assertIn("position 时刻未知", replace(sample, ages_ms=(0., None, 0., 0., 0.)).problem(1.))

    def test_c08_distinct_feedback_full_window_and_boundaries(self):
        window = StableWindow()

        def ready(now, seq, **kw):
            return joint_arrival(window, self.sample(now, seq, **kw), [0]*6, now, 0)

        self.assertFalse(ready(0.00, 1))
        self.assertFalse(ready(0.06, 1))
        self.assertFalse(ready(0.07, 2, error=0.751))
        self.assertFalse(ready(0.08, 3))
        self.assertFalse(ready(0.12, 4, speed=1.801))
        self.assertFalse(ready(0.13, 5))
        self.assertFalse(ready(0.179, 6))
        self.assertTrue(ready(0.18, 7))
        self.assertFalse(ready(0.6, 8))
        self.assertFalse(ready(0.7, 9, age=250.1))
        self.assertEqual(window.count, 0)
        self.assertFalse(ready(0.8, 10, age=250))
        self.assertTrue(ready(0.85, 11, age=250))

    def test_c08_invalid_clock_and_wrong_slot_do_not_confirm(self):
        sample = self.sample(2, 1)[1]
        for bad in (math.inf, math.nan, -1.0, 1.99, True):
            with self.subTest(now=bad):
                self.assertTrue(sample.problem(bad))
        for fields in (dict(observed_s=math.nan), dict(observed_s=math.inf), dict(observed_s=-1),
                       dict(ages_ms=(0, math.nan, 0, 0, 0)), dict(ages_ms=(0, -1, 0, 0, 0)),
                       dict(ages_ms=(0,)), dict(seq=(0,)*5), dict(source=""), dict(fault=None)):
            with self.subTest(fields=fields):
                self.assertTrue(replace(sample, **fields).problem(2))
        w = StableWindow()
        for t, seq in ((1, 1), (1.1, 2)):
            samples = self.sample(t, seq)
            samples[6] = samples[5]
            self.assertFalse(joint_arrival(w, samples, [0]*6, t, 0))
        self.assertEqual(w.count, 0)

    def test_c01_confirmation_requires_the_right_axis_and_current_readback(self):
        before = self.sample(2, 1)
        current = self.sample(2.01, 2)
        current[2] = replace(current[2], observed_s=1.75)
        current[3] = replace(current[3], observed_s=2.03)
        current[4] = current[5]
        del before[5]
        current[6] = replace(current[6], fault=42)
        rows = mode_rows(current, range(1, 7), 10, now=2.02, sent=True, previous=before)
        self.assertEqual([r["status"] for r in rows.values()],
                         ["confirmed", "unknown", "unknown", "unknown", "unknown", "failed"])
        self.assertAlmostEqual(rows[1]["age_ms"], 10)
        self.assertEqual(rows[1]["checked_at"], 2.02)

    def test_c08_slowest_axis_and_source_change(self):
        w = StableWindow()
        samples = self.sample(1, 1)
        joint_arrival(w, samples, [0]*6, 1, 1)
        next_samples = self.sample(1.08, 2)
        next_samples[2] = samples[2]
        self.assertFalse(joint_arrival(w, next_samples, [0]*6, 1.08, 1))
        next_samples[2] = replace(samples[2], source="bench/2", seq=(3,)*5)
        with self.assertRaisesRegex(ValueError, "来源"):
            joint_arrival(w, next_samples, [0]*6, 1.09, 1)


class MotionEvidenceTests(ControlFixture):
    def test_c10_actual_movej_approach_and_replay_speed(self):
        self.fake.teleport([math.radians(1.35)]+[0.0]*5, is_radians=True)
        path = self.path(start=0.35, end=1.35, seconds=0.20)
        for scale in (0.10, 0.25, 1.0):
            with self.subTest(scale=scale):
                initial = math.degrees(self.fake.q_rad[0])
                self.sent.clear()
                self.assertIsNone(self.arm.run_path([[0]*6], 5*scale))
                self.until(lambda: not self.arm.is_homing)
                if initial:
                    self.assertAlmostEqual(len(self.sent)*0.01, initial/(5*scale), delta=0.011)
                # 上面独立测量插补时长。确认等待不属于接近或播放时间。
                self.assertEqual(self.arm.poll().joint_action["status"], "confirming")
                self.until(lambda: self.arm.poll().joint_action.get("status") == "confirmed")
                self.sent.clear()
                self.replay(path, rate=0.5*scale, speed=5*scale)
                self.until(lambda: self.arm._replay.phase == "settling")
                approach = len(self.sent)*0.01
                self.assertAlmostEqual(approach, 0.35/(5*0.35*scale), delta=0.011)
                self.assertAlmostEqual(self.sent[0][1][0], 5*0.35*scale*0.01, places=8)
                self.until(lambda: self.arm._replay.phase == "playing")
                first = self.sent[-1]
                self.until(lambda: self.arm._replay.phase == "confirming", 600)
                last = self.sent[-1]
                seconds = last[0]-first[0]
                self.assertAlmostEqual(seconds, 0.2/(0.5*scale), delta=0.011)
                self.assertAlmostEqual((last[1][0]-first[1][0])/seconds, 2.5*scale, delta=0.001)
                self.until(lambda: not self.arm.is_replaying)
                self.assertEqual(self.arm._replay_result["status"], "completed")
                print("scale", scale, "approach", round(approach, 4), "play", round(seconds, 4))

    def test_c03_c04_high_torque_without_progress_cannot_confirm(self):
        self.fake._step_gripper = lambda dt: None
        self.assertIsNone(self.arm.set_gripper_open(False, effort=300))
        self.pump(1)
        self.fake.gripper_torque_raw = -300
        self.pump(40)
        snap = self.arm.poll()
        self.assertEqual(snap.gripper_deg, 75)
        self.assertEqual(snap.gripper_target_deg, 8)
        self.assertEqual(snap.gripper_action["result"], "stalled")
        self.assertEqual(snap.gripper_action["status"], "failed")
        self.assertFalse(snap.command_enabled)

    def test_c04_existing_load_is_not_new_contact(self):
        self.fake._step_gripper = lambda dt: None
        self.fake.gripper_torque_raw = 250
        self.arm.set_gripper_open(False, effort=300)
        self.pump(1)
        self.fake.gripper_deg = 40
        self.pump(40)
        self.assertEqual(self.arm.poll().gripper_action["result"], "preloaded")

    def test_c04_contact_result_does_not_assert_a_grasp(self):
        self.arm.set_gripper_open(False, effort=300)
        self.pump(10)
        self.fake._step_gripper = lambda dt: None
        self.fake.gripper_torque_raw = -270
        self.pump(25)
        self.assertEqual(self.arm.poll().gripper_action["status"], "sent")
        self.pump(10)
        snap = self.arm.poll()
        self.assertEqual(snap.gripper_action["result"], "contact")
        self.assertIsNone(snap.grip_confirmed)
        self.assertGreater(snap.gripper_deg, 60)

    def test_c05_m7_loss_before_close_and_after_send(self):
        self.fake._missing_motors = [7]
        self.assertIn("M7", self.arm.set_gripper_open(False))
        self.pump(4)
        self.assertFalse(self.grips)
        self.fake._missing_motors = []
        self.assertIsNone(self.arm.set_gripper_open(False))
        self.pump(1)
        self.fake._missing_motors = [7]
        self.pump(5)
        snap = self.arm.poll()
        self.assertTrue(snap.online)
        self.assertTrue(snap.enabled)
        self.assertFalse(snap.command_enabled)
        self.assertEqual(snap.gripper_action["status"], "unknown")
        self.assertIsNone(snap.gripper_open)
        self.assertIn("M7", snap.writer_error)
        self.assertEqual(len(self.grips), 1)

    def test_c06_m7_loss_during_approach_stops_before_play(self):
        self.replay(self.path(start=5, grip=[75, 8]))
        self.pump(5)
        self.fake._missing_motors = [7]
        self.pump(5)
        self.assertEqual(self.arm._replay_result["status"], "failed")
        self.assertFalse(self.grips)
        self.assertEqual(len(self.sent), 5)

    def test_c08_unreached_replay_endpoint_cannot_succeed(self):
        self.replay(self.path())
        self.until(lambda: self.arm._replay.phase == "playing")
        self.fake.servo_j = lambda q: True
        self.pump(80)
        self.assertEqual(self.arm._replay.phase, "confirming")
        self.assertEqual(self.arm._replay_result["status"], "running")
        self.pump(200)
        self.assertEqual(self.arm._replay_result["status"], "failed")
        self.assertIn("超时", self.arm._writer_err)

    def test_c08_m7_unreached_blocks_final_confirmation(self):
        self.fake._step_gripper = lambda dt: None
        self.replay(self.path(grip=[75, 8]))
        self.pump(140)
        self.assertTrue(self.arm.is_replaying)
        self.assertEqual(self.arm._replay.phase, "wait_gripper")
        self.assertAlmostEqual(self.sent[-1][1][0], 5)
        self.assertAlmostEqual(self.grips[-1][1], 8)
        self.assertEqual(self.fake.gripper_deg, 75)
        self.pump(1550)
        self.assertEqual(self.arm._replay_result["status"], "failed")

    def test_c11_pause_mid_replay_observes_checkpoint_not_frame_zero(self):
        self.replay(self.path(start=0.5))
        self.until(lambda: self.arm._replay.cursor >= 0.2)
        previous = self.arm._replay.cursor
        q = self.sent[-1][1][0]
        self.assertIsNone(self.arm.interrupt(pause=True))
        self.assertEqual(self.arm._interruption["status"], "stopping")
        self.pump(20)
        self.assertEqual(self.arm._interruption["status"], "confirmed")
        self.assertEqual(self.arm._replay.cursor, previous)
        self.assertAlmostEqual(self.sent[-1][1][0], q)
        self.clock.t += 5000
        self.assertIsNone(self.arm.resume_replay("example"))
        self.pump(1)
        self.assertGreater(self.sent[-1][1][0], q)
        self.until(lambda: not self.arm.is_replaying)
        self.assertEqual(self.arm._replay_result["status"], "completed")

    def test_c11_cancel_m7_freezes_plant_and_blocks_ambiguous_resume(self):
        self.replay(self.path(grip=[75, 8]))
        self.until(lambda: self.fake.gripper_deg < 65)
        q = self.fake.gripper_deg
        self.assertIsNone(self.arm.interrupt(pause=True))
        self.pump(120)
        self.assertAlmostEqual(self.fake.gripper_deg, q)
        self.assertAlmostEqual(self.fake._grip_tgt_deg, q)
        self.assertEqual(self.arm._interruption["gripper"], "cancelled")
        self.assertEqual(self.arm._interruption["status"], "confirmed")
        self.assertIsNotNone(self.arm.resume_replay("example"))

    def test_c11_cancel_failure_blocks_enable_and_motion(self):
        self.arm.set_gripper_open(False)
        self.pump(1)
        self.fake.cancel_gripper = lambda: False
        self.assertIn("未确认", self.arm.interrupt())
        self.assertEqual(self.arm.poll().interruption["status"], "unknown")
        self.assertIsNotNone(self.arm.set_powered(True))
        self.assertIsNotNone(self.arm.run_path([[1, 0, 0, 0, 0, 0]], 10))
        self.assertEqual(len(self.grips), 1)
