"""独立检查每个字段从总线缓存到快照、TCP 缓存和二进制帧的有效时间。"""
import unittest
from dataclasses import replace
from unittest.mock import patch

from robot_station.bridge import MotionClient
from robot_station.feedback import MotorSample
from robot_station.telem import pack_telem, unpack_telem
from robot_station.world import ArmSnap, World


def bench_world(t=100.0):
    q = [10., 20., 30., 40., 50., 60.]
    samples = {mid: MotorSample(mid, "test/1", t, 10, angle, 0, mid, 0, (30,) * 5, (10,) * 5)
               for mid, angle in enumerate(q + [75.0], 1)}
    motors = [{"id": mid, "name": f"M{mid}", "mode": "position", "fault": 0, "fault_text": "正常",
               "online": True, "ok": True, **m.wire()} for mid, m in samples.items()]
    arm = ArmSnap(online=True, enabled=True, command_enabled=True, gripper_authorized=True, samples=samples,
                  feedback_deg=q, q_deg=q, target_deg=[1]*6, tau_raw=list(range(1, 7)), gripper_deg=75,
                  gripper_target_deg=8, gripper_open=True, gripper_moving=False, gripper_tau_raw=7,
                  grip_confirmed=True, motors=motors, ok=[True]*6, ee_m=[0, 0, .4], ee_rpy_deg=[0, 0, 0])
    return World(seq=1, arm=arm, t_mono=t)


class FeedbackFreshnessTests(unittest.TestCase):
    def setUp(self):
        self.world = bench_world()

    def change(self, mid, **fields):
        sample = self.world.arm.samples[mid] = replace(self.world.arm.samples[mid], **fields)
        self.world.arm.motors[mid - 1].update(sample.wire())

    def read(self, now=100.03):
        with patch("robot_station.world.control_now", return_value=now):
            return self.world.as_dict()["arm"]

    def test_disconnect_immediately_invalidates_old_values_but_keeps_the_targets(self):
        self.world.arm.online = False
        self.world.arm.brake_confirmed = True
        a = self.read()
        for key in ("enabled", "command_enabled", "gripper_authorized", "feedback_valid"):
            self.assertFalse(a[key], key)
        for key in ("feedback_deg", "gripper_open", "gripper_deg", "gripper_moving", "moving",
                    "gripper_tau_raw", "ee_m", "grip_confirmed", "brake_confirmed"):
            self.assertIsNone(a[key], key)
        self.assertEqual(a["target_deg"], [1]*6)
        self.assertEqual(a["gripper_target_deg"], 8)
        self.assertEqual(a["tau_raw"], [None]*6)
        self.assertFalse(any(a["ok"]))
        for row in a["motors"]:
            for key in ("position_deg", "velocity_deg_s", "torque_raw", "mode_code", "fault"):
                self.assertIsNone(row[key], key)
            self.assertFalse(row["online"] or row["ok"])

    def test_old_position_stops_only_the_affected_feedback(self):
        self.change(2, ages_ms=(5, 231, 5, 5, 5))
        a = self.read()
        self.assertFalse(a["feedback_valid"] or a["command_enabled"] or a["enabled"])
        self.assertIsNone(a["motors"][1]["position_deg"])
        self.assertIsNone(a["ee_m"])
        self.assertEqual(a["motors"][0]["position_deg"], 10)
        self.assertEqual(a["motors"][1]["torque_raw"], 2)
        self.assertEqual(a["gripper_deg"], 75)
        self.assertEqual(self.world.arm.motors[1]["position_deg"], 20)

    def test_stale_gripper_velocity_does_not_forge_endpoint_or_invalidate_six_joints(self):
        self.change(7, ages_ms=(3, 5, 225, 5, 5))
        a = self.read()
        self.assertTrue(a["command_enabled"] and a["feedback_valid"])
        self.assertEqual(a["gripper_deg"], 75)
        self.assertFalse(a["gripper_authorized"])
        for key in ("gripper_moving", "grip_confirmed", "gripper_open"):
            self.assertIsNone(a[key], key)

    def test_old_gripper_sample_does_not_erase_current_arm_feedback(self):
        self.change(7, observed_s=99.)
        a = self.read()
        self.assertTrue(a["enabled"])
        self.assertEqual(a["feedback_deg"], self.world.arm.q_deg)
        self.assertIsNone(a["gripper_deg"])
        self.assertFalse(a["motors"][-1]["online"])

    def test_stale_torque_and_fault_never_become_zero_or_healthy(self):
        self.change(4, ages_ms=(5, 5, 5, 238, 238))
        a = self.read()
        self.assertEqual(a["feedback_deg"], self.world.arm.q_deg)
        self.assertFalse(a["enabled"] or a["ok"][3])
        self.assertIsNone(a["tau_raw"][3])
        self.assertIsNone(a["motors"][3]["fault"])
        self.assertEqual(a["motors"][3]["fault_text"], "未知")

    def test_impossible_timestamp_or_missing_sample_blocks_command(self):
        self.change(1, observed_s=101.)
        self.assertFalse(self.read()["command_enabled"])
        self.world.arm.samples.clear()
        self.world.t_mono = 0
        a = self.read()
        self.assertFalse(a["command_enabled"] or a["enabled"] or a["feedback_valid"])

    def test_brake_confirmation_does_not_outlive_actual_mode(self):
        self.world.arm.brake_confirmed = True
        for mid in range(1, 8):
            self.change(mid, mode=15)
        self.assertTrue(self.read()["brake_confirmed"])
        self.change(2, mode=10)
        self.assertIsNot(self.read()["brake_confirmed"], True)
        self.assertIsNone(self.read(101)["brake_confirmed"])

    def test_binary_unknown_motion_and_disconnection_clear_old_angles(self):
        data = {"arm": {"online": False, "feedback_deg": [9]*6, "feedback_valid": True,
                "moving": None, "enabled": True, "gripper_open": True, "gripper_deg": 0, "ee_m": [1]*3}}
        a = unpack_telem(pack_telem(data))["arm"]
        self.assertFalse(a["feedback_valid"] or a["enabled"])
        for key in ("moving", "gripper_deg", "gripper_open", "ee_m", "feedback_deg"):
            self.assertIsNone(a[key])

    def test_bridge_ages_individual_motor_fields_even_without_new_tcp_data(self):
        client = MotionClient("127.0.0.1", 9470)
        with patch("robot_station.world.control_now", return_value=100.01):
            initial = self.world.as_dict()
        client._apply_json({"t": "snap", "d": initial})
        with patch("robot_station.bridge.time.time", return_value=initial["sample_time"]+.26):
            for snap in (client.latest(), client.wait_snap(-1, 0)[1]):
                a = snap["arm"]
                self.assertFalse(a["enabled"] or a["command_enabled"] or a["gripper_authorized"])
                self.assertIsNone(a["feedback_deg"])
                self.assertIsNone(a["gripper_deg"])
                self.assertEqual(a["tau_raw"], [None]*6)
        self.assertTrue(initial["arm"]["command_enabled"])
