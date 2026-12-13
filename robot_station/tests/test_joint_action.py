"""末帧下发之后，目标仍在途，必须能停止并等待确认。"""
from unittest.mock import patch

from tests.control_fixture import ProgramFixture


class JointActionTests(ProgramFixture):
    def send_goal(self, target=3., speed=20.):
        request = {"t": "path", "cid": "operator", "speed": speed, "q": [[target, 0, 0, 0, 0, 0]]}
        result = self.core.handle(request)
        self.assertTrue(result["ok"], result)
        return result

    def test_manual_discrete_acks_identify_the_submitted_action_and_not_streams(self):
        ids = set()
        snap = self.arm.poll()
        for request in ({"t": "arm", "q": [3.,0.,0.,0.,0.,0.]},
                        {"t": "home"},
                        {"t": "cart_go", "xyz": snap.ee_m, "rpy": snap.ee_rpy_deg}):
            with self.subTest(operation=request["t"]):
                ack = self.core.handle({**request, "cid":"operator", "speed":20., "request_id":"manual"})
                self.assertTrue(ack["ok"], ack)
                self.assertEqual(ack["request_id"], "manual")
                self.assertEqual(ack.get("data", {}).get("joint_id"), self.arm.joint_receipt()["joint_id"])
                ids.add(ack["data"]["joint_id"])
        self.assertEqual(len(ids), 3)
        self.pump(50)
        result = self.core.handle({"t":"arm", "cid":"operator", "stream":True, "q":[0.]*6})
        self.assertTrue(result["ok"], result)
        self.assertNotIn("joint_id", result.get("data", {}))

    def test_manual_grip_cannot_reuse_identical_receipt(self):
        msg = {"t": "grip", "cid": "operator", "open": False, "effort": 150}
        first = self.core.handle(msg)
        self.assertTrue(first["ok"], first)
        self.until(lambda: self.arm.poll().gripper_action["status"] == "confirmed")
        with patch.object(self.arm, "set_gripper_open", return_value=None):
            reply = self.core.handle(msg)
        self.assertFalse(reply["ok"])
        self.assertNotIn("grip_id", reply)
        self.assertIn("夹爪动作编号", reply["error"])
        self.assertEqual(len(self.grips), 1)

    def test_receipt_is_not_measured_feedback_or_a_mutable_adapter_reference(self):
        ack = self.send_goal()
        receipt = self.arm.joint_receipt()
        self.assertEqual(receipt["joint_id"], ack["data"]["joint_id"])
        self.assertEqual(self.arm.poll().joint_action["status"], "queued")
        self.assertAlmostEqual(receipt["goal"][0], 3.)
        receipt["goal"][0] = 50.
        self.assertAlmostEqual(self.arm.joint_receipt()["goal"][0], 3.)
        self.assertAlmostEqual(self.arm.poll().feedback_deg[0], 0.)

    def stalled(self):
        self.fake._speed_scale = .1
        self.fake.step = lambda dt: None
        self.send_goal()
        self.pump(20)
        self.assertFalse(self.arm.poll().joint_path_active)
        self.assertAlmostEqual(self.sent[-1][1][0], 3.)
        self.assertEqual(self.arm.poll().feedback_deg[0], 0.)

    def test_stop_after_last_write_before_arrival(self):
        self.stalled()
        self.assertTrue(self.arm.has_motion_target())
        info = self.accepted("stop")["interruption"]
        self.assertEqual(info["status"], "stopping")
        self.pump(10)
        snap = self.arm.poll()
        self.assertEqual(snap.interruption["status"], "confirmed")
        self.assertEqual(snap.joint_action["status"], "interrupted")
        self.assertEqual(self.sent[-1][1][0], 0.)

    def test_stalled_manual_path_cannot_keep_writing_forever(self):
        self.stalled()
        self.pump(210)
        self.assertIn("到位超时", self.arm.poll().writer_error)
        before = len(self.sent)
        self.pump(10)
        self.assertEqual(len(self.sent), before)
        self.assertEqual(self.arm.poll().joint_action["status"], "failed")

    def test_new_program_must_not_take_over_an_unconfirmed_waypoint(self):
        self.stalled()
        ack = self.command("run", nodes=[{"id": "wait", "type": "wait", "seconds": .1}])
        self.assertFalse(ack["ok"], ack)
        self.assertIn("先停止当前动作", ack["error"])

    def test_mode_cannot_discard_an_inflight_goal_or_grip(self):
        self.send_goal()
        self.assertTrue(self.core.on_mode("operator", "Gravity"))
        self.assertTrue(self.arm.poll().joint_path_active)
        self.pump(60)
        self.assertIsNone(self.core.on_gripper("operator", False, None, 150))
        self.assertTrue(self.core.on_mode("operator", "Gravity"))
        self.assertEqual(self.arm.poll().ctrl_mode, "Position")

    def test_replaced_waypoint_cannot_confirm_earlier_request(self):
        first = self.send_goal()["data"]["joint_id"]
        self.pump(5)
        second = self.send_goal(-3.)["data"]["joint_id"]
        self.assertNotEqual(first, second)
        self.until(lambda: self.arm.poll().joint_action.get("status") == "confirmed")
        snap = self.arm.poll()
        event = self.core.snapshot()["arm"]["joint_action"]
        self.assertEqual(event["id"], second)
        self.assertEqual(event["status"], "confirmed")
        self.assertAlmostEqual(event["target_deg"][0], -3.)
        self.assertGreaterEqual(event["confirmed_at"] - event["sent_at"], .05 - 1.e-8)
        self.assertFalse(snap.motion_target)
        self.assertFalse(self.command("stop")["ok"])

    def test_drop_after_last_write_uses_measured_hold(self):
        self.stalled()
        self.core.drop_client("operator")
        self.pump(12)
        self.assertEqual(self.arm.poll().interruption.get("status"), "confirmed")
        self.assertEqual(self.sent[-1][1][0], 0.)
