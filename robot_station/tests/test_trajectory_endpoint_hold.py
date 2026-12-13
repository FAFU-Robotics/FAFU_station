from __future__ import annotations

from dataclasses import replace
import math
import unittest
from unittest.mock import patch

from robot_station.config import StationConfig
from robot_station.control_clock import now as control_now
from robot_station.motion import MotionCore, ENDPOINT_HOLD_TIMEOUT_S
from robot_station.traj import TrajectoryWriter, make_traj_path
from tests.test_traj import recordings_tmpdir
from tests.control_fixture import TestClock


class EndpointHoldTests(unittest.TestCase):
    def setUp(self):
        self.storage = recordings_tmpdir()
        self.storage.__enter__()
        self.core = MotionCore(StationConfig(arm="sim"))
        self.core.arm.start()
        self.core.arm.set_powered(True)
        self.core.add_client("operator")
        self.core.add_client("observer")
        snap = self.core.arm.poll()
        target = list(snap.q_deg)
        target[0] += 10
        self.target = target
        self.path = make_traj_path("endpoint")
        rows = [{"t":i/100,"pos":[math.radians(q) for q in target],
                 "gpos":math.radians(snap.gripper_deg),"vel":[0]*6} for i in range(101)]
        writer = TrajectoryWriter(self.path, teach="soft", mode="Position", n=6, prefix=rows)
        writer.close()
        self.original = self.path.read_bytes()
        self.presses = {}

    def tearDown(self):
        self.core.arm.stop()
        self.storage.__exit__(None, None, None)

    def command(self, action, owner="operator", token="press-1", **values):
        values.setdefault("press", self.presses.get(token))
        return self.core.on_workbench(owner, {"action":action,"file":self.path.name,"hold_id":token, **values})

    def begin(self, token="press-1"):
        reply = self.command("traj_endpoint", token=token)
        self.assertTrue(reply["ok"], reply)
        self.assertTrue(reply["data"]["active"])
        self.assertTrue(reply["data"]["pending"])
        self.assertFalse(self.core.arm.is_homing)
        self.presses[token] = reply["data"]["press"]
        active = self.command("traj_endpoint_touch", token=token)
        self.assertTrue(active["ok"], active)
        self.assertFalse(active["data"]["pending"])

    def test_releasing_device_after_source_change_cannot_write_even_a_hold(self):
        self.source_change_while_pressed("release")

    def test_stop_button_cannot_write_to_replacement_device(self):
        self.source_change_while_pressed("stop")

    def test_window_close_cannot_write_to_replacement_device(self):
        self.source_change_while_pressed("disconnect")

    def test_device_source_change_between_hold_inputs_invalidates_motion(self):
        self.source_change_while_pressed("tick")

    def source_change_while_pressed(self, action):
        self.begin()
        self.core._step(control_now(), .01)
        original = self.core.arm.poll
        serial = original().joint_serial

        def replaced():
            snap = original()
            snap.samples[1] = replace(snap.samples[1], source="another/arm")
            return snap

        with patch.object(self.core.arm, "poll", side_effect=replaced):
            if action == "release":
                self.assertFalse(self.command("traj_endpoint_stop")["ok"])
            elif action == "stop":
                reply = self.core.on_workbench("operator", {"action": "stop"})
                self.assertFalse(reply["ok"], reply)
            elif action == "disconnect":
                self.core.drop_client("operator")
            self.core._step(control_now(), .01)
        self.assertIsNone(self.core._endpoint_hold)
        self.assertEqual(original().joint_serial, serial)
        self.assertFalse(original().command_enabled)

    def test_release_stops_partial_motion_and_later_press_resumes(self):
        initial = self.core.arm.poll().q_deg[0]
        self.begin()
        self.core._step(control_now(), 0.1)
        partial = self.core.arm.poll().q_deg[0]
        self.assertGreater(partial, initial)
        self.assertLess(partial, self.target[0]-1)
        self.command("traj_endpoint_stop")
        for _ in range(20): self.core._step(control_now(), 0.02)
        self.assertAlmostEqual(self.core.arm.poll().q_deg[0], partial, delta=0.03)
        self.assertIsNone(self.core._endpoint_hold)
        self.begin("press-2")
        # 显式推进接收时钟。重复快照不能仅凭调用次数累计 50 ms 到位窗口。
        clock = TestClock()
        with patch("robot_station.motion.control_now", clock.monotonic), \
             patch("robot_station.adapters.fafu_arm.control_now", clock.monotonic), \
             patch("robot_station.safety.control_now", clock.monotonic):
            for _ in range(150):
                self.command("traj_endpoint_touch", token="press-2")
                self.core._step(clock.t, .01)
            self.assertIsNotNone(self.core._endpoint_hold)
            self.assertEqual(self.core.arm.poll().joint_action["status"], "confirming")
            for _ in range(8):
                clock.t += .01
                self.command("traj_endpoint_touch", token="press-2")
                self.core._step(clock.t, .01)
            self.assertEqual(self.core.arm.poll().joint_action["status"], "confirmed")
        self.assertIsNone(self.core._endpoint_hold)
        self.assertAlmostEqual(self.core.arm.poll().q_deg[0], self.target[0], delta=0.26)
        reached = self.command("traj_endpoint", token="press-3")
        self.assertTrue(reached["data"]["reached"])
        self.assertFalse(reached["data"]["active"])
        self.assertEqual(self.path.read_bytes(), self.original)

    def test_generic_touch_and_other_clients_cannot_keep_a_hold_alive(self):
        self.begin()
        for _ in range(5): self.core.on_touch("operator")
        other = self.command("traj_endpoint_touch", owner="observer")
        self.assertFalse(other["data"]["active"])
        self.core._step(self.core._endpoint_hold.touch+ENDPOINT_HOLD_TIMEOUT_S+0.001, 0.01)
        self.assertIsNone(self.core._endpoint_hold)
        self.assertFalse(self.core.arm.is_homing)
        self.assertFalse(self.command("traj_endpoint_touch")["data"]["active"])

    def test_disconnect_stops_owner_even_with_an_observer_connected(self):
        self.begin()
        self.core.drop_client("operator")
        self.assertIn("observer", self.core.clients)
        self.assertIsNone(self.core._endpoint_hold)
        self.assertFalse(self.core.arm.is_homing)

    def test_stale_release_cannot_stop_a_new_press_or_other_manual_motion(self):
        self.begin()
        self.command("traj_endpoint_stop", token="stale")
        self.assertIsNotNone(self.core._endpoint_hold)
        self.command("traj_endpoint_stop")
        self.begin("press-2")
        self.command("traj_endpoint_stop")
        self.assertEqual(self.core._endpoint_hold.id, "press-2")
        new_target = list(self.target); new_target[0] += 5
        self.assertIn("控制权", self.core.on_arm_targets("observer", new_target, 10))
        self.assertEqual(self.core._endpoint_hold.id, "press-2")
        self.command("traj_endpoint_stop", token="press-2")
        self.assertIsNone(self.core.on_arm_targets("operator", new_target, 10))
        self.core._step(control_now(), 0.01)
        before = self.core.arm.poll().q_deg[0]
        self.command("traj_endpoint_stop", token="press-2")
        for _ in range(5): self.core._step(control_now(), 0.01)
        self.assertGreater(self.core.arm.poll().q_deg[0], before+0.1)

    def test_release_keeps_inflight_command_when_feedback_is_behind(self):
        self.begin()
        arm = self.core.arm
        lead = [math.radians(q) for q in arm.poll().q_deg]
        lead[0] += math.radians(4.0)
        arm._servo_cmd_rad = list(lead)
        arm._stream_q_rad = list(lead)
        arm._home_path = [[math.radians(q) for q in self.target]]
        low = [value - math.radians(6.0) for value in lead]
        with patch.object(arm, "_read_joint_q_rad", return_value=list(low)), \
             patch.object(arm, "hold", wraps=arm.hold) as held:
            reply = self.command("traj_endpoint_stop")
            self.assertTrue(reply["ok"], reply)
            self.assertFalse(reply["data"]["active"])
            held.assert_not_called()
        self.assertIsNone(self.core._endpoint_hold)
        self.assertEqual(arm._home_path, [])
        for got, want in zip(arm._servo_cmd_rad, lead):
            self.assertAlmostEqual(got, want, places=6)

    def test_arrival_keeps_endpoint_command_when_joint_read_lags(self):
        self.begin()
        arm = self.core.arm
        # 真正进入伺服、发完路径后再注入低于目标的旧读数，不能伪造从未下发过的目标。
        for _ in range(150):
            arm.servo(.01)
            if not arm.poll().joint_path_active:
                break
        self.assertGreater(arm.poll().joint_serial, 0)
        self.assertFalse(arm.poll().joint_path_active)
        initial_hold = self.core._endpoint_hold
        target_rad = [math.radians(q) for q in self.target]
        low = [value - math.radians(6.0) for value in target_rad]
        original_poll = arm.poll

        def arrived():
            arm._robot.q_rad = list(target_rad)
            return original_poll()

        for got, want in zip(arm._servo_cmd_rad, target_rad):
            self.assertAlmostEqual(got, want, places=6)

        with patch.object(arm, "poll", side_effect=arrived), \
             patch.object(arm, "_read_joint_q_rad", return_value=list(low)), \
             patch.object(arm, "hold", wraps=arm.hold) as held:
            reply = self.command("traj_endpoint_stop")
            self.assertTrue(reply["ok"], reply)
            self.assertFalse(reply["data"]["active"])
            held.assert_not_called()
        self.assertIsNone(self.core._endpoint_hold)
        for got, want in zip(arm._servo_cmd_rad, target_rad):
            self.assertAlmostEqual(got, want, places=6)

        self.core._endpoint_hold = replace(initial_hold, id="press-arrive", touch=control_now())
        with patch.object(arm, "poll", side_effect=arrived), \
             patch.object(arm, "_read_joint_q_rad", return_value=list(low)), \
             patch.object(arm, "hold", wraps=arm.hold) as held:
            self.core._step(control_now(), 0.01)
            held.assert_not_called()
        self.assertIsNone(self.core._endpoint_hold)
        for got, want in zip(arm._servo_cmd_rad, target_rad):
            self.assertAlmostEqual(got, want, places=6)

    def test_prepared_press_expires_before_first_touch_even_between_ticks(self):
        reply = self.command("traj_endpoint")
        self.assertTrue(reply["data"]["pending"])
        hold = self.core._endpoint_hold
        # 网页准备回复阻塞，控制拍还没清理凭据，第一条真正的启动请求迟到了。
        self.core._endpoint_hold = replace(hold, touch=control_now() - ENDPOINT_HOLD_TIMEOUT_S - 0.05)
        for _ in range(2):
            late = self.command("traj_endpoint_touch", press=reply["data"]["press"])
            self.assertFalse(late["data"]["active"])
            self.assertIsNone(self.core._endpoint_hold)
            self.assertEqual(self.core.arm.poll().joint_serial, 0)
            self.assertFalse(self.core.arm.is_homing)
        self.begin("press-fresh")
        self.assertTrue(self.core.arm.is_homing)

    def test_late_reply_and_stale_heartbeat_cannot_start_motion(self):
        first = self.command("traj_endpoint")
        self.assertTrue(first["data"]["pending"])
        self.core._step(control_now(), 0.01)
        self.assertFalse(self.core.arm.is_homing)
        self.assertFalse(self.command("traj_endpoint_touch", press="old")["ok"])
        self.assertFalse(self.core.arm.is_homing)
        self.command("traj_endpoint_stop")
        late = self.command("traj_endpoint_touch", press=first["data"]["press"])
        self.assertFalse(late["data"]["active"])
        self.assertFalse(self.command("traj_endpoint")["ok"])
        self.assertEqual(self.core.arm.poll().joint_serial, 0)
        self.assertFalse(self.core.arm.is_homing)

    def test_matching_preview_and_valid_feedback_required_even_when_visually_aligned(self):
        reply = self.command("traj_endpoint", source_sha256="0"*64)
        self.assertFalse(reply["ok"])
        self.assertIn("变更", reply["error"])
        self.core.arm._robot.q_rad = list(map(math.radians, self.target))
        self.core.arm.poll()
        self.core.arm._robot._missing_motors = [1]
        reply = self.command("traj_endpoint", token="press-2")
        self.assertFalse(reply["ok"])
        self.assertIn("J1", reply["error"])
        self.assertIsNone(self.core._endpoint_hold)

    def test_old_click_only_request_and_disabled_arm_cannot_start_motion(self):
        self.assertFalse(self.command("traj_endpoint", token="")["ok"])
        self.core.arm.set_powered(False)
        self.assertFalse(self.command("traj_endpoint")["ok"])
        self.assertIsNone(self.core._endpoint_hold)


if __name__ == "__main__":
    unittest.main()
