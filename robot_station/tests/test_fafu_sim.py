from __future__ import annotations

import inspect
import os
import time
import unittest
from unittest.mock import patch

from pathlib import Path

from robot_station.adapters.fafu_arm import FafuArm, import_fafu_sdk, probe_link, resolve_sdk_root
from robot_station.adapters.fafu_sim import MOTION_METHODS, FakeFafuController
from robot_station.config import StationConfig, _as_bool
from robot_station.motion import MotionCore

ROOT = Path(__file__).resolve().parents[1]


def _attach_fake(core: MotionCore) -> None:
    FakeFafuController.last = None
    core.arm._controller_cls = FakeFafuController
    core.cfg.arm_connect_on_start = True


def _motion_calls(fake: FakeFafuController) -> list[str]:
    return [name for name in fake.calls if name in MOTION_METHODS]


class FafuSimTests(unittest.TestCase):
    """No USB, no CAN. Fake controller proves read-only wiring of steps 1–2."""

    def test_probe_sim_never_enables(self) -> None:
        FakeFafuController.last = None
        self.assertEqual(probe_link(sim=True), 0)
        fake = FakeFafuController.last
        self.assertIsNotNone(fake)
        assert fake is not None
        self.assertIs(fake.kwargs.get("auto_enable"), False)
        self.assertTrue(fake.kwargs.get("has_gripper"))
        self.assertEqual(fake.kwargs.get("gripper_motor_id"), 7)
        self.assertTrue(fake.closed)
        self.assertEqual(_motion_calls(fake), [])
        self.assertGreater(fake._sample_seq, 0)
        self.assertIn("close_connection", fake.calls)

    def test_rad_to_deg_and_fault_bits(self) -> None:
        arm = FafuArm(required=True, allow_motion=False, controller_cls=FakeFafuController)
        arm.start()
        try:
            fake = FakeFafuController.last
            assert fake is not None
            snap = arm.poll()
            self.assertTrue(snap.online)
            self.assertFalse(snap.enabled)
            self.assertEqual(snap.backend, "fafu")
            self.assertAlmostEqual(snap.q_deg[0], 0.0, places=4)
            self.assertAlmostEqual(snap.q_deg[1], 0.0, places=4)
            self.assertAlmostEqual(snap.q_deg[2], 0.0, places=4)
            self.assertTrue(all(snap.ok))
            self.assertFalse(snap.moving)
            fake.v_rad_s[0] = 0.5
            fake.faults[2] = 1
            snap = arm.poll()
            self.assertTrue(snap.moving)
            self.assertFalse(snap.ok[2])
            self.assertTrue(snap.ok[0])
        finally:
            arm.stop()

    def test_ui_commands_refused_while_connected(self) -> None:
        core = MotionCore(StationConfig(arm="fafu", open_browser=False))
        _attach_fake(core)
        core.start()
        try:
            # The first snapshot is intentionally offline; wait for the first
            # successful poll instead of relying on the old dataclass default.
            seq, _snap = core.wait_snap(0, 2.0)
            self.assertGreater(seq, 0)
            self.assertIn("只读", core.on_arm_targets("a", [1, 0, 0, 0, 0, 0], 10.0) or "")
            self.assertIn("只读", core.on_home("a", 10.0) or "")
            self.assertIn("只读", core.on_gripper("a", False) or "")
            fake = FakeFafuController.last
            assert fake is not None
            self.assertEqual(_motion_calls(fake), [])
            snap = core.snapshot()["arm"]
            self.assertTrue(snap["online"])
            self.assertEqual(snap["backend"], "fafu")
            self.assertFalse(snap["enabled"])
        finally:
            core.stop()

    def test_tick_estop_lease_do_not_command_motors(self) -> None:
        core = MotionCore(
            StationConfig(arm="fafu", open_browser=False, control_hz=50)
        )
        _attach_fake(core)
        core.start()
        try:
            time.sleep(0.12)
            core.on_estop("sim")
            fake = FakeFafuController.last
            assert fake is not None
            self.assertGreater(fake._sample_seq, 3)
            self.assertEqual(_motion_calls(fake), [])
            self.assertNotIn("enable", fake.calls)
            self.assertNotIn("brake", fake.calls)
        finally:
            core.stop()
        fake = FakeFafuController.last
        assert fake is not None
        self.assertTrue(fake.closed)
        self.assertEqual(_motion_calls(fake), [])

    def test_missing_motor_does_not_mark_arm_offline(self) -> None:
        arm = FafuArm(required=True, allow_motion=True, controller_cls=FakeFafuController)
        arm.start()
        try:
            fake = FakeFafuController.last
            assert fake is not None
            fake.enable()
            first = arm.poll()
            self.assertTrue(first.online)
            orig_states = fake.get_motor_states

            def no_j3(**_k: object) -> dict:
                states = orig_states()
                states.pop(3, None)
                return states

            def boom(*_a: object, **_k: object) -> list[float]:
                raise RuntimeError("no feedback from motor 3")

            fake.get_joint_values = boom  # type: ignore[method-assign]
            fake.get_joint_velocities = boom  # type: ignore[method-assign]
            fake.get_motor_states = no_j3  # type: ignore[method-assign]
            snap = arm.poll()
            self.assertTrue(snap.online)
            motors = {int(m["id"]): m for m in (snap.motors or [])}
            self.assertFalse(motors[3]["online"])
            self.assertTrue(motors[1]["online"])
            self.assertTrue(motors[7]["online"])
            self.assertFalse(snap.enabled)
            self.assertIsNone(snap.feedback_deg)
            self.assertFalse(snap.command_enabled)
        finally:
            arm.stop()

    def test_missing_gripper_keeps_link(self) -> None:
        arm = FafuArm(required=True, allow_motion=True, controller_cls=FakeFafuController)
        arm.start()
        try:
            fake = FakeFafuController.last
            assert fake is not None
            orig_states = fake.get_motor_states

            def no_grip(**_k: object) -> dict:
                states = orig_states()
                states.pop(7, None)
                return states

            fake.get_motor_states = no_grip  # type: ignore[method-assign]
            snap = arm.poll()
            self.assertTrue(snap.online)
            grip = [m for m in snap.motors if m.get("name") == "夹爪"]
            self.assertTrue(grip)
            self.assertFalse(grip[0]["online"])
            self.assertFalse((snap.link_err or "").startswith("离线："))
        finally:
            arm.stop()

    def test_enable_succeeds_without_gripper(self) -> None:
        arm = FafuArm(required=True, allow_motion=True, controller_cls=FakeFafuController)
        arm.start()
        try:
            fake = FakeFafuController.last
            assert fake is not None
            fake._missing_motors = [7]
            self.assertIsNone(arm.set_powered(True))
            snap = arm.poll()
            self.assertTrue(snap.enabled)
            self.assertEqual(list(fake._cfg.motor_ids), [1, 2, 3, 4, 5, 6, 7])
            self.assertIsNone(arm.apply_targets([12.0, 40.0, 40.0, 0.0, 0.0, 0.0], 40.0))
            err = arm.set_gripper_open(True)
            self.assertIsNotNone(err)
            self.assertIn("夹爪", err or "")
        finally:
            arm.stop()

    def test_writer_error_not_cleared_by_enabled_feedback(self) -> None:
        core = MotionCore(
            StationConfig(arm="sim", open_browser=False, control_hz=50, watchdog_s=2.0)
        )
        core.start()
        try:
            fake = FakeFafuController.last
            assert fake is not None
            fake._missing_motors = [7]
            self.assertIsNone(core.arm.set_powered(True))
            core._cmd_err = (
                "使能失败: enable failed even after motor_reset; check the diagnostic above."
            )
            core.arm._writer_err = core._cmd_err
            seq = core.snapshot()["seq"]
            core.wait_snap(seq, 1)
            _, latest = core.wait_snap(seq+1, 1)
            self.assertIn("motor_reset", latest["cmd_err"])
            self.assertTrue(latest["arm"]["enabled"])
            self.assertFalse(latest["arm"]["command_enabled"])
            self.assertIsNotNone(core.on_home("a", 20))
        finally:
            core.stop()

    def test_enable_refused_without_one_joint(self) -> None:
        arm = FafuArm(required=True, allow_motion=True, controller_cls=FakeFafuController)
        arm.start()
        try:
            fake = FakeFafuController.last
            assert fake is not None
            fake._missing_motors = [3]
            self.assertIn("J3", arm.set_powered(True))
            snap = arm.poll()
            self.assertFalse(snap.enabled)
            self.assertNotIn("enable", fake.calls)
            self.assertIn(3, [int(m) for m in fake._cfg.motor_ids])
            motors = {int(m["id"]): m for m in (snap.motors or [])}
            self.assertFalse(motors[3]["online"])
            self.assertTrue(motors[1]["online"])
            self.assertIsNotNone(arm.apply_targets([12.0, 40.0, 40.0, 0.0, 0.0, 0.0], 40.0))
        finally:
            arm.stop()

    def test_enable_fails_when_no_joints_live(self) -> None:
        arm = FafuArm(required=True, allow_motion=True, controller_cls=FakeFafuController)
        arm.start()
        try:
            fake = FakeFafuController.last
            assert fake is not None
            fake._missing_motors = [1, 2, 3, 4, 5, 6, 7]
            err = arm.set_powered(True)
            self.assertIsNotNone(err)
            self.assertIn("J1 离线", err or "")
        finally:
            arm.stop()

    def test_recovering_grip_needs_fresh_healthy_feedback(self):
        arm = FafuArm(required=True, allow_motion=True, controller_cls=FakeFafuController)
        arm.start()
        self.addCleanup(arm.stop)
        self.assertIsNone(arm.set_powered(True))
        robot = arm._robot
        ids = list(robot._cfg.motor_ids)
        robot._missing_motors = [7]
        self.assertIsNotNone(arm.set_gripper_open(False))
        robot._missing_motors = []
        raw = robot.get_motor_states()
        for field, value in (("age", 300), ("fault", 38), ("valid_mask", 7), ("mode", 0)):
            with patch.object(raw[7], field, value), patch.object(robot, "get_motor_states", return_value=raw):
                self.assertIsNotNone(arm.set_gripper_open(False))
                self.assertFalse(arm.poll().gripper_action)
        self.assertEqual(robot._cfg.motor_ids, ids)
        self.assertIsNone(arm.set_gripper_open(False))
        arm.servo(0.01)
        self.assertIn("close_gripper", robot.calls)

    def test_auto_stays_offline_when_connect_fails(self) -> None:
        class Boom:
            def __init__(self, *args, **kwargs):
                raise RuntimeError("no USB debug board detected")

        core = MotionCore(StationConfig(arm="auto", arm_connect_on_start=True, open_browser=False))
        core.arm._controller_cls = Boom
        core.start()
        try:
            snap = core.snapshot()["arm"]
            self.assertEqual(snap["backend"], "fafu")
            self.assertFalse(snap["online"])
            self.assertIn("未连接", core.arm.refuse_motion() or "")
        finally:
            core.stop()

    def test_fafu_start_failure_keeps_serial_target_offline(self) -> None:
        class Boom:
            def __init__(self, *args, **kwargs):
                raise RuntimeError("motors did not respond within 500ms")

        core = MotionCore(StationConfig(arm="fafu", arm_connect_on_start=True, open_browser=False))
        core.arm._controller_cls = Boom
        core.arm.required = True
        core.start()
        try:
            self.assertIsNotNone(core._tick_th)
            self.assertEqual(core.arm_kind(), "fafu")
            self.assertFalse(core.snapshot()["arm"]["online"])
            self.assertIn("motors", core.snapshot()["connection"]["error"])
        finally:
            core.stop()

    def test_sdk_defaults_to_explicit_enable(self) -> None:
        try:
            root = resolve_sdk_root()
        except FileNotFoundError:
            self.skipTest("本机未安装 fafu_arm_sdk")
        try:
            _pm, cls = import_fafu_sdk(root)
        except RuntimeError as exc:
            self.skipTest(str(exc))
        default = inspect.signature(cls.__init__).parameters["auto_enable"].default
        self.assertIs(default, False)
        self.assertFalse(inspect.signature(cls.enable).parameters["allow_motor_reset"].default)

    def test_allow_motion_string_false_is_false(self) -> None:
        self.assertFalse(_as_bool("false"))
        self.assertFalse(_as_bool("False"))
        cfg = StationConfig.from_mapping({"arm_allow_motion": "false"})
        self.assertIs(cfg.arm_allow_motion, False)
        from robot_station.adapters.arm import build_arm

        os.environ.pop("STATION_ALLOW_LIVE_ARM", None)
        arm = build_arm("fafu", 6, 40.0, True, allow_motion=True)
        self.assertFalse(arm.allow_motion)

    def test_station_code_rev_is_stable_hash(self) -> None:
        from robot_station.runtime import station_code_rev

        a = station_code_rev(ROOT)
        b = station_code_rev(ROOT)
        self.assertEqual(len(a), 12)
        self.assertEqual(a, b)

    def test_connect_reports_failure_when_controller_missing(self) -> None:
        class Boom:
            def __init__(self, *args: object, **kwargs: object) -> None:
                raise RuntimeError("motors [7] did not respond within 500ms")

        core = MotionCore(StationConfig(arm="fafu", open_browser=False))
        arm = FafuArm(required=False, allow_motion=True, controller_cls=Boom)
        arm.backend = "fafu"
        with patch("robot_station.motion.build_arm",return_value=arm), patch("robot_station.serial_guard.live_serial_allowed",return_value=True):
            err = core.on_link("c", "connect", "serial", "COM9")
        self.assertIsNotNone(err)
        self.assertIn("motors", err or "")
        self.assertIsNone(core.arm._robot)

    def test_yaml_station_stays_mock(self) -> None:
        from robot_station.config import load_config

        cfg = load_config()
        self.assertEqual(cfg.arm, "mock")
        self.assertFalse(cfg.arm_allow_motion)


if __name__ == "__main__":
    unittest.main()
