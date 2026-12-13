"""离线控制器不得修正无效输入或自动重放撤销前的目标。"""
import math
import threading
import unittest
from unittest.mock import patch
from types import SimpleNamespace

from robot_station.adapters.fafu_sim import FakeFafuController


class SimContractTests(unittest.TestCase):
    def setUp(self):
        self.sim = FakeFafuController("sim://fake", allow_motion=True, auto_enable=False)

    def test_live_pose_argument_omitted_does_not_reconvert_radians(self):
        self.sim.q_rad = list(map(math.radians, [12., 45., 36., 5., -11., 3.]))
        expected = self.sim.forward_kinematics()
        self.assertEqual(self.sim.forward_kinematics(is_radians=False), expected)
        self.assertEqual(len(expected["transform"]), 4)
        self.assertEqual(expected["transform"][-1], [0., 0., 0., 1.])

    def test_degrees_round_trip_inverse_with_exact_seed(self):
        q = [12., 45., 36., 5., -11., 3.]
        pose = self.sim.forward_kinematics(q, is_radians=False)
        answer = self.sim.inverse_kinematics(pose["position"], pose["rotation"], init_q=q,
                                             is_radians=False, multi_init=False)
        self.assertIsNotNone(answer)
        for actual, target in zip(answer, q):
            self.assertAlmostEqual(actual, target)

    def test_ik_respects_configured_limits_and_validates_xyz_and_flags(self):
        sim = self.sim
        sim.limits_deg[0] = (-4., 4.)
        pose = sim.forward_kinematics()
        for options in ({"init_q": [math.radians(20.)] + [0.]*5}, {"init_q": [True] + [0.]*5},
                        {"max_iter": 1.5}, {"is_radians": 0}, {"is_euler": "false"}, {"ori_weight": True}):
            with self.subTest(options=options), self.assertRaises(ValueError):
                sim.inverse_kinematics(pose["position"], pose["rotation"], **options)
        with self.assertRaises(ValueError):
            sim.inverse_kinematics([str(x) for x in pose["position"]], pose["rotation"])
        with self.assertRaises(ValueError):
            sim.forward_kinematics([True] + [0.]*5, is_radians=False)

    def test_enable_preserves_out_of_range_measurement_and_stays_disabled(self):
        self.sim.q_rad[1] = -.1
        with self.assertRaisesRegex(ValueError, "J2"):
            self.sim.enable()
        self.assertFalse(self.sim.is_enabled)
        self.assertEqual(self.sim.q_rad[1], -.1)

    def test_each_entry_uses_selected_limits_and_keeps_previous_setpoint(self):
        sim = self.sim
        sim.limits_deg[3] = (-20., 20.)
        sim.enable()
        before = sim.get_joint_values()
        outside = [0., 0., 0., -.4, 0., 0.]
        for method in (lambda: sim.teleport(outside), lambda: sim.move_j(outside, block=False),
                       lambda: sim.move_jntspace_path([[0.]*6, outside])):
            with self.subTest(method=method):
                with self.assertRaisesRegex(ValueError, "J4"):
                    method()
                self.assertEqual(sim.get_joint_values(), before)
                self.assertEqual(sim._tgt_rad, before)
                self.assertFalse(sim._path)
        sim.servo_start()
        with self.assertRaisesRegex(ValueError, "J4"):
            sim.servo_j(outside)
        self.assertEqual(sim.get_joint_values(), before)
        self.assertEqual(sim._tgt_rad, before)

    def test_disable_discards_remainder_of_path(self):
        sim = self.sim
        sim.enable()
        sim.move_jntspace_path([[0.]*6, [.15]+[0.]*5])
        sim.close_gripper(effort=120, block=False)
        sim.step(.025)
        sim.disable()
        stopped = sim.get_joint_values(), sim.gripper_deg
        sim.enable()
        for _ in range(5):
            sim.step(.025)
        self.assertEqual((sim.get_joint_values(), sim.gripper_deg), stopped)
        self.assertFalse(sim._path)

    def test_prepared_path_cannot_cross_disable_and_reenable(self):
        sim = self.sim
        sim.enable()
        before = sim.get_joint_values()

        def delayed_path():
            yield [0.]*6
            sim.disable()
            sim.enable()
            yield [.13]+[0.]*5

        with self.assertRaisesRegex(RuntimeError, "撤销"):
            sim.move_jntspace_path(delayed_path())
        sim.step(.01)
        self.assertEqual(sim.get_joint_values(), before)
        self.assertEqual(sim._tgt_rad, before)
        self.assertFalse(sim._path)

    def test_model_candidate_cannot_be_changed_by_another_thread(self):
        sim = self.sim
        errors = []

        def replace():
            try:
                sim.setup_dynamics("other.urdf", gripper_effort_limit=120)
            except RuntimeError as exc:
                errors.append(str(exc))

        with sim.model_update():
            sim.setup_dynamics("chosen.urdf", gripper_effort_limit=180)
            thread = threading.Thread(target=replace)
            thread.start()
            thread.join(1.)
            self.assertFalse(thread.is_alive())
            self.assertEqual(sim.urdf_path, "")
        self.assertEqual((sim.urdf_path, sim._effort_limit), ("chosen.urdf", 180))
        self.assertEqual(len(errors), 1)
        with self.assertRaisesRegex(ValueError, "rollback"):
            with sim.model_update():
                sim.setup_dynamics("broken.urdf")
                raise ValueError("rollback")
        self.assertEqual(sim.urdf_path, "chosen.urdf")

    def test_simulated_blocking_move_cannot_report_an_interruption_as_arrival(self):
        sim = self.sim
        start = sim.get_joint_values()
        for interrupt in (sim.disable, sim.brake, sim.emergency_stop, sim.hold_position):
            with self.subTest(action=interrupt.__name__):
                if sim._estopped:
                    sim.resume()
                sim.enable()
                with patch.object(sim, "step", side_effect=lambda *a, **kw: interrupt()):
                    with self.assertRaisesRegex(RuntimeError, "撤销"):
                        sim.move_j([.2]+[0.]*5)
                self.assertEqual(sim.get_joint_values(), start)

    def test_new_joint_target_invalidates_the_older_prepared_path(self):
        sim = self.sim
        sim.enable()
        replacement = [.1]+[0.]*5

        def delayed_path():
            yield [0.]*6
            sim.move_j(replacement, block=False)
            yield [.2]+[0.]*5

        with self.assertRaisesRegex(RuntimeError, "撤销"):
            sim.move_jntspace_path(delayed_path())
        self.assertEqual(sim._tgt_rad, replacement)
        self.assertFalse(sim._path)

    def test_joint_and_servo_commands_do_not_share_the_same_session(self):
        sim = self.sim
        sim.enable()
        sim.servo_start()
        before = sim.get_joint_values()
        for command in (lambda: sim.move_j([0.]*6, block=False),
                        lambda: sim.move_jntspace_path([[0.]*6]),
                        sim.servo_start, lambda: sim.servo_end("invalid")):
            with self.subTest(command=command), self.assertRaises((ValueError, RuntimeError)):
                command()
        self.assertTrue(sim.is_servoing)
        self.assertEqual(sim._tgt_rad, before)
        sim.servo_end()

    def test_old_gravity_loop_cannot_disable_a_new_session(self):
        sim = self.sim
        sim.enable()

        def interrupt():
            sim.disable()
            sim.enable()
            return True

        sim.start_gravity_compensation(abort_check=interrupt, duration=.1)
        self.assertTrue(sim.is_enabled)
        self.assertFalse(sim.is_gravity_compensating)
        self.assertEqual(sim.state.value, "idle")

    def test_scale_and_torque_reject_unknown_units_without_partial_assignment(self):
        sim = self.sim
        with self.assertRaises(RuntimeError):
            sim.apply_compensation_torque([0.]*6)
        sim.enable()
        sim.set_torque_scale([1.]*5 + [2.])
        for scale in (0., True, -1., [1.]*5, [math.nan]*6):
            with self.subTest(scale=scale), self.assertRaises(ValueError):
                sim.set_torque_scale(scale)
        sim.apply_compensation_torque([0.]*5+[2.5])
        self.assertEqual(sim.last_tau_nm[-1], 5.)
        for torque in ([1.]*5+[2.6], [1.]*5+[1e308], [1.]*5, [True]*6):
            with self.subTest(torque=torque), self.assertRaises(ValueError):
                sim.apply_compensation_torque(torque, damping_kd=1.)
            self.assertEqual(sim.last_damping_kd, 0.)
            self.assertEqual(sim.last_tau_nm[-1], 5.)

    def test_inflight_torque_cannot_cross_disable_during_computation(self):
        sim = self.sim
        sim.enable()

        def change_session(*args, **kwargs):
            sim.disable()
            sim.enable()
            return [1.]*6

        with patch.object(sim, "compute_compensation_torque", side_effect=change_session):
            with self.assertRaisesRegex(RuntimeError, "撤销"):
                sim.gravity_compensation_step()
        self.assertEqual(sim.last_tau_nm, [0.]*6)

    def test_cancelled_m7_cannot_rejoin_during_preparation(self):
        sim = self.sim
        sim.enable()
        before = sim._grip_tgt_deg

        def cancel(*args):
            sim.cancel_gripper()
            return 100

        with patch("robot_station.adapters.fafu_sim.gripper_effort", side_effect=cancel):
            with self.assertRaisesRegex(RuntimeError, "撤销"):
                sim.close_gripper(effort=100)
        self.assertEqual(sim._grip_tgt_deg, before)

    def test_invalid_options_never_start_or_change_a_session(self):
        sim = self.sim
        sim.enable()
        for opts in (dict(max_vel=math.nan), dict(max_step_rad=0.), dict(max_vel=True)):
            with self.subTest(opts=opts), self.assertRaises(ValueError):
                sim.servo_start(SimpleNamespace(**opts))
            self.assertFalse(sim.is_servoing)
        before = sim.get_joint_values()
        for opts in (dict(is_radians="false"), dict(block=0), dict(speed=False),
                     dict(speed=101), dict(tolerance=math.nan)):
            with self.subTest(opts=opts), self.assertRaises(ValueError):
                sim.move_j([0.]*6, **opts)
            self.assertEqual(sim._tgt_rad, before)

    def test_no_clamp_or_partial_gripper_update(self):
        sim = self.sim
        sim.enable()
        sim.gripper_control(45, effort=100, is_radians=False, block=False)
        for opts in (dict(angle=78), dict(angle=7.99), dict(angle=32, effort=True),
                     dict(angle=20, effort=301), dict(angle=45, effort=112.4)):
            with self.subTest(opts=opts):
                with self.assertRaises(ValueError):
                    sim.gripper_control(**opts, is_radians=False, block=False)
                self.assertEqual((sim.last_gripper_effort, sim._grip_tgt_deg), (100, 45.))
        with self.assertRaises(ValueError):
            sim.gripper_control(.4, is_radians="false", block=False)
        sim._missing_motors = [7]
        with self.assertRaisesRegex(RuntimeError, "M7"):
            sim.close_gripper(effort=120, block=False)
        self.assertEqual((sim.last_gripper_effort, sim._grip_tgt_deg), (100, 45.))

    def test_inactive_controller_rejects_path_and_gripper(self):
        sim = self.sim
        with self.assertRaises(RuntimeError):
            sim.move_jntspace_path([[0.]*6])
        with self.assertRaises(RuntimeError):
            sim.close_gripper(effort=100, block=False)
        sim.enable()
        sim.close_connection()
        with self.assertRaises(RuntimeError):
            sim.move_j([0.]*6, block=False)
        with self.assertRaises(RuntimeError):
            sim.enable()
