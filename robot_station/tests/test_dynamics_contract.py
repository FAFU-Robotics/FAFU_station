"""用独立势能差分核查力矩方向和关节顺序，验证数值故障不提交中间状态。"""
import math
import unittest
from pathlib import Path

import numpy as np

from robot_station.adapters.fafu_dyn import (
    ImpedanceControl, TAU_LIMIT_NM, compensation_torque, gravity_torque, lead_through_step,
)
from robot_station.grav_urdf import load_urdf_dynamics


def potential(model, q, g):
    # 使用独立齐次变换和 Rodrigues 公式，不调用站控正解或力矩计算。
    frame = np.eye(4)
    value = 0.
    for theta, (offset, axis), mass, com in zip(q, model.joints, model.masses, model.coms):
        x, y, z = axis
        cross = np.array([[0., -z, y], [z, 0., -x], [-y, x, 0.]])
        delta = np.eye(4)
        delta[:3, 3] = offset
        delta[:3, :3] += np.sin(theta)*cross + (1.-np.cos(theta))*(cross @ cross)
        frame = frame @ delta
        value -= mass * (g @ (frame @ np.r_[com, 1.])[:3])
    return value


class DynamicsContract(unittest.TestCase):
    def test_each_model_opposes_the_energy_gradient_in_two_gravity_directions(self):
        files = sorted((Path(__file__).resolve().parents[1]/"urdf").glob("*.urdf"))
        self.assertGreaterEqual(len(files), 6)
        for path in files:
            model = load_urdf_dynamics(path)
            source = dict(joints=model.joints, masses=model.masses, coms=model.coms)
            for q in (np.zeros(6), np.array([.4, .8, .6, -.2, -.3, .4])):
                for g in (np.array([0., 0., -9.81]), np.array([.8, -2.3, -9.5])):
                    with self.subTest(model=path.name, q=q.tolist(), gravity=g.tolist()):
                        eps = 1e-5
                        gradient = np.array([(potential(model, q + step, g) - potential(model, q - step, g))
                                             / (2*eps) for step in eps*np.eye(6)])
                        np.testing.assert_allclose(gravity_torque(q, gravity=g, **source), -gradient,
                                                   atol=1e-8, rtol=0)
                        if not g[0]:
                            np.testing.assert_allclose(compensation_torque(q, **source), gradient,
                                                       atol=1e-8, rtol=0)

    def test_sdk_reference_model_virtual_work_and_gravity_sign(self):
        try:
            import pinocchio as pin
        except ModuleNotFoundError as exc:
            if exc.name != "pinocchio":
                raise
            self.skipTest("需安装 Pinocchio")
        from robot_station.adapters.fafu_arm import default_urdf_path

        path = default_urdf_path()
        self.assertIsNotNone(path)
        self.assertEqual(path.name, "fafu_baseV1.urdf")
        model = pin.buildModelFromUrdf(str(path))
        data = model.createData()
        self.assertEqual(model.nq, 6)
        axes = np.eye(6) * 1.e-5

        def energy(q):
            return pin.computePotentialEnergy(model, data, q)

        for gravity in ([0., 0., -9.81], [.8, -2.3, -9.5]):
            model.gravity.linear = np.asarray(gravity)
            for q in (np.zeros(6), np.deg2rad([0., 40., 40., 0., 0., 0.]),
                      np.array([.3, math.radians(50.), math.radians(70.), -.4, .2, -.15])):
                with self.subTest(gravity=gravity, q=q.tolist()):
                    slope = np.array([(energy(q+h)-energy(q-h))/2.e-5 for h in axes])
                    np.testing.assert_allclose(slope, pin.computeGeneralizedGravity(model, data, q),
                                               rtol=0, atol=2.e-8)
                    np.testing.assert_allclose(gravity_torque(q, gravity=gravity), -slope,
                                               rtol=0, atol=2.e-8)
                    if not gravity[0]:
                        np.testing.assert_allclose(compensation_torque(q), slope, rtol=0, atol=2.e-8)

    def test_limits_and_slew_must_hold_for_the_final_filtered_output(self):
        q = [0.]*6
        for old, permitted in ((.25, True), (3., False)):
            loop = ImpedanceControl(q, .005)
            loop.step(q, q, [old]*6, .005, TAU_LIMIT_NM)
            if permitted:
                new = loop.step(q, q, q, .005, [.1]*6)
                for value in new:
                    self.assertLessEqual(abs(value), .1)
                    self.assertLessEqual(abs(value-old), .2)
            else:
                with self.assertRaises(ValueError):
                    loop.step(q, q, q, .005, [.1]*6)
                self.assertEqual(loop.previous, [old]*6)

    def test_bad_last_axis_never_advances_only_some_impedance_filters(self):
        loop = ImpedanceControl([.5]*6, .005)
        q = [0.]*6
        for limits in ([10.]*5, [10.]*5+[0.], [10.]*5+[math.nan]):
            with self.assertRaises(ValueError):
                loop.step(q, [.01]*6, q, .005, limits)
            self.assertEqual(loop.filtered, q)
            self.assertEqual(loop.integral, q)
            self.assertIsNone(loop.previous)

    def test_option_types_and_drag_timers_are_atomic(self):
        q = [0.]*6
        for option in ("false", 0, None):
            with self.subTest(option=option), self.assertRaises(ValueError):
                compensation_torque(q, q, friction=option)
        for flags, timing, config in (([False]*6, 0., {"hold_on_release": "true"}),
                                      ([0]*6, 0., {}), ([False]*6, -1., {}), ([False]*6, 1e308, {})):
            states = [list(q), list(q), flags, [0.]*5+[timing], list(q)]
            previous = [list(x) for x in states]
            with self.subTest(timing=timing), self.assertRaises(ValueError):
                lead_through_step(q, [1.]*6, 1e308, *states, **config)
            self.assertEqual(states, previous)
