"""离线笛卡尔候选与逐点复核。无设备、时钟或工作目录依赖。"""
import math
import unittest
from pathlib import Path
from unittest.mock import patch

from robot_station.adapters.fafu_kin import (
    DEFAULT_LIMITS, forward_pose, interpolate_rotation, orientation_error_rad, rpy_to_matrix,
)
from robot_station.cartesian import CartesianPlanner
from robot_station.grav_urdf import ModelBinding, load_urdf_dynamics


def rotation(degrees):
    return rpy_to_matrix([0., 0., math.radians(degrees)])


class CartesianTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        path = Path(__file__).resolve().parents[1] / "urdf" / "fafu_baseV1.urdf"
        cls.model = load_urdf_dynamics(path)
        cls.binding = ModelBinding(cls.model, tuple(cls.model.effective_limits(DEFAULT_LIMITS)), (path.name,))

    def test_rotation_interpolation_half_turn_and_wrap(self):
        for low, high, mid in ((0, 180, 90), (0, -179.9999, -89.99995), (179, -179, 180), (20, 20, 20)):
            with self.subTest(low=low, high=high):
                actual = interpolate_rotation(rotation(low), rotation(high), .5)
                self.assertLess(orientation_error_rad(actual, rotation(mid)), 1e-6)
        a = rpy_to_matrix([.2, .3, .4])
        b = rpy_to_matrix([-.5, .2, 1.9])
        delta = orientation_error_rad(a, b)
        for i in range(11):
            r = interpolate_rotation(a, b, i/10)
            self.assertAlmostEqual(orientation_error_rad(a, r), delta*i/10, places=6)
            self.assertAlmostEqual(orientation_error_rad(b, r), delta*(10-i)/10, places=6)

    def test_wrong_orientation_cannot_outvote_valid_solution_by_position(self):
        def fk(q):
            return ([.2, 0., .17], rotation(20)) if q[0] else ([.2+1e-5, 0., .17], rotation(0))

        planner = CartesianPlanner(self.binding, fk, lambda *a, **kw: [.1]+[0.]*5)
        with patch("robot_station.cartesian.inverse", return_value=[0.]*6):
            solved = planner._solve([.2,0.,.17], rotation(0), [0.]*6, .001, .01, final=True)
        self.assertEqual(solved, [0.]*6)

    def test_bad_intermediate_point_blocks_whole_plan(self):
        planner = CartesianPlanner(self.binding, lambda q: ([.2,0.,.17], rotation(0)))
        for row in ([0.]*5, [0.]*7, [0.]*5+[math.inf], [0.]*5+[9.]):
            with self.subTest(row=row), patch("robot_station.cartesian.inverse", return_value=row):
                with self.assertRaises(ValueError):
                    planner.path([0.]*6, [.25,0,.17], [0.]*3)
        with patch("robot_station.cartesian.inverse", return_value=[0.]*6):
            self.assertIsNone(planner.path([0.]*6, [.25,0,.17], [0.]*3))
            self.assertIsNone(planner.path([0.]*6, [.2,0,.17], [0.,0.,18.]))

    def test_increment_uses_station_only_and_rejects_noop_or_tool_drift(self):
        def fk(q):
            return ([.2+q[0],0.,.17], rotation(18 if q[0] else 0))
        planner = CartesianPlanner(self.binding, fk, lambda *a, **kw: self.fail("控制拍调用原生求解器"))
        for row in ([0.]*6, [.001]+[0.]*5):
            with patch("robot_station.cartesian.step_cartesian", return_value=row), \
                 patch("robot_station.cartesian.inverse", return_value=row):
                self.assertIsNone(planner.increment([0.]*6, [.001,0,0], [0.]*3))

    def test_selected_model_translation_from_home_and_invalid_seed(self):
        def fk(q):
            return forward_pose(q, model=self.model)[:2]
        planner = CartesianPlanner(self.binding, fk)
        goal = planner.increment([0.]*6, [.008,0.,0.], [0.]*3)
        self.assertIsNotNone(goal)
        p0, r0 = fk([0.]*6)
        p, r = fk(goal)
        self.assertAlmostEqual(p[0] - p0[0], .008, delta=.002)
        self.assertLess(orientation_error_rad(r, r0), math.radians(3))
        with self.assertRaisesRegex(ValueError, "J2"):
            planner.increment([0.,-.1,0.,0.,0.,0.], [.008,0.,0.], [0.]*3)
