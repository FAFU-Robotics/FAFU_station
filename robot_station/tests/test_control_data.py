"""控制契约，只有纯数值、内存设备和临时模型。"""
import math
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np

from robot_station.adapters.fafu_arm import FafuArm
from robot_station.adapters.fafu_dyn import compensation_torque, clip_tau, friction_torque, gravity_torque
from robot_station.adapters.fafu_kin import as_rotation, clip_rad, forward_pose, inverse
from robot_station.adapters.fafu_sim import FakeFafuController
from robot_station.control_data import number, six
from robot_station.feedback import device_problem, motor_sample
from robot_station.grav_urdf import load_urdf_dynamics, parse_urdf_dynamics

ROOT = Path(__file__).resolve().parents[1]
MODELS = ROOT / "urdf"


class ControlDataTests(unittest.TestCase):
    def test_adapter_flags_are_never_interpreted_by_truthiness(self):
        arm = FafuArm(allow_motion=True, controller_cls=FakeFafuController)
        arm.start()
        self.addCleanup(arm.stop)
        for value in ("false", "0", 1, 0, None):
            with self.subTest(value=value):
                self.assertIn("布尔", arm.set_powered(value) or "")
                self.assertFalse(arm._robot.is_enabled)
        self.assertIsNone(arm.set_powered(True))
        self.assertIn("布尔", arm.apply_targets([0.]*6, 20., stream="false") or "")
        self.assertIn("布尔", arm.apply_targets([0.]*6, 20., safe_shoulder=0) or "")
        self.assertFalse(arm.has_motion_target())

    def test_cartesian_invalid_goal_is_never_changed_into_a_different_goal(self):
        arm = FafuArm(allow_motion=True, controller_cls=FakeFafuController)
        arm.start()
        self.addCleanup(arm.stop)
        self.assertIsNone(arm.set_powered(True))
        with patch.object(arm._robot, "inverse_kinematics", side_effect=AssertionError("无效目标进入求解器")):
            for xyz, rpy, speed in (([.2,0,.3],[0.,181.,0.],40.),
                                    ([.76,0,.3],[0.]*3,40.), ([.2,0,.3],[0.]*3,1e8)):
                with self.subTest(xyz=xyz, rpy=rpy, speed=speed):
                    self.assertTrue(arm.apply_cartesian_pose(xyz, rpy, speed))
                    self.assertFalse(arm.has_motion_target())

    def test_strict_six_and_nonfinite(self):
        for x in (True, "0", None, float("nan"), -math.inf, 10**1000):
            with self.assertRaises(ValueError):
                number(x, "值")
        for bad in (None, [0]*5, [0]*7, [False]*6, ["0"]*6, np.zeros((6, 1)),
                    [0]*5+[math.inf], [0]*5+[math.nan]):
            for fn in (six, clip_rad, forward_pose, gravity_torque, friction_torque, clip_tau):
                with self.subTest(data=type(bad), fn=fn.__name__), self.assertRaises(ValueError):
                    fn(bad)
        for bad in ([math.nan]*6, [0]*6, [1]*5, [-1]*6):
            with self.assertRaises(ValueError):
                clip_tau(np.ones(6), bad)
        with self.assertRaises(ValueError):
            compensation_torque(np.zeros(6), friction=True)
        self.assertEqual(compensation_torque(np.zeros(6), np.zeros(6), friction=True),
                         compensation_torque([0]*6, [0]*6, friction=True))

    def test_model_axes_and_mass_checked_per_node(self):
        import xml.etree.ElementTree as ET
        for path, attr, val in (("link[@name='link2']/inertial/mass", "value", "nan"),
                                ("joint[@name='joint1']/axis", "xyz", "0 0 0"),
                                ("joint[@name='joint4']/parent", "link", "link2"),
                                ("joint[@name='joint3']/origin", "rpy", "0 1 0")):
            tree = ET.parse(MODELS / "fafu_baseV2.urdf")
            tree.find(path).set(attr, val)
            with self.assertRaises(ValueError):
                parse_urdf_dynamics(ET.tostring(tree.getroot(), encoding="unicode"))

    def test_fk_array_list_and_error_do_not_select_a_different_tool(self):
        arm = FafuArm()
        arm._dyn_ready = True
        expected = ([.44, .23, .18], np.eye(3).tolist())
        for convert in (list, np.asarray):
            with self.subTest(convert=convert):
                obj = SimpleNamespace(forward_kinematics=lambda *_a, **_k: {
                    "position": convert(expected[0]), "rotation": convert(expected[1])})
                self.assertEqual(arm._fk_xyz_rot([0]*6, obj), expected)
        with self.assertRaises(ValueError):
            as_rotation(np.zeros((3, 3)))
        with self.assertRaises(ValueError):
            arm._fk_xyz_rot([0]*6, SimpleNamespace(forward_kinematics=lambda *a, **kw: {}))

    def test_tool_delta_and_ik_use_selected_chain(self):
        short = load_urdf_dynamics(MODELS / "fafu_baseV2_onlyd405.urdf")
        long = load_urdf_dynamics(MODELS / "fafu_baseV2.urdf")
        q = np.array([.3, .5, .7, .25, -.2, -.1])
        # 两个实际文件的关节原点也有差异。单独替换工具才能隔离工具长度本身。
        from dataclasses import replace
        p0 = forward_pose(q, model=replace(long, tool_xyz=short.tool_xyz))[0]
        p1, r1, _ = forward_pose(q, model=long)
        self.assertAlmostEqual(math.dist(p0, p1), .16, places=9)
        np.testing.assert_allclose(inverse(p1, seed_rad=q, rotation=r1, is_euler=False,
                                           model=long), q, atol=1e-10)

    def test_model_switch_failure_keeps_original_and_never_updates_running_writer(self):
        arm = FafuArm(allow_motion=True, controller_cls=FakeFafuController)
        arm.start()
        self.addCleanup(arm.stop)
        original = arm._model
        path = arm._robot.urdf_path
        with patch.object(arm, "_stop_gravity", return_value=False), \
             patch.object(arm, "_setup_dynamics") as setup:
            self.assertIn("线程", arm.set_grav_urdf("fafu_baseV1_teach.urdf"))
            setup.assert_not_called()
        with patch("robot_station.adapters.fafu_arm.persist_selected_urdf", side_effect=OSError("full")):
            self.assertIn("full", arm.set_grav_urdf("fafu_baseV1_teach.urdf"))
        self.assertIs(arm._model, original)
        self.assertEqual(arm._robot.urdf_path, path)

    def test_measured_grip_cannot_be_overwritten_by_target(self):
        arm = FafuArm(allow_motion=True, controller_cls=FakeFafuController)
        arm.start()
        self.addCleanup(arm.stop)
        robot = arm._robot
        robot.enable()
        self.assertIsNone(arm.set_gripper_open(False))
        arm.servo(0.)
        snap = arm.poll()
        self.assertAlmostEqual(snap.gripper_deg, 75)
        self.assertAlmostEqual(snap.gripper_target_deg, 8)
        self.assertTrue(snap.gripper_open)
        self.assertFalse(snap.gripper_target_open)
        self.assertFalse(snap.gripper_moving)
        self.assertEqual(snap.gripper_tau_raw, 0)
        robot._missing_motors = [7]
        snap = arm.poll()
        self.assertIsNone(snap.gripper_deg)
        self.assertIsNone(snap.gripper_open)
        self.assertIsNone(snap.gripper_tau_raw)
        self.assertIn("M7", device_problem(snap, snap.samples[1].observed_s, gripper=True))
        self.assertEqual(device_problem(snap, snap.samples[1].observed_s), "")

    def test_ages_from_one_snapshot_and_no_legacy_retry(self):
        calls = []
        state = SimpleNamespace(id=7, valid_mask=31, field_seq=[2]*5,
                                mode=10, position=.25, velocity=0., torque=0, fault=0,
                                field_ages_ms=lambda: calls.append(1) or (249., 0., 249., 249., 249.),
                                field_age_ms=lambda bit: self.fail("批量读取异常不能降级为单字段重试"))
        sample = motor_sample(state, 7, "driver", 0.)
        self.assertEqual(calls, [1])
        self.assertEqual(sample.problem(.001), "")
        self.assertEqual(sample.age_problem(.002), "mode 已过期，velocity 已过期，torque 已过期，fault 已过期")
        for ages in (None, (), (0,)*6, (0, 0, True, 0, 0), (0, 0, -1, 0, 0), (0, 0, math.nan, 0, 0)):
            with self.subTest(ages=ages):
                state.field_ages_ms = lambda: ages
                self.assertTrue(motor_sample(state, 7, "driver", 0.).problem(0.))
        state.field_ages_ms = lambda: (0,)*5
        for mask in (True, 31., 63, -1):
            with self.subTest(mask=mask):
                state.valid_mask = mask
                self.assertTrue(motor_sample(state, 7, "driver", 0.).problem(0.))

    def test_motor_code_types_and_online_flag_must_be_unambiguous(self):
        for field, bad in (("mode", 10.0), ("mode", 256), ("fault", 0.0), ("fault", 256),
                           ("online", "false"), ("online", 1), ("field_seq", [1.]*5)):
            state = SimpleNamespace(id=7, valid_mask=31, field_seq=[2]*5,
                                    mode=10, position=.25, velocity=0., torque=0., fault=0,
                                    field_age_ms=lambda bit: 0.)
            setattr(state, field, bad)
            with self.subTest(field=field, value=bad):
                self.assertTrue(motor_sample(state, 7, "driver", 0.).reason)

    def test_fields_not_whole_frame(self):
        st = SimpleNamespace(id=2, valid_mask=31, field_seq=list(range(1, 6)),
                             mode=10, fault=38, position=.01, velocity=0, torque=2,
                             field_age_ms=lambda bit: 251 if bit == 4 else 0)
        sample = motor_sample(st, 2, "driver", 0.0)
        self.assertIsNone(sample.deg_s)
        self.assertEqual(sample.fault, 38)
        self.assertIn("velocity", sample.problem(0))
        self.assertAlmostEqual(sample.degrees, 3.6)
        st.field_age_ms = lambda bit: 0
        st.fault = 0
        sample = motor_sample(st, 2, "driver", 0)
        self.assertFalse(sample.problem(.25))
        self.assertTrue(sample.problem(.25001))
        self.assertTrue(motor_sample(st, 1, "driver", 0).problem(0))

    def test_all_models_against_pinocchio(self):
        try:
            import pinocchio as pin
        except ModuleNotFoundError:
            self.skipTest("需安装 Pinocchio")
        files = sorted(MODELS.glob("*.urdf"))
        self.assertGreaterEqual(len(files), 6)
        for path in files:
            dyn = load_urdf_dynamics(path)
            model = pin.buildModelFromUrdf(str(path))
            data = model.createData()
            fid = model.getFrameId(dyn.end_frame)
            for q in (np.zeros(6), np.array([.3, .55, .7, -.4, .2, .32])):
                with self.subTest(model=path.name, q=q.tolist()):
                    pin.forwardKinematics(model, data, q)
                    pin.updateFramePlacements(model, data)
                    pose = data.oMf[fid]
                    xyz, rot, _ = forward_pose(q, model=dyn)
                    np.testing.assert_allclose(xyz, pose.translation, rtol=0, atol=1e-9)
                    np.testing.assert_allclose(rot, pose.rotation, rtol=0, atol=1e-9)
                    tau = compensation_torque(q, masses=dyn.masses, coms=dyn.coms, joints=dyn.joints)
                    np.testing.assert_allclose(tau, pin.computeGeneralizedGravity(model, data, q),
                                               rtol=0, atol=1e-8)
