"""用同一 URDF 校验程序静态路径、实际接近段和原始轨迹。"""
import math
from pathlib import Path

import numpy as np

from robot_station.grav_urdf import load_urdf_dynamics
from robot_station.programs import parse_script
from robot_station.traj import TrajectoryWriter
from robot_station.trajectory_playback import HOME_Z_FLOOR_M, prepare_file, tool_heights
from tests.control_fixture import ProgramFixture


A = [0, 18, 0, 63, 25, 0]
B = [0, 51, 48, -83.85, -53, 0]
C = [0, 125, 145, 20, -57, 0]


class GeometryTests(ProgramFixture):
    def setUp(self):
        super().setUp()
        self.model = load_urdf_dynamics(Path(__file__).parents[1]/"urdf/fafu_baseV2.urdf")
        self.arm._install_model(self.model)
        self.fake._kin_model = self.model

    def refuse_before_first_move(self, script):
        self.command("run", nodes=parse_script(script))
        if self.core._prepare_th:
            self.core._prepare_th.join(3.)
        self.pump(3)
        self.assertEqual(self.grips, [])
        self.assertEqual(self.sent, [])
        self.assertEqual(self.core.program.status, "error")
        self.assertIn("高度", self.core.program.error)

    def test_c09_preflight_movej_even_in_an_unselected_branch(self):
        self.refuse_before_first_move(f"""gripper_open()
movej({A})
if gripper_is_open():
    movej({C})
else:
    movej({B})""")

    def test_c09_loop_final_to_first_edge_checked_only_when_repeated(self):
        self.fake.teleport(list(map(math.radians, B)), is_radians=True)
        block = f"""gripper_open()
for _ in range(2):
    movej({B})
    movej({C})
    movej({A})"""
        self.refuse_before_first_move(block)
        self.program(block.replace("range(2)", "range(1)"))

    def test_c09_replay_to_next_move_is_checked_before_opening(self):
        path = self.tmp/"ending.jsonl"
        rows = [{"t": t, "pos": list(map(math.radians, A))} for t in (0, .1)]
        TrajectoryWriter(path, teach="soft", mode="Position", n=6, prefix=rows).close()
        self.refuse_before_first_move(f'gripper_open()\nreplay("ending.jsonl")\nmovej({B})')

    def test_interior_dip_between_fourteen_samples_not_permitted(self):
        def low(n):
            return tool_heights(np.radians(np.linspace(A, B, n+1)), self.model).min()
        self.assertGreater(low(14), HOME_Z_FLOOR_M)
        self.assertLess(low(1400), HOME_Z_FLOOR_M)
        self.fake.teleport(list(map(math.radians, A)), is_radians=True)
        self.assertTrue(self.arm.run_path([B], 20))
        self.assertTrue(self.arm.apply_targets(B, 20))
        self.assertTrue(self.arm.apply_targets(B, 20, stream=True))
        self.pump(5)
        self.assertFalse(self.sent)

    def test_failed_replacement_preserves_accepted_path(self):
        self.fake.teleport(list(map(math.radians, A)), is_radians=True)
        self.assertIsNone(self.arm.apply_targets(C, 20))
        original = self.arm.poll().joint_action
        reason = self.arm.apply_targets(B, 20)
        self.assertTrue(reason)
        self.assertEqual(self.arm.poll().joint_action, original)
        self.assertTrue(self.arm.poll().joint_path_active)
        self.assertAlmostEqual(self.arm.poll().target_deg[1], C[1])

    def test_first_recorded_jump_is_checked_even_if_resampling_skips_it(self):
        path = self.tmp/"shortcut.jsonl"
        rows = [{"t": t, "pos": list(map(math.radians, q))} for t,q in ((0, A), (.001, B), (.002, A), (.2, A))]
        TrajectoryWriter(path, teach="soft", mode="Position", n=6, prefix=rows).close()
        with self.assertRaisesRegex(ValueError, "高度"):
            prepare_file(path, self.arm.path_spec())
