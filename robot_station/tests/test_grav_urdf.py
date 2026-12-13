from __future__ import annotations

import hashlib
import os
import shutil
import tempfile
import threading
import unittest
from pathlib import Path
from unittest.mock import patch

from robot_station.adapters.fafu_dyn import LINK_COM, LINK_MASS, gravity_torque
from robot_station.grav_urdf import (
    list_gravity_urdfs,
    load_selected_dynamics,
    load_urdf_dynamics,
    persist_selected_urdf,
    resolve_gravity_urdf,
    selected_urdf_name,
    urdf_dir,
)

ROOT = Path(__file__).resolve().parents[1]
BUNDLED = ROOT / "urdf"


class GravUrdfTests(unittest.TestCase):
    def setUp(self) -> None:
        self._old = os.environ.get("STATION_URDF_DIR")
        self._tmp = tempfile.mkdtemp(prefix="station-urdf-")
        os.environ["STATION_URDF_DIR"] = self._tmp

    def tearDown(self) -> None:
        if self._old is None:
            os.environ.pop("STATION_URDF_DIR", None)
        else:
            os.environ["STATION_URDF_DIR"] = self._old
        shutil.rmtree(self._tmp, ignore_errors=True)

    def _copy(self, name: str) -> Path:
        src = BUNDLED / name
        dest = Path(self._tmp) / name
        shutil.copy2(src, dest)
        return dest

    def test_bundled_folder_has_official_models(self) -> None:
        self.assertTrue((BUNDLED / "fafu_baseV1.urdf").is_file())
        self.assertTrue((BUNDLED / "fafu_baseV1_teach.urdf").is_file())
        self.assertTrue((BUNDLED / "fafu_baseV1_d405.urdf").is_file())

    def test_station_and_simulation_bind_limits_to_current_model(self):
        import math
        import xml.etree.ElementTree as ET
        from robot_station.adapters.fafu_arm import FafuArm
        from robot_station.adapters.fafu_sim import FakeFafuController

        base = self._copy("fafu_baseV1.urdf")
        tree = ET.parse(base)
        joint = tree.find("joint[@name='joint4']/limit")
        joint.set("lower", "-0.6")
        tree.write(Path(self._tmp) / "narrow.urdf", encoding="utf-8")
        arm = FafuArm(allow_motion=True, controller_cls=FakeFafuController)
        arm.start()
        self.addCleanup(arm.stop)
        for name, lo in ((base.name, -1.6), ("narrow.urdf", -.6), (base.name, -1.6)):
            self.assertIsNone(arm.set_grav_urdf(name))
            self.assertAlmostEqual(arm.limits[3][0], math.degrees(lo))
            self.assertAlmostEqual(arm.poll().limits[3][0], math.degrees(lo))
            self.assertAlmostEqual(arm._robot.limits_deg[3][0], math.degrees(lo))
            self.assertAlmostEqual(arm.limits[4][0], -87.228)
            self.assertEqual(tuple(arm.poll().gripper_limits), (8., 75.))
        with patch("robot_station.adapters.fafu_arm.persist_selected_urdf", side_effect=OSError("full")):
            self.assertIn("full", arm.set_grav_urdf("narrow.urdf"))
        self.assertAlmostEqual(arm.limits[3][0], math.degrees(-1.6))
        self.assertAlmostEqual(arm._robot.limits_deg[3][0], math.degrees(-1.6))

    def test_pending_model_never_appears_in_poll_or_authorizes_a_command(self):
        from robot_station.adapters.fafu_arm import FafuArm
        from robot_station.adapters.fafu_sim import FakeFafuController

        initial = self._copy("fafu_baseV1.urdf")
        candidate = self._copy("fafu_baseV1_teach.urdf")
        arm = FafuArm(allow_motion=True, controller_cls=FakeFafuController)
        arm.start()
        self.addCleanup(arm.stop)
        self.assertIsNone(arm.set_powered(True))
        before = arm.poll()
        entered, release = threading.Event(), threading.Event()
        results = []

        def persist(*args, **kwargs):
            entered.set()
            if not release.wait(3.):
                raise TimeoutError
            raise OSError("injected-full")

        with patch("robot_station.adapters.fafu_arm.persist_selected_urdf", side_effect=persist):
            writer = threading.Thread(target=lambda: results.append(arm.set_grav_urdf(candidate.name)))
            writer.start()
            try:
                self.assertTrue(entered.wait(2.))
                current = arm.poll()
                self.assertEqual(current.urdf, initial.name)
                self.assertEqual(current.model_sha256, before.model_sha256)
                self.assertEqual(current.limits, before.limits)
                self.assertEqual(current.ee_m, before.ee_m)
                self.assertFalse(current.command_enabled)
                self.assertIn("模型", arm.set_gripper_open(False) or "")
                self.assertFalse(arm.poll().gripper_action)
            finally:
                release.set()
                writer.join(2.)
        self.assertFalse(writer.is_alive())
        self.assertIn("injected-full", results[0])
        self.assertEqual(arm.poll().model_sha256, before.model_sha256)
        self.assertTrue(arm.poll().command_enabled)

    def test_missing_reversed_and_nonfinite_model_limits_are_rejected(self):
        import xml.etree.ElementTree as ET
        base = self._copy("fafu_baseV1.urdf")
        for value in ("NaN", "-inf", "1.6", "2", None):
            tree = ET.parse(base)
            joint = tree.find("joint[@name='joint4']/limit")
            if value is None:
                del joint.attrib["lower"]
            else:
                joint.set("lower", value)
            path = Path(self._tmp) / "bad.urdf"
            tree.write(path, encoding="utf-8")
            with self.subTest(lower=value), self.assertRaises(ValueError):
                load_urdf_dynamics(path)

    def test_list_and_select(self) -> None:
        self._copy("fafu_baseV1.urdf")
        self._copy("fafu_baseV1_teach.urdf")
        names = list_gravity_urdfs()
        self.assertEqual(names, ["fafu_baseV1.urdf", "fafu_baseV1_teach.urdf"])
        self.assertEqual(selected_urdf_name(), "fafu_baseV1.urdf")
        persist_selected_urdf("fafu_baseV1_teach.urdf")
        self.assertEqual(selected_urdf_name(), "fafu_baseV1_teach.urdf")
        path = resolve_gravity_urdf("fafu_baseV1_teach.urdf")
        # Windows 临时目录可能采用短名，解析器返回规范目录下的文件。
        self.assertEqual(path, Path(self._tmp).resolve(strict=True) / "fafu_baseV1_teach.urdf")

    def test_empty_explicit_directory_does_not_import_another_sdk(self):
        self.assertEqual(list_gravity_urdfs(), [])
        self.assertIsNone(load_selected_dynamics())
        self.assertFalse(list(Path(self._tmp).iterdir()))

    def test_persisted_model_binds_to_contents_and_supports_explicit_recovery(self):
        model = self._copy("fafu_baseV1_teach.urdf")
        self._copy("fafu_baseV1.urdf")
        # 保留旧版仅记录文件名的选择，下一次明确保存起核对内容。
        marker = Path(self._tmp) / ".selected"
        marker.write_text(model.name + "\n", encoding="utf-8")
        original = load_selected_dynamics()
        self.assertEqual(original.name, model.name)
        persist_selected_urdf(model.name)
        model.write_bytes(model.read_bytes() + b"\n")
        with self.assertRaisesRegex(ValueError, "变化"):
            load_selected_dynamics()
        with self.assertRaisesRegex(ValueError, "变化"):
            selected_urdf_name()
        with self.assertRaisesRegex(ValueError, "变化"):
            persist_selected_urdf(model.name, expected_sha256=original.sha256)
        persist_selected_urdf(model.name)
        self.assertNotEqual(load_selected_dynamics().sha256, original.sha256)
        model.unlink()
        with self.assertRaisesRegex(FileNotFoundError, "不存在"):
            load_selected_dynamics()

    def test_portable_model_selection_survives_readonly_mount_change(self):
        app = Path(self._tmp)
        next_app = app / "remounted"
        settings = app / "user"
        name = "fafu_baseV1_teach.urdf"
        for mount in (app, next_app):
            root = mount / "urdf"
            root.mkdir(parents=True)
            for model in ("fafu_baseV1.urdf", name):
                shutil.copy2(BUNDLED / model, root / model)
            (root / ".selected").write_text("fafu_baseV1.urdf\n", encoding="utf-8")
        with (patch("robot_station.portable.is_portable", return_value=True),
              patch("robot_station.portable.app_root", return_value=app) as current,
              patch("robot_station.traj.user_recordings_dir", return_value=settings / "recordings")):
            os.environ["STATION_URDF_DIR"] = str(app / "urdf")
            persist_selected_urdf(name)
            self.assertEqual((app / "urdf" / ".selected").read_text().strip(), "fafu_baseV1.urdf")
            self.assertTrue((settings / "recordings/workspace/gravity.selected").is_file())
            current.return_value = next_app
            os.environ["STATION_URDF_DIR"] = str(next_app / "urdf")
            self.assertEqual(load_selected_dynamics().name, name)
            self.assertEqual(load_selected_dynamics().path, (next_app / "urdf" / name).resolve())

    def test_disconnected_model_recovery_needs_current_catalog_and_no_device(self):
        from robot_station.config import StationConfig
        from robot_station.motion import MotionCore

        model = self._copy("fafu_baseV1_teach.urdf")
        marker = Path(self._tmp) / ".selected"
        marker.write_text("missing.urdf\n", encoding="utf-8")
        core = MotionCore(StationConfig(arm="fafu", arm_connect_on_start=False, open_browser=False))
        self.addCleanup(core.stop)
        core.start()
        self.assertIsNone(core.arm._robot)
        core.add_client("settings")
        msg = dict(t="grav_urdf", name=model.name, cid="settings", session=core._connection_session)
        for info in ({}, {"source_sha256":"0"*64}):
            self.assertFalse(core.handle({**msg, **info})["ok"])
            self.assertEqual(marker.read_text().strip(), "missing.urdf")
        sha = hashlib.sha256(model.read_bytes()).hexdigest()
        reply = core.handle({**msg, "source_sha256":sha})
        self.assertTrue(reply["ok"], reply)
        self.assertEqual(load_selected_dynamics().sha256, sha)
        self.assertIsNone(core.arm._robot)
        self.assertFalse(core.arm.poll().online)

    def test_live_sim_does_not_load_edited_model_from_an_old_browser_list(self):
        from robot_station.config import StationConfig
        from robot_station.motion import MotionCore

        self._copy("fafu_baseV1.urdf")
        model = self._copy("fafu_baseV1_teach.urdf")
        core = MotionCore(StationConfig(arm="sim", open_browser=False))
        self.addCleanup(core.stop)
        core.start()
        core.add_client("settings")
        msg = dict(t="grav_urdf", name=model.name, cid="settings", session=core._connection_session,
                   source_sha256=hashlib.sha256(model.read_bytes()).hexdigest())
        before = core.arm.poll().model_sha256
        model.write_bytes(model.read_bytes() + b"\n")
        self.assertFalse(core.handle(msg)["ok"])
        self.assertEqual(core.arm.poll().model_sha256, before)
        current = hashlib.sha256(model.read_bytes()).hexdigest()
        self.assertTrue(core.handle({**msg, "source_sha256":current})["ok"])
        self.assertEqual(core.arm.poll().model_sha256, current)

    def test_rejects_path_escape(self) -> None:
        self._copy("fafu_baseV1.urdf")
        with self.assertRaises(FileNotFoundError):
            resolve_gravity_urdf("../secrets.urdf")
        with self.assertRaises(FileNotFoundError):
            resolve_gravity_urdf("nope.urdf")

    def test_parse_matches_v1_table(self) -> None:
        dyn = load_urdf_dynamics(BUNDLED / "fafu_baseV1.urdf")
        for i in range(6):
            self.assertAlmostEqual(dyn.masses[i], LINK_MASS[i], places=6)
            for j in range(3):
                self.assertAlmostEqual(dyn.coms[i][j], LINK_COM[i][j], places=6)

    def test_teach_mass_changes_gravity(self) -> None:
        teach = load_urdf_dynamics(BUNDLED / "fafu_baseV1_teach.urdf")
        self.assertGreater(teach.masses[1], LINK_MASS[1])
        self.assertGreater(teach.masses[5], LINK_MASS[5])
        q = [0.0, 0.7, 0.7, 0.0, 0.0, 0.0]
        g0 = gravity_torque(q)
        g1 = gravity_torque(q, masses=teach.masses, coms=teach.coms, joints=teach.joints)
        self.assertGreater(abs(g1[1] - g0[1]) + abs(g1[2] - g0[2]), 0.02)

    def test_urdf_dir_honors_env(self) -> None:
        self.assertEqual(urdf_dir(), Path(self._tmp))

    def test_motion_selects_urdf(self) -> None:
        from robot_station.config import StationConfig
        from robot_station.motion import MotionCore

        self._copy("fafu_baseV1.urdf")
        self._copy("fafu_baseV1_teach.urdf")
        core = MotionCore(StationConfig(arm="mock", open_browser=False))
        self.assertIsNone(core.on_grav_urdf("a", "fafu_baseV1_teach.urdf"))
        snap = core.arm.poll()
        self.assertEqual(snap.urdf, "fafu_baseV1_teach.urdf")
        ack = core.handle({"t": "grav_urdf", "cid": "a", "name": "missing.urdf"})
        self.assertIsNotNone(ack)
        assert ack is not None
        self.assertFalse(ack["ok"])
