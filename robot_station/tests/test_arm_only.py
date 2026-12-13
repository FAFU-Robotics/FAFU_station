from __future__ import annotations

import json
import struct
from collections import Counter
from html.parser import HTMLParser
import unittest

from robot_station.config import ROOT, StationConfig
from robot_station.motion import MotionCore
from robot_station.world import World


class StationPage(HTMLParser):
    """检查实际 DOM 的结构、引用和资源，交互语义由浏览器与控制测试覆盖。"""

    def __init__(self):
        super().__init__()
        self.ids = Counter()
        self.references = set()
        self.scripts = []
        self.resources = []
        self.ops = set()

    def handle_starttag(self, tag, attrs):
        attrs = dict(attrs)
        if attrs.get("id"):
            self.ids[attrs["id"]] += 1
        for key in ("for", "aria-labelledby", "aria-describedby", "aria-controls"):
            self.references.update((attrs.get(key) or "").split())
        if "data-add-type" in attrs:
            self.ops.add(attrs["data-add-type"])
        if tag == "script" and attrs.get("src"):
            self.scripts.append(attrs["src"])
        for key in ("src", "href"):
            if (attrs.get(key) or "").startswith("/static/"):
                self.resources.append(attrs[key].split("?")[0])


class ArmOnlyStationTests(unittest.TestCase):
    def test_snapshot_has_no_chassis_or_bunker(self) -> None:
        core = MotionCore(StationConfig(open_browser=False))
        snap = core.snapshot()
        self.assertNotIn("chassis", snap)
        self.assertNotIn("bunker", snap)
        self.assertIn("arm", snap)
        self.assertIn("camera", snap)
        self.assertFalse(snap["arm"]["online"])
        self.assertFalse(snap["arm"]["enabled"])
        self.assertEqual(snap["arm"]["backend"], "mock")

    def test_world_has_no_chassis(self) -> None:
        self.assertNotIn("chassis", World().as_dict())
        self.assertNotIn("bunker", World().as_dict())

    def test_chassis_adapters_removed(self) -> None:
        adapters = ROOT / "robot_station" / "adapters"
        self.assertFalse((adapters / "chassis.py").is_file())
        self.assertFalse((adapters / "bunker.py").is_file())

    def test_html_has_no_drive_page(self):
        static = ROOT / "robot_station" / "web" / "static"
        page = StationPage()
        page.feed((static / "index.html").read_text(encoding="utf-8"))
        self.assertEqual({k for k, count in page.ids.items() if count > 1}, set())
        self.assertEqual(page.references - page.ids.keys(), set())
        self.assertEqual({k for k in page.ids if k.startswith("page-")},
                         {"page-home", "page-arm", "page-program", "page-waypoints", "page-trajectories"})
        self.assertEqual(page.ops, {"movej","gripper","loop","if","replay","comment","wait"})
        self.assertEqual({"btnEstop", "btnClear", "btnPowerToggle", "btnReleaseControl", "btnArmDisconnect",
                          "connectionKind", "connectionPort", "gripFeedback", "btnTrajMigrate", "arm3dHost",
                          "btnWpAdd", "btnProgRun", "btnProgPause", "btnProgStop", "motorTable", "gravUrdf",
                          "btnRecStart", "btnTrajEndpoint", "trajRecordGrip", "btnTrajStop"} - page.ids.keys(), set())
        for resource in page.resources:
            self.assertTrue((static / resource.removeprefix("/static/")).is_file(), resource)
        self.assertEqual(len(page.scripts), len(set(page.scripts)))
        app = page.scripts.index("/static/js/app.js")
        for script in ("control-state", "cmdqueue", "arm3d", "numbers", "dialog"):
            self.assertLess(page.scripts.index(f"/static/js/{script}.js"), app)
        for script in ("connections", "overview", "workbench", "trajectories"):
            self.assertGreater(page.scripts.index(f"/static/js/{script}.js"), app)
        self.assertEqual(StationConfig().camera_count, 1)

    def test_empty_world_never_claims_a_ready_device(self):
        arm = World().as_dict()["arm"]
        self.assertFalse(arm["online"] or arm["enabled"] or arm["command_enabled"] or any(arm["ok"]))
        self.assertTrue(all(value is None for value in arm["tau_raw"]))
        for field in ("feedback_deg", "gripper_open", "gripper_deg", "gripper_moving", "grip_confirmed"):
            self.assertIsNone(arm[field])

    def test_arm3d_assets_present(self):
        static = ROOT / "robot_station" / "web" / "static"
        self.assertGreater((static / "vendor/three.min.js").stat().st_size, 100_000)
        meshes = static / "meshes"
        vis = json.loads((meshes / "urdf_visual.json").read_text(encoding="utf-8"))
        self.assertEqual(vis["source"], "fafu_baseV1.urdf")
        for name in ("base_link", "link1", "link2", "link3", "link4", "link5", "link6"):
            self.assertIn(name, vis["links"])
            data = (meshes / (name + ".bin")).read_bytes()
            self.assertEqual(data[:4], b"FARM")
            count = struct.unpack_from("<I", data, 8)[0]
            self.assertGreater(count, 0)
            self.assertEqual(len(data), 12 + 36 * count)


if __name__ == "__main__":
    unittest.main()
