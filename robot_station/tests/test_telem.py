from __future__ import annotations

import math
import struct
import unittest

from robot_station.config import ROOT
from robot_station.telem import (
    MAGIC,
    TELEM_SIZE,
    overlay_telem,
    pack_telem,
    take_motion_frames,
    unpack_telem,
)


class TelemCodecTests(unittest.TestCase):
    def test_json_and_binary_share_pose_and_never_refresh_old_mode(self):
        from tests.test_feedback_freshness import bench_world
        from dataclasses import replace
        from robot_station.control_clock import now

        q = [1.0049, 3.14159, 20, 40, 5, -0.0041]
        world = bench_world(now()-.15)
        world.seq = 7
        world.arm.q_deg = world.arm.feedback_deg = world.arm.target_deg = q
        world.arm.gripper_deg = 32.041
        for mid, angle in enumerate(q + [32.041], 1):
            world.arm.samples[mid] = replace(world.arm.samples[mid], degrees=angle)
        raw = world.as_dict()
        self.assertEqual(raw["arm"]["q_deg"], q)
        self.assertEqual(raw["arm"]["gripper_deg"], 32.041)
        self.assertGreater(raw["now"]-raw["sample_time"], 0.14)
        pose = unpack_telem(pack_telem({**raw, "seq": 81}))
        snap = overlay_telem(raw, pose)
        self.assertEqual(snap["seq"], 81)
        self.assertEqual(snap["hud_seq"], 7)
        self.assertEqual(snap["sample_time"], raw["sample_time"])
        for a, b in zip(raw["arm"]["q_deg"], snap["arm"]["q_deg"]):
            self.assertAlmostEqual(a, b, delta=1e-5)

    def test_roundtrip_pose_and_echo(self) -> None:
        src = {
            "seq": 42,
            "echo_t0": 123.25,
            "cmd_hz": 99.5,
            "safety": "ESTOP_LATCHED",
            "arm": {
                "online": True,
                "enabled": False,
                "moving": True,
                "gripper_open": False,
                "ik_err": "nope",
                "q_deg": [1.0, 2.0, 3.0, 4.0, 5.0, 6.0],
                "target_deg": [1.5, 2.5, 3.5, 4.5, 5.5, 6.5],
                "gripper_deg": 40.0,
                "ee_m": [0.11, 0.22, 0.33],
            },
        }
        blob = pack_telem(src)
        self.assertEqual(len(blob), TELEM_SIZE)
        self.assertEqual(TELEM_SIZE, 88)
        got = unpack_telem(blob)
        assert got is not None
        self.assertEqual(got["seq"], 42)
        self.assertAlmostEqual(got["echo_t0"], 123.25, places=5)
        self.assertEqual(got["safety"], "ESTOP_LATCHED")
        self.assertEqual(got["arm"]["q_deg"][5], 6.0)
        self.assertTrue(got["arm"]["moving"])
        self.assertFalse(got["arm"]["enabled"])
        self.assertEqual(got["arm"]["ik_err"], "IK")
        self.assertAlmostEqual(got["arm"]["ee_m"][1], 0.22, places=5)

    def test_js_field_offsets_match_struct(self) -> None:
        src = {
            "seq": 7,
            "echo_t0": 1.5,
            "cmd_hz": 100.0,
            "safety": "OPERATING",
            "arm": {
                "online": True,
                "q_deg": [9.0, 0, 0, 0, 0, 0],
                "target_deg": [8.0, 0, 0, 0, 0, 0],
                "gripper_deg": 33.0,
                "ee_m": [0.4, 0.5, 0.6],
            },
        }
        blob = pack_telem(src)
        self.assertEqual(struct.unpack_from("<I", blob, 0)[0], MAGIC)
        self.assertEqual(struct.unpack_from("<I", blob, 4)[0], 7)
        self.assertEqual(blob[10], 1)
        self.assertAlmostEqual(struct.unpack_from("<d", blob, 12)[0], 1.5, places=5)
        self.assertAlmostEqual(struct.unpack_from("<f", blob, 20)[0], 9.0, places=5)
        self.assertAlmostEqual(struct.unpack_from("<f", blob, 44)[0], 8.0, places=5)
        self.assertAlmostEqual(struct.unpack_from("<f", blob, 68)[0], 33.0, places=5)
        self.assertAlmostEqual(struct.unpack_from("<f", blob, 72)[0], 0.4, places=5)
        self.assertAlmostEqual(struct.unpack_from("<f", blob, 84)[0], 100.0, places=5)
        js = (ROOT / "robot_station" / "web" / "static" / "js" / "app.js").read_text(encoding="utf-8")
        self.assertIn("getFloat64(12, true)", js)
        self.assertIn("20 + 4 * i", js)
        self.assertIn("44 + 4 * i", js)
        self.assertIn("getFloat32(68, true)", js)
        self.assertIn("72 + 4 * i", js)
        self.assertIn("getFloat32(84, true)", js)

    def test_unknown_gripper_and_tool_are_not_valid_zeroes(self):
        data = unpack_telem(pack_telem({"arm": {"online": True, "gripper_deg": None,
            "gripper_open": None, "feedback_deg": None, "ee_m": None, "q_deg": [0]*6}}))
        for key in ("gripper_open", "gripper_deg", "ee_m"):
            self.assertIsNone(data["arm"][key])
        self.assertFalse(data["arm"]["feedback_valid"])
        latest = overlay_telem({"arm": {"feedback_deg": [42]*6}}, data)
        self.assertIsNone(latest["arm"]["feedback_deg"])

    def test_zero_gripper_deg_roundtrip(self) -> None:
        blob = pack_telem(
            {
                "seq": 4,
                "arm": {"online": True, "gripper_deg": 0.0, "gripper_open": False, "q_deg": [0] * 6},
            }
        )
        got = unpack_telem(blob)
        assert got is not None
        self.assertAlmostEqual(got["arm"]["gripper_deg"], 0.0, places=5)
        self.assertFalse(got["arm"]["gripper_open"])
        blob = pack_telem({"seq": 1, "arm": {}})
        got = unpack_telem(blob)
        assert got is not None
        self.assertIsNone(got["echo_t0"])
        self.assertIsNone(got["arm"]["q_deg"])
        self.assertIsNone(got["arm"]["target_deg"])
        self.assertEqual(got["safety"], "UNKNOWN")

    def test_display_cache_never_overrides_measurement(self):
        for q in (None, [1]*5, [1]*7, [True]*6, ["1"]*6, [math.nan]*6, [1e300]*6, [math.inf]*6):
            with self.subTest(q=q):
                arm = {"feedback_deg": q, "q_deg": [7]*6, "target_deg": q, "enabled": True, "online": True,
                       "command_enabled": True, "gripper_open": True, "gripper_deg": float("inf")}
                patch = unpack_telem(pack_telem({"arm": arm, "safety": "OPERATING"}))
                state = overlay_telem({"arm": {"feedback_deg": [4]*6, "command_enabled": True}}, patch)["arm"]
                self.assertFalse(state["command_enabled"])
                self.assertEqual(state["q_deg"], [7]*6)
                for key in ("feedback_deg", "target_deg", "gripper_open", "gripper_deg"):
                    self.assertIsNone(state[key])
        pose = unpack_telem(pack_telem({"arm": {"online": True, "feedback_deg": [8]*6, "q_deg": [9]*6}}))
        self.assertEqual(overlay_telem({"arm":{"feedback_deg":[4]*6}}, pose)["arm"]["feedback_deg"], [8]*6)
        self.assertFalse(overlay_telem({"arm":{"command_enabled":True}}, pose)["arm"]["command_enabled"])

    def test_watchdog_trip_roundtrip(self) -> None:
        blob = pack_telem({"seq": 8, "safety": "WATCHDOG_TRIP", "arm": {"q_deg": [0] * 6}})
        self.assertEqual(blob[10], 3)
        got = unpack_telem(blob)
        assert got is not None
        self.assertEqual(got["safety"], "WATCHDOG_TRIP")
        legacy = pack_telem({"seq": 8, "safety": "WATCHDOG", "arm": {}})
        self.assertEqual(legacy[10], 3)
        got = unpack_telem(legacy)
        assert got is not None
        self.assertEqual(got["safety"], "WATCHDOG_TRIP")
        js = (ROOT / "robot_station" / "web" / "static" / "js" / "app.js").read_text(encoding="utf-8")
        self.assertIn('3: "WATCHDOG_TRIP"', js)

    def test_rejects_wrong_size(self) -> None:
        self.assertIsNone(unpack_telem(b"short"))

    def test_overlay_keeps_hud_fields(self) -> None:
        dst = {"arm": {"backend": "sim", "ctrl_mode": "Position", "q_deg": [0] * 6}}
        pose = unpack_telem(pack_telem({"seq": 3, "arm": {"q_deg": [1, 2, 3, 4, 5, 6], "online": True}}))
        assert pose is not None
        got = overlay_telem(dst, pose)
        self.assertEqual(got["arm"]["backend"], "sim")
        self.assertEqual(got["arm"]["q_deg"][0], 1.0)
        self.assertEqual(got["seq"], 3)

    def test_take_motion_frames_mixed(self) -> None:
        pose = pack_telem({"seq": 9, "arm": {"q_deg": [1] * 6}})
        line = b'{"t":"ready","arm":"sim"}\n'
        rest, events = take_motion_frames(line + pose + pose[:20])
        self.assertEqual(len(events), 2)
        self.assertEqual(events[0][0], "json")
        self.assertEqual(events[0][1]["t"], "ready")
        self.assertEqual(events[1][0], "telem")
        self.assertEqual(events[1][1]["seq"], 9)
        self.assertEqual(rest, pose[:20])


if __name__ == "__main__":
    unittest.main()
