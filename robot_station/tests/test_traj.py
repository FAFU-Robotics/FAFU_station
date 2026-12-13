from __future__ import annotations

import json
import math
import os
import tempfile
import time
import unittest
from contextlib import contextmanager
from pathlib import Path
from unittest.mock import patch

from robot_station.traj import (
    TrajectoryWriter,
    clip_replay_rate,
    delete_recording,
    gripper_motion,
    rename_recording,
    load_traj,
    make_traj_path,
    prepare_playback,
    recordings_dir,
    resolve_traj_path,
    sample_at,
    sanitize_traj_name,
    source_recordings_dir,
    list_recordings,
)


@contextmanager
def recordings_tmpdir():
    with tempfile.TemporaryDirectory() as tmp:
        old = os.environ.get("STATION_RECORDINGS_DIR")
        os.environ["STATION_RECORDINGS_DIR"] = tmp
        try:
            yield Path(tmp)
        finally:
            if old is None:
                os.environ.pop("STATION_RECORDINGS_DIR", None)
            else:
                os.environ["STATION_RECORDINGS_DIR"] = old


class TrajFileTests(unittest.TestCase):
    def test_jsonl_roundtrip_skips_header(self) -> None:
        with recordings_tmpdir() as tmp:
            path = make_traj_path("demo")
            writer = TrajectoryWriter(path, teach="soft", mode="Position", n=6)
            writer.log([0.1, 0.0, 0.0, 0.0, 0.0, 0.0], [0.0] * 6, 1.2, 0.0)
            time.sleep(0.02)
            writer.log([0.2, 0.0, 0.0, 0.0, 0.0, 0.0], [0.1] * 6, 1.2, 0.0)
            writer.close()
            header, frames = load_traj(path)
            self.assertEqual(header["kind"], "traj")
            self.assertEqual(header["teach"], "soft")
            self.assertEqual(len(frames), 2)
            self.assertAlmostEqual(frames[0]["pos"][0], 0.1)
            self.assertIn("gpos", frames[0])
            listed = list_recordings(tmp)
            self.assertEqual(listed[0]["name"], path.name)
            self.assertEqual(listed[0]["frames"], 2)

    def test_load_sdk_style_without_header(self) -> None:
        with recordings_tmpdir() as tmp:
            path = tmp / "legacy.jsonl"
            with path.open("w", encoding="utf-8") as fh:
                fh.write(json.dumps({"t": 0.0, "pos": [0.0] * 6, "vel": [0.0] * 6}) + "\n")
                fh.write(json.dumps({"t": 0.1, "pos": [0.2] * 6, "vel": [0.0] * 6}) + "\n")
            header, frames = load_traj(path)
            self.assertIsNone(header)
            self.assertEqual(len(frames), 2)

    def test_gripper_motion_ignores_flat_and_missing_channels(self) -> None:
        flat = [{"t": 0.0, "gpos": 1.3}, {"t": 0.2, "gpos": 1.3}]
        self.assertFalse(gripper_motion(flat))
        missing = [{"t": 0.0, "pos": [0.0] * 6}, {"t": 0.2, "gpos": None}]
        self.assertFalse(gripper_motion(missing))
        barely = [{"t": 0.0, "gpos": 0.0}, {"t": 0.2, "gpos": math.radians(2.0)}]
        self.assertTrue(gripper_motion(barely))
        barely[1]["gpos"] = math.radians(0.0000005)
        self.assertFalse(gripper_motion(barely))
        moved = [{"t": 0.0, "gpos": math.radians(75.0)}, {"t": 0.2, "gpos": math.radians(8.0)}]
        self.assertTrue(gripper_motion(moved))

    def test_prepare_playback_resamples_and_smooths(self) -> None:
        samples = []
        for i in range(11):
            t = i * 0.1
            samples.append({"t": t, "pos": [t, 0.0, 0.0, 0.0, 0.0, 0.0], "vel": [9.9] * 6, "gpos": 1.0})
        out = prepare_playback(samples, playback_dt=0.01, smooth_window=7)
        self.assertGreaterEqual(len(out), 90)
        self.assertLessEqual(len(out), 120)
        self.assertAlmostEqual(out[0]["t"], 0.0, places=6)
        self.assertAlmostEqual(out[-1]["pos"][0], 1.0, places=1)
        # Recorded vel is junk; playback vel comes from smoothed position.
        self.assertLess(abs(out[50]["vel"][0]), 2.0)

    def test_sample_at_interpolates(self) -> None:
        frames = [
            {"t": 0.0, "pos": [0.0, 0.0, 0.0, 0.0, 0.0, 0.0], "vel": [0.0] * 6},
            {"t": 1.0, "pos": [2.0, 0.0, 0.0, 0.0, 0.0, 0.0], "vel": [0.0] * 6},
        ]
        mid = sample_at(frames, 0.5)
        self.assertAlmostEqual(mid["pos"][0], 1.0)

    def test_sanitize_and_rate(self) -> None:
        self.assertEqual(sanitize_traj_name("ab/../x.jsonl"), "x.jsonl")
        self.assertEqual(sanitize_traj_name("ok-1"), "ok-1.jsonl")
        self.assertEqual(sanitize_traj_name("抓取A"), "抓取A.jsonl")
        self.assertEqual(clip_replay_rate(2.0), 1.0)
        self.assertEqual(clip_replay_rate(0.2), 0.5)
        self.assertEqual(clip_replay_rate(0.75), 0.75)

    def test_delete_recording_stays_in_dir(self) -> None:
        with recordings_tmpdir() as tmp:
            path = make_traj_path("gone")
            TrajectoryWriter(path, teach="drag", mode="Gravity", n=6).close()
            self.assertTrue(path.is_file())
            gone = delete_recording(path.name)
            self.assertEqual(gone.name, path.name)
            self.assertFalse(path.is_file())
            with self.assertRaises(FileNotFoundError):
                delete_recording(str(tmp / ".." / "outside.jsonl"))

    def test_rename_recording_stays_in_dir(self) -> None:
        with recordings_tmpdir() as tmp:
            path = make_traj_path("oldname")
            TrajectoryWriter(path, teach="soft", mode="Position", n=6).close()
            new = rename_recording(path.name, "抓取演示")
            self.assertEqual(new.name, "抓取演示.jsonl")
            self.assertTrue(new.is_file())
            self.assertFalse(path.is_file())
            listed = {it["name"] for it in list_recordings(tmp)}
            self.assertIn("抓取演示.jsonl", listed)
            self.assertNotIn(path.name, listed)
            other = make_traj_path("taken")
            TrajectoryWriter(other, teach="soft", mode="Position", n=6).close()
            with self.assertRaises(FileExistsError):
                rename_recording(new.name, other.name)
            with self.assertRaises(FileNotFoundError):
                rename_recording(str(tmp / ".." / "outside.jsonl"), "x")
            with self.assertRaises(ValueError):
                rename_recording(new.name, "???")

    def test_history_and_diagnostics_are_never_public_recordings(self):
        with recordings_tmpdir() as tmp:
            for folder in ("diagnostics", "workspace/trajectory_history"):
                target = tmp/folder/"secret.jsonl"
                target.parent.mkdir(parents=True)
                target.write_text("{}", encoding="utf-8")
                for name in (str(target), str(target.relative_to(tmp))):
                    with self.assertRaises(FileNotFoundError):
                        delete_recording(name)
                self.assertTrue(target.is_file())
            self.assertEqual(list_recordings(tmp), [])

    def test_catalog_cache_not_authoritative_or_mutable(self):
        import hashlib
        with recordings_tmpdir() as tmp:
            path = tmp/"catalog.jsonl"
            path.write_bytes(b'{"t":3,"pos":[0,0,0,0,0,0]}\n{"t":4,"pos":[0,0,0,0,0,0]}\n')
            item = list_recordings()[0]
            self.assertEqual(item["s"], 1)
            original = item["sha256"]
            item["s"] = 999
            with patch("robot_station.traj.read_trajectory", side_effect=AssertionError("重复解析")):
                self.assertEqual(list_recordings()[0]["s"], 1)
            path.write_bytes(path.read_bytes()+b"\n")
            with self.assertRaises(ValueError):
                delete_recording(path.name, expected_sha256=original)
            self.assertEqual(list_recordings()[0]["sha256"], hashlib.sha256(path.read_bytes()).hexdigest())
            (tmp/"busy.jsonl.partial").touch()
            with self.assertRaises(FileExistsError):
                rename_recording(path.name, "busy")
            self.assertTrue(path.is_file())

    def test_resolve_rejects_outside_dir(self) -> None:
        with recordings_tmpdir():
            with self.assertRaises(FileNotFoundError):
                resolve_traj_path("missing.jsonl")
            self.assertTrue(str(recordings_dir()).endswith("recordings") or recordings_dir().is_dir())

    def test_source_tree_uses_repo_recordings(self) -> None:
        old = os.environ.pop("STATION_RECORDINGS_DIR", None)
        try:
            with patch("robot_station.portable.install_root", return_value=None):
                path = recordings_dir()
            self.assertEqual(path, source_recordings_dir())
            self.assertEqual(path.name, "recordings")
            self.assertTrue((path.parent / "run_station.py").is_file())
        finally:
            if old is not None:
                os.environ["STATION_RECORDINGS_DIR"] = old

    def test_portable_install_uses_user_data_dir(self) -> None:
        old_rec = os.environ.pop("STATION_RECORDINGS_DIR", None)
        old_local = os.environ.get("LOCALAPPDATA")
        os.environ["LOCALAPPDATA"] = r"C:\Users\Test\AppData\Local"
        try:
            with patch("robot_station.portable.install_root", return_value=Path(r"C:\install\FAFU_station-refactor")):
                path = recordings_dir()
            self.assertEqual(
                path,
                Path(r"C:\Users\Test\AppData\Local") / "FAFU_station-refactor" / "recordings",
            )
            self.assertNotEqual(path, source_recordings_dir())
        finally:
            if old_rec is None:
                os.environ.pop("STATION_RECORDINGS_DIR", None)
            else:
                os.environ["STATION_RECORDINGS_DIR"] = old_rec
            if old_local is None:
                os.environ.pop("LOCALAPPDATA", None)
            else:
                os.environ["LOCALAPPDATA"] = old_local


if __name__ == "__main__":
    unittest.main()
