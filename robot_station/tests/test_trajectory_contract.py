"""轨迹原始语义、编辑与冻结执行的跨入口回归，完全离线。"""
from __future__ import annotations

import hashlib
import json
import math
import threading
import unittest
from dataclasses import FrozenInstanceError
from unittest.mock import patch

import numpy as np

from robot_station.adapters.fafu_kin import DEFAULT_LIMITS, forward_pose
from robot_station.grav_urdf import list_gravity_urdfs, load_selected_dynamics
from robot_station.traj import TrajectoryWriter, list_recordings, prepare_playback, resolve_traj_path
from robot_station.trajectory_data import checked_row, MAX_FRAMES, read_trajectory, validate_frames
from robot_station.trajectory_playback import Budget, PathSpec, prepare_file, tool_heights
from robot_station.trajectory_workspace import migrate_joints, process_trajectory, snapshot_path
from tests.test_traj import recordings_tmpdir


def row(t=0.0, deg=0.0, **extra):
    return {"t": t, "pos": [math.radians(deg), 0, 0, 0, 0, 0], **extra}


class TrajectoryContractTests(unittest.TestCase):
    def setUp(self):
        cm = recordings_tmpdir()
        self.tmp = cm.__enter__()
        self.addCleanup(cm.__exit__, None, None, None)
        self.spec = PathSpec(DEFAULT_LIMITS, (8, 75), load_selected_dynamics())

    def put(self, rows, name="raw", **header):
        path = self.tmp / (name+".jsonl")
        items = ([{"kind": "traj", **header}] if header else []) + rows
        path.write_text("".join(json.dumps(x)+"\n" for x in items), encoding="utf-8")
        return path

    def test_reader_gives_other_threads_time_and_rechecks_cancel_before_next_batch(self):
        path = self.put([row(i*.01) for i in range(131)])
        cancel = threading.Event()
        delays = []

        def yield_to_control(delay):
            delays.append(delay)
            if delay > 0:
                cancel.set()

        with patch("robot_station.trajectory_data.time") as timer:
            timer.perf_counter.side_effect = [10., 10.001, 10.007, 10.008]
            timer.sleep.side_effect = yield_to_control
            with patch("robot_station.trajectory_data.checked_row", wraps=checked_row) as checked:
                with self.assertRaises(InterruptedError):
                    read_trajectory(path, cancel=cancel)
                self.assertEqual(checked.call_count, 128)
        self.assertEqual(delays, [0, .001])

    def test_c09_rejects_syntax_and_duplicate_keys(self):
        path = self.tmp / "syntax.jsonl"
        for text in ("{", "[]", "1", '{"t":2}', '{"t":0,"t":1,"pos":[0,0,0,0,0,0]}',
                     '{"kind":"traj","v":1}\n{"kind":"traj"}', '{"kind":"traj","v":9}'):
            path.write_text(text+"\n"+json.dumps(row())+"\n"+json.dumps(row(1)), encoding="utf-8")
            with self.subTest(text=text), self.assertRaisesRegex(ValueError, "行"):
                prepare_file(path, self.spec)
            self.assertTrue(list_recordings()[0]["error"])

    def test_c09_rejects_numeric_shape_and_time_before_reduction(self):
        for key, invalid in {"pos": [[0]*5, [0]*7, [True]*6, [math.nan]*6, [math.inf]*6, ["0"]*6],
                             "vel": [[0]*5, [math.inf]*6, None],
                             "t": [-1, math.inf, math.nan, False, None],
                             "gpos": [math.inf, math.nan, True, "0"], "gvel": [math.nan, math.inf]}.items():
            for value in invalid:
                bad = {**row(0.2), key: value}
                path = self.put([row(), bad, row(0.2), row(0.4)])
                with self.subTest(key=key, value=value), self.assertRaises(ValueError):
                    prepare_file(path, self.spec)
        for rows in ([], [row(0)], [row(), row()], [row(), row(1), row(0.5)],
                     [row(), row(0.2, 200), row(0.2), row(1)]):
            with self.subTest(rows=rows), self.assertRaises(ValueError):
                prepare_file(self.put(rows), self.spec)

    def test_duplicate_last_wins_for_editor_and_playback(self):
        rows = [row(4), row(4.1, 1), row(4.1, 2), row(4.2, 4)]
        data = prepare_file(self.put(rows), self.spec)
        self.assertEqual(data.duplicates, 1)
        self.assertAlmostEqual(data.sample(0.1)[0][0], validate_frames(rows)[1]["pos"][0])
        with self.assertRaisesRegex(ValueError, "冲突"):
            read_trajectory(self.put([row(gpos=0.3), row(gpos=0.4), row(1, gpos=0.4)]))

    def test_c07_explicit_and_legacy_classification(self):
        for declaration, extra, kind in [(None, {}, "legacy_none"), (None, {"gpos": 0}, "flat"),
                                         ("none", {}, "none"), ("none", {"gpos": None}, "none"),
                                         ("required", {"gpos": 1.2}, "flat")]:
            meta = {} if declaration is None else dict(v=2, gripper_channel=declaration)
            path = self.put([row(**extra), row(1, **extra)], **meta)
            prepared = prepare_file(path, self.spec)
            self.assertEqual(prepared.channel.kind, kind)
            self.assertIsNone(prepared.sample(0.5)[1])
            saved = process_trajectory(path.name, [{"type": "reverse"}], save=True)
            copy = prepare_file(self.tmp/saved["name"], self.spec)
            self.assertFalse(copy.channel.active)
            self.assertEqual(copy.channel.kind, "none" if kind == "legacy_none" else kind)

    def test_c07_ambiguous_preview_and_hash_bound_migration(self):
        for first in [row(), row(gpos=None, gvel=0), row(gpos=None, gvel=None)]:
            path = self.put([first, row(1, gpos=None)])
            original = path.read_bytes()
            preview = process_trajectory(path.name)
            self.assertEqual(preview["channel"], "ambiguous")
            with self.assertRaisesRegex(ValueError, "迁移"):
                prepare_file(path, self.spec)
            with self.assertRaises(ValueError):
                process_trajectory(path.name, save=True)
            sha = hashlib.sha256(original).hexdigest()
            for digest, confirm in [(sha, False), (sha, "true"), ("0"*64, True)]:
                with self.assertRaises(ValueError):
                    migrate_joints(path.name, digest, confirm)
            result = migrate_joints(path.name, sha, True)
            new = read_trajectory(self.tmp/result["name"])
            self.assertEqual(new.channel.kind, "none")
            self.assertEqual(new.header["source_sha256"], sha)
            self.assertEqual(path.read_bytes(), original)
            self.assertFalse(prepare_file(self.tmp/result["name"], self.spec).channel.active)

    def test_c07_partial_and_contradictions_fail_closed(self):
        for declaration, rows in [
            ("required", [row(), row(1)]), ("required", [row(gpos=None), row(1, gpos=None)]),
            (None, [row(gpos=1., gvel=None), row(1, gpos=1.)]),
            (None, [row(gvel=None), row(1)]),
            ("none", [row(gpos=0), row(1, gpos=0)]), ("none", [row(gvel=2), row(1)]),
            (None, [row(gpos=1.2), row(0.1), row(0.2, gpos=1.2)]),
            (None, [row(gpos=1.2), row(0.1, gpos=None), row(0.2, gpos=1.2)]),
        ]:
            with self.subTest(declaration=declaration, rows=rows):
                meta = {} if declaration is None else dict(v=2, gripper_channel=declaration)
                p = self.put(rows, **meta)
                with self.assertRaises(ValueError):
                    prepare_file(p, self.spec)
                with self.assertRaises(ValueError):
                    process_trajectory(p.name, save=True)
                if declaration is None:
                    with self.assertRaises(ValueError):
                        prepare_playback(rows)

    def test_c09_freeze_bytes_and_reject_bad_versions_limits_and_speed(self):
        path = self.put([row(), row(1, 10)])
        frozen = prepare_file(path, self.spec)
        self.assertIsInstance(frozen.data, bytes)
        with self.assertRaises(FrozenInstanceError):
            frozen.duration = 77
        self.put([row(), row(1, -10)])
        q, _ = frozen.sample(1)
        self.assertAlmostEqual(q[0], math.radians(10))
        q[0] = 1000
        self.assertAlmostEqual(frozen.sample(1)[0][0], math.radians(10))
        self.assertNotEqual(prepare_file(path, self.spec).sha256, frozen.sha256)
        for meta in [dict(v=2), dict(v=1, model_sha256="a"*64), dict(n=7), dict(n=5)]:
            with self.assertRaises(ValueError):
                prepare_file(self.put([row(), row(1)], **meta), self.spec)
        with self.assertRaisesRegex(ValueError, "夹爪超出"):
            prepare_file(self.put([row(gpos=0.0), row(1, gpos=1.0)]), self.spec)
        with self.assertRaisesRegex(ValueError, "峰值"):
            prepare_file(self.put([row(), row(0.1, 20)]), self.spec)
        prepare_file(path, self.spec, rate=0.5)
        with self.assertRaisesRegex(ValueError, "工具高度"):
            prepare_file(self.put([row(), row(1, pos=[0, 1, 0, 0, 0, 0])]), self.spec)
        with self.assertRaises(FileNotFoundError):
            resolve_traj_path("../raw.jsonl")

    def test_c06_short_turn_and_dwell_survive_resampling(self):
        rows = [row(gpos=1.0), row(0.003, gpos=0.4), row(0.004, gpos=0.4),
                row(0.005, gpos=1), row(0.1, gpos=1.0)]
        path = self.put(rows)
        frozen = prepare_file(path, self.spec)
        self.assertTrue(frozen.channel.active)
        self.assertAlmostEqual(frozen.sample(0.0035)[1], 0.4)
        self.assertIn(0.003, frozen.stops)
        self.assertIn(0.005, frozen.stops)
        saved = process_trajectory(path.name, [{"type": "resample", "hz": 10}], save=True)
        other = prepare_file(self.tmp/saved["name"], self.spec)
        self.assertAlmostEqual(other.sample(0.003)[1], 0.4)
        self.assertEqual(other.duration, 0.1)

    def test_c23_merge_different_flat_or_absent_no_synthetic_grip(self):
        source = self.put([row(gpos=0.2), row(1, gpos=0.2)])
        for extra in ({"gpos": 1.2}, {}):
            other = self.put([row(**extra), row(1, **extra)], "other")
            saved = process_trajectory(source.name, [{"type": "merge", "file": other.name}], save=True)
            new = read_trajectory(self.tmp/saved["name"])
            self.assertEqual(new.channel.kind, "none")
            self.assertEqual(process_trajectory(saved["name"])["channel"], "none")
            frozen = read_trajectory(snapshot_path(new.header["edit_history"]["source"]))
            self.assertEqual(frozen.channel.kind, "flat")
            self.assertEqual(frozen.channel.source, "legacy")
        active = self.put([row(gpos=0.2), row(1, gpos=1.2)], "active")
        with self.assertRaises(ValueError):
            process_trajectory(source.name, [{"type": "merge", "file": active.name}], save=True)

    def test_c20_vectorized_heights_match_selected_fk(self):
        rows = np.random.default_rng(731).uniform(-1, 1, size=(22, 6))
        for name in list_gravity_urdfs():
            model = load_selected_dynamics(name)
            actual = [forward_pose(q, model=model)[0][2] for q in rows]
            np.testing.assert_allclose(tool_heights(rows, model), actual, rtol=0, atol=1e-12)

    def test_c24_duration_memory_and_cancel_before_allocation(self):
        path = self.put([row(), row(0.5)])
        for budget in (Budget(raw=1), Budget(prepared=50), Budget(size=1)):
            with self.assertRaisesRegex(ValueError, "预算"):
                prepare_file(path, self.spec, budget=budget)
        budget = Budget(raw=3)
        prepare_file(path, self.spec, budget=budget)
        with self.assertRaisesRegex(ValueError, "预算"):
            prepare_file(path, self.spec, budget=budget)
        for t in (MAX_FRAMES * 0.01, 1e200):
            with patch("robot_station.trajectory_playback.np.linspace", side_effect=AssertionError):
                with self.assertRaisesRegex(ValueError, "预算"):
                    prepare_file(self.put([row(), row(t)]), self.spec)
        cancel = threading.Event()
        cancel.set()
        with self.assertRaises(InterruptedError):
            prepare_file(path, self.spec, cancel=cancel)

    def test_c19_failed_writer_cannot_publish_partial(self):
        path = self.tmp/"archive.jsonl"
        w = TrajectoryWriter(path, teach="soft", mode="Position", n=6)
        w.log([0]*6, [0]*6)
        self.assertFalse(path.exists())
        with self.assertRaises(ValueError):
            w.log([1]*6, [0]*6, 0.5)
        with self.assertRaises(ValueError):
            w.close()
        self.assertFalse(path.exists())
        self.assertFalse(list(self.tmp.glob("*.partial")))
        w = TrajectoryWriter(path, teach="soft", mode="Position", n=6)
        w.log([0]*6, [0]*6)
        w.log([0]*6, [0]*6)
        w.close()
        self.assertEqual(read_trajectory(path).channel.kind, "none")

    def test_c23_changed_history_detected_on_open(self):
        source = self.put([row(), row(1, 2)])
        other = self.put([row(0, 4), row(1, 6)], "other")
        for changed in ("source", "merge"):
            saved = process_trajectory(source.name, [{"type": "merge", "file": other.name}], save=True)
            path = self.tmp/saved["name"]
            self.assertEqual(saved["file_sha256"], hashlib.sha256(path.read_bytes()).hexdigest())
            header = read_trajectory(path).header
            history = header["edit_history"]
            key = history["source"] if changed == "source" else history["operations"][0]["merge_source"]
            snapshot = snapshot_path(key)
            snapshot.write_bytes(snapshot.read_bytes()+b"\n")
            with self.assertRaisesRegex(ValueError, "快照"):
                process_trajectory(path.name)
            self.assertEqual(prepare_file(path, self.spec).sha256, saved["file_sha256"])

    def test_c23_preview_digest_conflict_blocks_save(self):
        source = self.put([row(), row(1, 2)])
        before = process_trajectory(source.name)
        self.put([row(), row(1, 4)])
        with self.assertRaisesRegex(ValueError, "变化"):
            process_trajectory(source.name, [], save=True, expected_sha256=before["file_sha256"])
        self.assertEqual(list(self.tmp.glob("*.jsonl")), [source])
