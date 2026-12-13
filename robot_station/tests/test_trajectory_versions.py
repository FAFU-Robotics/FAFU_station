"""预览、编辑、导出、保存与执行之间的内容一致性。使用临时录制目录。"""
import hashlib
import json
import unittest
from unittest.mock import patch

from robot_station import control_json
from robot_station.trajectory_data import read_trajectory
from robot_station.trajectory_workspace import process_trajectory
from tests.control_fixture import ProgramFixture
from tests.test_traj import recordings_tmpdir


class VersionTests(unittest.TestCase):
    def setUp(self):
        context = recordings_tmpdir()
        self.root = context.__enter__()
        self.addCleanup(context.__exit__, None, None, None)
        self.source = self.make("one", 0.1)
        self.other = self.make("two", 0.2)
        self.ops = [{"type": "merge", "file": self.other.name}]

    def make(self, stem, endpoint):
        path = self.root / (stem + ".jsonl")
        rows = [{"t": t, "pos": [q, .7, .7, 0, 0, 0]} for t, q in ((0, 0.), (1, endpoint))]
        path.write_text("".join(json.dumps(row)+"\n" for row in rows), encoding="utf-8")
        return path

    def test_merge_preview_carries_other_file_version_into_save(self):
        preview = process_trajectory(self.source.name, self.ops)
        self.assertNotIn("merge_sha256", self.ops[0])
        sha = hashlib.sha256(self.other.read_bytes()).hexdigest()
        self.assertEqual(preview["operations"][0].get("merge_sha256"), sha)
        self.make("two", .3)
        for key in ("operations", "future"):
            args = {"operations": [], key: preview["operations"]}
            with self.subTest(key=key), self.assertRaisesRegex(ValueError, "变化|替换"):
                process_trajectory(self.source.name, save=True, dest="invalid", **args)
        self.assertFalse((self.root / "invalid.jsonl").exists())

    def test_failed_history_has_no_orphan_snapshot_and_will_not_publish_a_copy(self):
        for options in ({"operations": self.ops+[{"type":"smooth","window":-1}]},
                        {"operations": [], "future":[{"type":"not-an-operation"}]},
                        {"operations": [], "future":[{"type":"speed","factor":0}]},
                        {"operations": [], "future":"", "dest":"bad-future"}):
            with self.subTest(options=options):
                with self.assertRaises(ValueError):
                    process_trajectory(self.source.name, save=True, **options)
                self.assertEqual(set(self.root.rglob("*.jsonl")), {self.source, self.other})

    def test_same_length_replacement_cannot_be_downloaded_as_previewed_data(self):
        from robot_station.traj import download_recording
        source = self.source.read_bytes()
        sha = hashlib.sha256(source).hexdigest()
        self.assertEqual(download_recording(self.source.name, sha)[1], source)
        self.make("one", .4)
        self.assertEqual(len(self.source.read_bytes()), len(source))
        with self.assertRaisesRegex(ValueError, "变化"):
            download_recording(self.source.name, sha)

    def test_unstable_reader_does_not_freeze_a_mixture_as_one_trajectory(self):
        decode = control_json.loads
        calls = []
        def change(raw):
            if not calls:
                with self.source.open("ab") as fh:
                    fh.write(b"\n")
            calls.append(raw)
            return decode(raw)
        with patch.object(control_json, "loads", side_effect=change):
            with self.assertRaisesRegex(ValueError, "变化"):
                read_trajectory(self.source, packed=True)


class MotionVersionTests(ProgramFixture):
    def test_network_operations_require_the_displayed_file_version(self):
        source = self.path("one", end=0)
        self.core._session_required = True
        session = self.core._connection_session
        for action in ("traj_endpoint", "traj_execute", "traj_record", "traj_process", "replay"):
            with self.subTest(action=action):
                reply = self.core.handle({"t": "replay" if action=="replay" else "workbench",
                    "cid": "operator", "action": action, "file": source.name, "operations": [],
                    "session": session, "hold_id":"unversioned", "request_id":"attempt-"+action})
                self.assertFalse(reply["ok"], reply.get("error"))
                self.assertIn("版本", reply["error"])
        self.assertFalse(self.sent or self.grips or self.arm.poll().recording)

    def test_cannot_store_unversioned_merge_on_network_save(self):
        source = self.path("one", end=0)
        other = self.path("two", end=0)
        self.core._session_required = True
        op = {"type":"merge", "file":other.name}
        reply = self.core.handle({"t":"workbench", "cid":"operator", "action":"traj_process", "save":True,
            "source_sha256":hashlib.sha256(source.read_bytes()).hexdigest(), "file":source.name,
            "operations":[op], "name":"unversioned"})
        self.assertFalse(reply["ok"])
        self.assertIn("版本", reply["error"])
        self.assertFalse((self.tmp/"unversioned.jsonl").exists())
