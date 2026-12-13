"""控制文件和请求按同一批字段执行，不能在导入中默默丢掉约束。"""
import json
import tempfile
import unittest
from pathlib import Path

from robot_station.connection import CONTROL_PROTOCOL, decode_command
from tests.control_fixture import ProgramFixture
from robot_station.programs import WorkbenchStore, format_script, parse_script, validate_points, validate_tree


class ProgramDataTests(unittest.TestCase):
    def test_misspelled_or_future_constraint_never_turns_into_an_angle_only_command(self):
        for node in (
            {"type": "gripper", "open": False, "releaseAt": "放置"},
            {"type": "gripper", "open": False, "requires_grasp": True},
            {"type": "movej", "point": "A", "q": [1]*6},
            {"type": "movej", "point": "", "q": [1]*6},
            {"type": "if", "condition": "online", "else": [{"type": "wait"}]},
            {"type": "replay", "file": "A.jsonl", "scale": .1},
            {"type": "wait", "second": 10},
            {"type": "wait", "id": False},
            {"type": "movej", "point": "\ud800"},
        ):
            with self.subTest(node=node), self.assertRaises(ValueError):
                validate_tree([{"type": "loop", "children": [node]}])

    def test_waypoint_typos_must_not_silently_rename_a_target(self):
        for name in (None, False, "", 0):
            with self.subTest(name=name), self.assertRaises(ValueError):
                validate_points([{"name": name, "q": [0]*6}])
        with self.assertRaises(ValueError):
            validate_points([{"Name": "放置", "q": [0]*6}])

    def test_script_roundtrip_preserves_exact_float_and_release_requirement(self):
        script = """movej("A", speed=10.123456789)
sleep(1.123456789123)
replay("检查.jsonl", speed=5.012345678, rate=0.812345678912345)
gripper_close(effort=119, release_at="放置")
movej("放置")
gripper_open()"""
        nodes = parse_script(script)
        self.assertEqual(parse_script(format_script(nodes)), nodes)

    def test_bad_saved_envelopes_are_refused_on_load(self):
        with tempfile.TemporaryDirectory() as tmp:
            store = WorkbenchStore(Path(tmp))
            store.save("试验", [{"type": "wait", "seconds": .5}])
            path = store.root / "programs" / "试验.json"
            for bad in ('{"version":2,"nodes":[]}', '{"version":true,"nodes":[]}', '[]',
                        '{"nodes":[{"type":"gripper","open":false,"open":true}]}',
                        '{"version":1,"nodes":[],"policy":"unknown"}'):
                with self.subTest(bad=bad), self.assertRaises(ValueError):
                    path.write_text(bad, encoding="utf-8")
                    store.load("试验")
            path.write_text('{"nodes":[{"type":"wait","seconds":1}]}', encoding="utf-8")
            self.assertEqual(store.load("试验")["nodes"][0]["seconds"], 1)

    def test_commands_reject_duplicate_keys_and_nonfinite_numbers_before_routing(self):
        for bad in ('{"t":"power","on":false,"on":true}',
                    '{"t":"workbench","action":"run","nodes":[{"open":true,"open":false}]}',
                    '{"t":"arm","q":[0,0,1e1000,0,0,0]}', '{"t":"arm","speed":NaN}',
                    '{"t":"workbench","action":"run","name":"\\uD800"}'):
            for tcp in (False, True):
                with self.subTest(bad=bad, tcp=tcp):
                    self.assertIsNone(decode_command(bad, tcp=tcp))

    def test_invalid_request_id_cannot_be_silently_removed_to_bypass_deduplication(self):
        for tcp in (False, True):
            for value in (False, None, 1.5, 2**53, " ", "x"*129, [], {}):
                packet = {"t":"workbench", "action":"run", "request_id":value}
                with self.subTest(value=value, tcp=tcp):
                    self.assertIsNone(decode_command(json.dumps(packet), tcp=tcp))
                    packet["t"] = "e"
                    emergency = decode_command(json.dumps(packet), tcp=tcp)
                    self.assertEqual(emergency["t"], "e")
                    self.assertNotIn("request_id", emergency)
            self.assertEqual(decode_command('{"t":"home","request_id":0}', tcp=tcp)["request_id"], 0)

    def test_a_malformed_emergency_never_becomes_an_ordinary_action(self):
        for raw in ('{"t":"e","req":NaN}', '{"t":"e","t":"home"}',
                    '{"t":"power","t":"e"}', '{"t":"e","session":"\\ud800"}'):
            with self.subTest(raw=raw):
                self.assertEqual(decode_command(raw, tcp=True)["t"], "e")
        self.assertEqual(decode_command(json.dumps({"t": "home", "cid": "A", "req": 2}), tcp=True)["req"], 2)


class ReviewedDataTests(ProgramFixture):
    def setUp(self):
        super().setUp()
        self.library = WorkbenchStore()
        self.a = [{"name": "工位", "q": [3,0,0,0,0,0]}]
        self.b = [{"name": "工位", "q": [8,0,0,0,0,0]}]
        self.library.save_points(self.a)

    def ask(self, action, **kw):
        return self.command(action, control_protocol=CONTROL_PROTOCOL, **kw)

    def check_refused(self, script, **kw):
        ack = self.ask("run", nodes=parse_script(script), **kw)
        if self.core._prepare_th:
            self.core._prepare_th.join(3)
            self.assertFalse(self.core._prepare_th.is_alive())
        self.pump(10)
        self.assertFalse(self.grips or self.sent)
        self.assertFalse(self.core.program.active)
        self.assertTrue(self.core.program.error or ack.get("error"))

    def test_changed_waypoint_cannot_replace_the_reviewed_destination(self):
        version = self.library.catalog().get("points_sha256")
        self.library.save_points(self.b)
        self.check_refused('gripper_open()\nmovej("工位")', assets={"points_sha256": version})

    def test_changed_trajectory_in_unselected_branch_refuses_the_entire_program(self):
        from robot_station.traj import list_recordings
        self.path("path_a")
        version = list_recordings()[0]["sha256"]
        (self.tmp/"path_a.jsonl").write_bytes(self.path("path_b", end=7).read_bytes())
        self.check_refused('gripper_open()\nif robot_is_enabled():\n    sleep(1)\nelse:\n    replay("path_a.jsonl")',
                           assets={"trajectories": {"path_a.jsonl": version}})

    def test_network_job_cannot_skip_review_by_omitting_versions(self):
        self.check_refused('gripper_open()\nmovej("工位")')

    def test_waypoint_write_conflict_preserves_the_first_change(self):
        version = self.library.catalog().get("points_sha256")
        first = self.ask("points_save", points=self.b, points_sha256=version)
        self.assertTrue(first["ok"], first)
        stale = self.ask("points_save", points=self.a, points_sha256=version)
        self.assertFalse(stale["ok"], stale)
        self.assertEqual(self.library.points()[0]["q"], self.b[0]["q"])
        self.assertNotEqual(first["data"]["points_sha256"], version)

    def test_duplicate_waypoint_in_import_and_future_version_keep_original(self):
        version = self.library.catalog().get("points_sha256")
        for raw in ('{"waypoints":[],"waypoints":[]}', '{"version":2,"waypoints":[]}'):
            self.assertFalse(self.ask("points_import", source=raw, points_sha256=version)["ok"])
        self.assertEqual(self.library.points()[0]["q"], self.a[0]["q"])
        valid = self.ask("points_import", source=json.dumps({"waypoints": self.b}), points_sha256=version)
        self.assertTrue(valid["ok"], valid)
        self.assertEqual(self.library.points()[0]["q"], self.b[0]["q"])

    def test_stale_program_cannot_replace_or_delete_the_saved_version(self):
        item = self.library.save("作业", parse_script("sleep(3)"))
        self.library.save("作业", parse_script("sleep(2)"))
        version = item.get("program_sha256")
        for action, kw in (("save", {"nodes": item["nodes"]}), ("delete", {})):
            with self.subTest(action=action):
                ack = self.ask(action, name="作业", program_sha256=version, **kw)
                self.assertFalse(ack["ok"], ack)
                self.assertEqual(self.library.load("作业")["nodes"][0]["seconds"], 2)

    def test_valid_versions_allow_motion_and_freeze_the_original_inputs(self):
        from robot_station.traj import list_recordings
        self.path("after", start=3, end=4)
        digest = list_recordings()[0]["sha256"]
        assets = {"points_sha256": self.library.catalog()["points_sha256"],
                  "trajectories": {"after.jsonl": digest}}
        task = self.program('movej("工位")\nreplay("after.jsonl")', assets=assets,
                            control_protocol=CONTROL_PROTOCOL)
        self.library.save_points(self.b)
        self.until(lambda: not task.active, ticks=500)
        self.assertEqual(task.status, "completed", task.error)
        self.assertLessEqual(max(q[0] for _, q in self.sent), 4.001)

    def test_run_snapshot_has_verified_target_without_exposing_the_mutable_plan(self):
        task = self.program('movej("工位")')
        self.pump(1)
        actual = task.snapshot()["current_node"]
        self.assertEqual(actual["point"], "工位")
        self.assertEqual(actual["q"], [3,0,0,0,0,0])
        actual["q"][0] = 100
        self.assertEqual(task.snapshot()["current_node"]["q"][0], 3)
        self.assertEqual(task.current["q"][0], 3)

    def test_current_trajectory_only_exposes_metadata_and_verified_hash(self):
        self.path("one", start=1, end=5)
        task = self.program('replay("one.jsonl")')
        self.pump(1)
        node = task.snapshot()["current_node"]
        self.assertEqual(node["sha256"], task.plan.sources[0][1])
        self.assertEqual(node["type"], "replay")
        self.assertNotIn("trajectory", node)
        json.dumps(node, allow_nan=False)
