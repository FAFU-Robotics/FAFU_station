"""五步复查工具本身需能检出假阴性，不依赖本机私有程序。"""
import json
import struct
import tempfile
import unittest
from pathlib import Path

from scripts.check_gripper_job import prepare, sample, verify


class ProbeTests(unittest.TestCase):
    def test_only_copies_selected_artifacts_and_preserves_sources(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            sample(root)
            (root / "unrelated.jsonl").write_bytes(b"other")

            def inventory():
                return {p.relative_to(root): p.read_bytes() for p in root.rglob("*") if p.is_file()}

            before = inventory()
            with tempfile.TemporaryDirectory() as out:
                folder = Path(out)
                _, meta = prepare(folder, root, "probe")
                self.assertFalse(meta["synthetic"])
                self.assertEqual([p["frames"] for p in meta["paths"]], [21, 21])
                self.assertFalse((folder / "unrelated.jsonl").exists())
            self.assertEqual(inventory(), before)

    def test_reject_motion_channel_and_invalid_name_before_loading_sdk(self):
        with tempfile.TemporaryDirectory() as src, tempfile.TemporaryDirectory() as out:
            root, folder = Path(src), Path(out)
            sample(root)
            with self.assertRaises(ValueError):
                prepare(folder, root, "../probe")
            data = [json.loads(line) for line in (root / "b.jsonl").read_text().splitlines()]
            data[-1]["gpos"] = .1
            (root / "b.jsonl").write_text("\n".join(json.dumps(row) for row in data))
            with self.assertRaisesRegex(RuntimeError, "平坦"):
                prepare(folder, root, "probe")

    def test_detects_one_changed_target_even_without_a_dispatch_event(self):
        def jaw(effort, q):
            return 7, "01000A0620" + "00" * 6 + struct.pack("<hh", effort, q).hex()

        def group(q):
            return 0x90, (struct.pack("<h", q) + bytes(34) + b"\x00\x80" * 3).hex()

        nodes = [{"id": str(i)} for i in range(5)]
        trace = [{"run": "r", "event": op, "node": node["id"]}
                 for node in nodes[:3] for op in ("dispatch", "verified")]
        job = {"run_id": "r", "status": "error", "completed": 3, "error": "position 已过期"}
        controls = [jaw(0, 0), group(10), jaw(300, 2916)]

        def check(encoder):
            return verify("offline_before", job, {}, nodes, controls + [group(encoder)], 3, trace)

        self.assertEqual(check(10)["post_wait_targets"], 1)
        with self.assertRaisesRegex(RuntimeError, "偏离"):
            check(11)
        trace.append({"run": "r", "event": "dispatch", "node": "4"})
        with self.assertRaises(RuntimeError):
            check(10)
