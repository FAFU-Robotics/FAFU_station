from __future__ import annotations

import shutil
import subprocess
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
NODE = shutil.which("node")


@unittest.skipUnless(NODE, "node not installed")
class CmdQueueJsTests(unittest.TestCase):
    def test_queue_semantics(self):
        self.run_node("cmd_queue.test.js")

    def test_device_state(self):
        self.run_node("control_state.test.js")

    def run_node(self, name):
        script = ROOT / "tests" / "js" / name
        self.assertTrue(script.is_file(), script)
        proc = subprocess.run(
            [NODE, str(script)],
            capture_output=True,
            text=True,
            encoding="utf-8",
            timeout=60,
        )
        self.assertEqual(proc.returncode, 0, proc.stdout + "\n" + proc.stderr)
