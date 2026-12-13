"""防止离线回归误选真机测试或使用现场数据。"""
import os
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import yaml

from scripts import check_offline as runner


class OfflineSuiteTests(unittest.TestCase):
    def test_no_sdk_discovery_or_interactive_programs(self):
        tasks = list(runner.commands("all"))
        self.assertEqual([label for label, _, _ in tasks], [
            "ctest", "preflight", "smoke_test.py", "offline_checks.py",
            "test_offline_feedback.py", "test_offline_models.py", "test_offline_teach.py",
            "test_offline_udev.py", "test_offline_planner.py", "station", "job"])
        for label, cwd, cmd in tasks:
            with self.subTest(label=label):
                self.assertNotIn("--ports", cmd)
                if label == "ctest":
                    self.assertIn("^offline_", cmd)
                    self.assertIn("--no-tests=error", cmd)
                elif label in ("job", "smoke_test.py"):
                    self.assertIn("--offline", cmd)
                if "discover" in cmd:
                    self.assertEqual((cwd, label), (runner.ROOT, "station"))
                    self.assertEqual(cmd[cmd.index("-s") + 1], "tests")
                if label.endswith(".py"):
                    self.assertIn(str(runner.SDK / "fafu_robot_python" / "tests" / label), cmd)

    def test_environment_cannot_inherit_live_paths_or_user_models(self):
        with tempfile.TemporaryDirectory() as temp, patch.dict(os.environ, {
            "FAFU_ARM_SDK": "old", "APPDIR": "old", "STATION_ALLOW_LIVE_ARM": "1",
            "STATION_ARM_WATCH": "1", "STATION_CAMERA_WATCH": "1", "STATION_INSTALL_ROOT": "old",
            "STATION_RECORDINGS_DIR": "user", "STATION_URDF_DIR": "user", "PYTHONOPTIMIZE": "2",
        }):
            env = runner.environment(Path(temp))
            self.assertEqual(os.environ["STATION_ALLOW_LIVE_ARM"], "1")
            self.assertEqual(env["FAFU_ARM_SDK"], str(runner.SDK))
            for key in ("STATION_ALLOW_LIVE_ARM", "STATION_ARM_WATCH", "STATION_CAMERA_WATCH"):
                self.assertEqual(env[key], "0")
            for key in ("APPDIR", "STATION_INSTALL_ROOT", "PYTHONOPTIMIZE"):
                self.assertNotIn(key, env)
            self.assertEqual(Path(env["STATION_RECORDINGS_DIR"]).parent, Path(temp))
            models = Path(env["STATION_URDF_DIR"])
            self.assertEqual(models.parent, Path(temp))
            self.assertEqual(set(p.name for p in models.iterdir()), set(runner.MODELS))

    def test_no_commands_run_when_listing_or_after_failure(self):
        with patch.object(runner.subprocess, "run") as run, patch("builtins.print"):
            self.assertEqual(runner.main(["--list"]), 0)
            run.assert_not_called()
            run.return_value.returncode = 7
            self.assertEqual(runner.main([]), 7)
            run.assert_called_once()
            self.assertFalse(Path(run.call_args.kwargs["env"]["STATION_URDF_DIR"]).exists())

    def test_workflow_builds_the_matching_in_memory_extension(self):
        path = runner.ROOT.parent / ".github/workflows/control-offline.yml"
        workflow = yaml.safe_load(path.read_text(encoding="utf-8"))
        jobs = workflow["jobs"]["regression"]
        self.assertEqual(jobs["env"]["STATION_ALLOW_LIVE_ARM"], "0")
        commands = [s["run"] for s in jobs["steps"] if "run" in s]
        self.assertTrue(any("-OfflineTests" in cmd for cmd in commands))
        self.assertTrue(any("--offline-tests" in cmd for cmd in commands))
        self.assertIn("scripts/check_offline.py", commands[-1])
