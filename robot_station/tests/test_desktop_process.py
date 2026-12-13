"""真实双进程交接。临时应用副本、私有进程登记、仿真臂和假相机。"""
import os
from pathlib import Path
import shutil
import socket
import tempfile
import time
import unittest
from contextlib import ExitStack
from unittest.mock import patch

import station_desktop as desktop
from robot_station.config import load_config
from robot_station.maintenance import _record, request_exit


ROOT = Path(__file__).resolve().parents[1]


class DesktopProcessTests(unittest.TestCase):
    def test_web_restart_preserves_one_simulated_motion_and_refuses_config_drift(self):
        # 登记目录必须只含本测试拉起的进程。绝不更换其它用户正在用的站控。
        with tempfile.TemporaryDirectory(prefix="station-pair-") as tmp, ExitStack() as stack:
            root = Path(tmp)
            app = root / "app"
            app.mkdir()
            for name in ("run_station.py", "station_desktop.py"):
                shutil.copyfile(ROOT/name, app/name)
            shutil.copytree(ROOT/"robot_station", app/"robot_station", ignore=shutil.ignore_patterns(
                "__pycache__", "*.pyc", "*.log", "*recordings*", ".git", "*.jsonl"))
            (app / "urdf").mkdir()
            for path in (ROOT / "urdf").glob("fafu_baseV*.urdf"):
                shutil.copyfile(path, app/"urdf"/path.name)
            cfg_path = app / "configs/station.yaml"
            cfg_path.parent.mkdir()
            with socket.socket() as web, socket.socket() as motion:
                web.bind(("127.0.0.1", 0))
                motion.bind(("127.0.0.1", 0))
                http_port, motor_port = web.getsockname()[1], motion.getsockname()[1]
            station = ("arm: sim\ncamera: mock\nopen_browser: false\narm_connect_on_start: false\n"
                       f"motion_port: {motor_port}\nhttp_port: {http_port}\nrobot_id: isolated-demo\n")
            cfg_path.write_text(station, encoding="utf-8")
            stack.enter_context(patch.dict(os.environ, {
                "STATION_ALLOW_LIVE_ARM": "0", "STATION_ARM_WATCH": "0", "STATION_CAMERA_WATCH": "0",
                "STATION_NO_BROWSER": "1", "STATION_PORTABLE": "0", "STATION_INSTALL_ROOT": "", "APPDIR": "",
                "FAFU_ARM_SDK": str(ROOT.parent / "fafu_arm_sdk"),
                "TEMP": tmp, "TMP": tmp, "TMPDIR": tmp, "STATION_URDF_DIR": str(app / "urdf"),
                "STATION_RECORDINGS_DIR": str(root / "recordings")}))
            stack.enter_context(patch.object(tempfile, "tempdir", tmp))
            stack.enter_context(patch("robot_station.config.load_config", side_effect=lambda: load_config(cfg_path)))
            stack.enter_context(patch.object(desktop, "_repo_root", return_value=app))
            stack.enter_context(patch.object(desktop, "LOG", root / "desktop.log"))
            stack.enter_context(patch.object(desktop, "HOST_LOG", root / "web.log"))
            stack.enter_context(patch.object(desktop, "WAIT_S", 10.0))
            web_processes = []

            def spawn(web_only):
                process = desktop._spawn_local_station(web_only=web_only, port=http_port)
                self.assertIsNotNone(process, desktop.LOG.read_text(encoding="utf-8"))
                web_processes.append(process)
                return process

            def expect_ready(process):
                if not desktop._wait_ready("127.0.0.1", http_port, desktop.WAIT_S, process):
                    self.fail(desktop.HOST_LOG.read_text(encoding="utf-8", errors="replace")[-1600:])
                info = desktop._station_info(http_port)
                self.assertEqual((info["arm"], info["robot_id"]), ("sim", "isolated-demo"))
                self.assertIs(info["live_serial_allowed"], False)
                self.assertIs(info["arm_allow_motion"], False)
                self.assertEqual(desktop._ensure_local_station(http_port), (True, None))

            def retire_web(proc):
                self.assertTrue(request_exit("web", http_port, expected_pid=proc.pid))
                self.assertEqual(proc.wait(timeout=7), 0)

            owner = _record("motion", motor_port)
            try:
                first = spawn(False)
                expect_ready(first)
                original = owner.read_text(encoding="ascii")
                self.assertNotEqual(int(original.split()[0]), first.pid)
                retire_web(first)
                self.assertTrue(desktop._motion_up())
                self.assertEqual(owner.read_text(encoding="ascii"), original)

                cfg_path.write_text(station.replace("isolated-demo", "other-demo"), encoding="utf-8")
                stale = spawn(True)
                deadline = time.monotonic()+7
                while time.monotonic() < deadline and stale.poll() is None:
                    self.assertFalse(desktop._port_open("127.0.0.1", http_port),
                                     "不得把启动配置不符的网页发布给已有运动进程")
                    time.sleep(.05)
                self.assertEqual(stale.poll(), 1)
                self.assertEqual(owner.read_text(encoding="ascii"), original)

                cfg_path.write_text(station, encoding="utf-8")
                restored = spawn(True)
                expect_ready(restored)
                self.assertEqual(owner.read_text(encoding="ascii"), original)
                retire_web(restored)
            finally:
                for child in web_processes:
                    if child.poll() is None:
                        request_exit("web", http_port, expected_pid=child.pid)
                        child.wait(timeout=8)
                if owner.is_file():
                    pid = int(owner.read_text(encoding="ascii").split()[0])
                    self.assertTrue(request_exit("motion", motor_port, expected_pid=pid))
                    deadline = time.monotonic()+6
                    while time.monotonic() < deadline and desktop._motion_up():
                        time.sleep(.05)
                self.assertFalse(owner.exists())
                self.assertFalse(desktop._motion_up())
                self.assertFalse(desktop._port_open("127.0.0.1", http_port))
                self.assertNotIn("InvalidMessage: did not receive a valid HTTP request",
                                 desktop.HOST_LOG.read_text(encoding="utf-8", errors="replace"))
