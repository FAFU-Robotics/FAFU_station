"""桌面进程发现与恢复。除回环仿真外均使用内存替身，禁止拉起外部站控。"""
from contextlib import ExitStack
from dataclasses import replace
import os
from pathlib import Path
import socket
import tempfile
import threading
import time
import unittest
from unittest.mock import Mock, patch

import station_desktop as sd
from robot_station.config import StationConfig
from robot_station.runtime import station_code_rev
from robot_station.service import Station
from robot_station.web.server import serve_http


class DesktopIdentityTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        self.stack = ExitStack()
        self.addCleanup(self.stack.close)
        self.stack.enter_context(patch.dict(os.environ, {
            "STATION_ALLOW_LIVE_ARM": "0", "STATION_ARM_WATCH": "0", "STATION_CAMERA_WATCH": "0",
            "STATION_RECORDINGS_DIR": str(self.root / "recordings")}))
        self.cfg = StationConfig(arm="sim", camera="mock", robot_id="demo-01",
                                 http_port=15121, motion_port=15122)
        self.stack.enter_context(patch("robot_station.config.load_config", side_effect=lambda: replace(self.cfg)))
        self.stack.enter_context(patch.object(sd, "LOG", self.root / "log"))
        self.stack.enter_context(patch.object(sd, "HOST_LOG", self.root / "child-log"))

    def info(self):
        return {"ok": True, "http_port": self.cfg.http_port, "robot_id": self.cfg.robot_id,
                "boot_rev": station_code_rev(), "motion_config_rev": self.cfg.motion_hash(),
                "live_serial_allowed": False, "arm_allow_motion": False, "arm": "sim"}

    def test_every_attachment_checks_same_versions_permissions_and_identity(self):
        base = self.info()
        port = self.cfg.http_port
        with patch.object(sd, "_port_open", return_value=True), patch.object(sd, "_spawn_local_station") as start:
            with patch.object(sd, "_station_info", return_value=base):
                self.assertEqual(sd._ensure_local_station(port), (True, None))
            for key, bad in (("ok", 1), ("boot_rev", "old"), ("motion_config_rev", None),
                             ("http_port", port+1), ("robot_id", "other"), ("live_serial_allowed", True),
                             ("arm_allow_motion", None)):
                with self.subTest(field=key), patch.object(sd, "_station_info", return_value={**base, key: bad}):
                    self.assertEqual(sd._kickoff_local_station(port), (False, None))
                    self.assertEqual(sd._ensure_local_station(port), (False, None))
            start.assert_not_called()

    def test_offline_desktop_uses_mock_camera_and_refuses_live_config(self):
        self.cfg.arm, self.cfg.camera = "fafu", "auto"
        with (patch.dict(os.environ, {"STATION_DESKTOP_SIM_ONLY": "1"}),
              patch.object(sd.subprocess, "Popen") as popen):
            cfg = sd._desktop_config()
            self.assertEqual((cfg.arm, cfg.camera, cfg.arm_allow_motion), ("sim", "mock", False))
            sd._spawn_local_station()
            self.assertEqual(popen.call_args.args[0][-4:], ["--arm", "sim", "--camera", "mock"])
            self.assertEqual(popen.call_args.kwargs["env"]["STATION_ALLOW_LIVE_ARM"], "0")
            for key in ("arm_allow_motion", "arm_connect_on_start", "arm_watch", "camera_watch"):
                with self.subTest(key=key):
                    setattr(self.cfg, key, True)
                    with self.assertRaises(ValueError):
                        sd._desktop_config()
                    setattr(self.cfg, key, False)

    @unittest.skipUnless(os.name == "nt", "Windows 进程创建标志")
    def test_windows_simulation_stays_in_its_job_without_changing_live_launch(self):
        # 只检查创建参数。拒绝脱离作业时，真机入口不得改用较弱的标志重试。
        base = sd.subprocess.CREATE_NEW_PROCESS_GROUP | sd.subprocess.CREATE_NO_WINDOW
        separate = base | sd.subprocess.CREATE_BREAKAWAY_FROM_JOB
        for web_only in (False, True):
            for backend, live, expected in (("sim", False, base), ("mock", False, base),
                                            ("fafu", False, separate), ("sim", True, separate)):
                self.cfg.arm = backend
                with (self.subTest(backend=backend, live=live, web_only=web_only),
                      patch.object(sd, "_live_arm_wanted", return_value=live),
                      patch.object(sd.subprocess, "Popen", side_effect=PermissionError(5, "denied")) as spawn):
                    self.assertIsNone(sd._spawn_local_station(web_only=web_only))
                    spawn.assert_called_once()
                    self.assertEqual(spawn.call_args.kwargs["creationflags"], expected)

    def test_http_port_probe_always_finishes_request_without_proving_identity(self):
        with patch("robot_station.lock.socket.create_connection") as connect:
            sock = connect.return_value
            sock.recv.side_effect = TimeoutError
            self.assertTrue(sd._port_open("::1", 9510, http=True))
            sock.sendall.assert_called_once_with(
                b"GET /api/ping HTTP/1.1\r\nHost: [::1]:9510\r\nConnection: close\r\n\r\n")
            sock.reset_mock()
            self.assertTrue(sd._port_open("127.0.0.1", 9520))
            sock.sendall.assert_not_called()
            connect.side_effect = ConnectionRefusedError
            self.assertFalse(sd._port_open("127.0.0.1", 9510, http=True))

    def test_motion_address_and_web_port_are_not_hardcoded(self):
        with patch.object(sd, "_port_open", return_value=True) as probe:
            self.assertTrue(sd._motion_up())
            probe.assert_called_once_with(self.cfg.motion_host, self.cfg.motion_port)
        with patch.object(sd, "_port_open", return_value=False), patch.object(sd.subprocess, "Popen") as popen:
            ready, proc = sd._kickoff_local_station(15201)
            self.assertFalse(ready)
            self.assertIs(proc, popen.return_value)
            argv = popen.call_args.args[0]
            self.assertEqual(argv[argv.index("--port")+1], "15201")
            self.assertEqual(argv[argv.index("--expected-motion-config")+1], self.cfg.motion_hash())
            self.assertNotIn("--replace", argv)
            self.assertTrue(popen.call_args.kwargs["stdout"].closed)

    def test_wait_does_not_promote_bare_http_listener_to_ready(self):
        port = self.cfg.http_port
        child = Mock()
        child.poll.side_effect = [None, 1]
        with patch.object(sd, "_port_open", return_value=True), patch.object(sd, "_station_info", return_value={}), \
                patch.object(sd, "_spawn_local_station", return_value=child), patch.object(sd.time, "sleep"):
            self.assertEqual(sd._spawn_and_wait(port, web_only=True), (False, None))

    def test_permission_unknown_cannot_substitute_for_permission_granted(self):
        self.assertFalse(sd._existing_live_station_ok({"arm": "fafu", "arm_allow_motion": True}))
        for item in (1, None, False, "true"):
            self.assertFalse(sd._existing_live_station_ok(
                {"arm": "fafu", "arm_allow_motion": True, "live_serial_allowed": item}))

    def test_reconnect_cannot_write_to_app_files_or_default_bad_port(self):
        conf = self.root/"station_client.conf"
        original = b"HOST=localhost\nPORT=9400\n"
        conf.write_bytes(original)
        api = sd._Api({"window": Mock()}, "/", 9400)
        with patch.object(sd, "CONF", conf), patch.object(sd, "_ensure_local_station", return_value=(False, None)) as start:
            api.reconnect("127.0.0.1", "bad")
            api.reconnect("other", "9400")
            start.assert_not_called()
            api.reconnect("127.0.0.1", "9400")
            start.assert_called_once_with(9400)
        self.assertEqual(conf.read_bytes(), original)

    def test_invalid_desktop_config_does_not_start_child(self):
        conf = self.root/"bad.conf"
        with patch.object(sd, "CONF", conf), patch.object(sd, "_alert"), patch.object(sd.sys, "argv", ["desktop"]), \
                patch.object(sd, "_kickoff_local_station", return_value=(False, None)) as start:
            for body in ("PORT=wrong", "PORT=100\nPORT=101", "PATH=//other", "PORT=15122", "HOST=external"):
                with self.subTest(body=body):
                    start.reset_mock()
                    conf.write_text(body, encoding="utf-8")
                    self.assertEqual(sd.main(), 1)
                    start.assert_not_called()

    def test_missing_child_isolation_stops_launch_before_popen(self):
        with patch("robot_station.portable.child_env", side_effect=RuntimeError("isolation")), \
                patch.object(sd.subprocess, "Popen") as start:
            self.assertIsNone(sd._spawn_local_station())
            start.assert_not_called()

    def test_real_http_snapshot_binds_frozen_config_to_web_identity(self):
        with socket.socket() as probe:
            probe.bind(("127.0.0.1", 0))
            port = probe.getsockname()[1]
        self.cfg.http_port = port
        self.cfg.open_browser = False
        station = Station(self.cfg)
        stop = threading.Event()
        web = threading.Thread(target=serve_http, args=(station, self.cfg, stop), daemon=True)
        station.start()
        web.start()
        try:
            deadline = time.monotonic()+6
            while time.monotonic() < deadline and not sd._port_open("127.0.0.1", port, http=True):
                time.sleep(.03)
            info = sd._station_info(port)
            self.assertEqual(info.get("motion_config_rev"), self.cfg.motion_hash())
            with patch.object(sd, "_motion_up", return_value=True), patch.object(sd, "_spawn_local_station") as start:
                self.assertEqual(sd._kickoff_local_station(port), (True, None))
                self.cfg.arm_speed_deg_s += 1
                self.assertEqual(sd._kickoff_local_station(port), (False, None))
                start.assert_not_called()
        finally:
            stop.set()
            web.join(timeout=5)
            station.stop()
        self.assertFalse(web.is_alive())
