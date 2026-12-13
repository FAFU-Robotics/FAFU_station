"""配置解析与启动前置校验。无串口、摄像头或子进程。"""
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

from robot_station.adapters.arm import build_arm
from robot_station.adapters.fafu_arm import FafuArm
from robot_station.config import StationConfig, load_config
from robot_station.motion import MotionCore
from robot_station.service import main, motion_argv


class ConfigContractTests(unittest.TestCase):
    def test_explicit_missing_file_cannot_load_other_defaults(self):
        with tempfile.TemporaryDirectory() as raw:
            with self.assertRaises((ValueError, FileNotFoundError)):
                load_config(Path(raw) / "user.yaml")

    def test_duplicate_flags_empty_and_malformed_values_cannot_become_permissions(self):
        with tempfile.TemporaryDirectory() as raw:
            path = Path(raw) / "station.yaml"
            for contents in ("", "arm_allow_motion: false\narm_allow_motion: true",
                             "arm_connect_on_start: maybe", "arm_allow_motion: 1.0", "arm: null",
                             "arm_alow_motion: false", "arm_has_gripper: [no]", "[]",
                             'arm: fafu\narm_port: ["COM3"]', "control_hz: .nan", "control_hz: 0"):
                with self.subTest(contents=contents), self.assertRaises(ValueError):
                    path.write_text(contents, encoding="utf-8")
                    load_config(path)

    def test_all_text_false_values_are_really_false(self):
        names = ["arm_connect_on_start", "arm_allow_motion", "arm_has_gripper",
                 "camera_watch", "arm_watch", "open_browser"]
        for value in (False, "FALSE", "off", "0", 0):
            cfg = StationConfig.from_mapping(dict.fromkeys(names, value))
            for name in names:
                with self.subTest(value=value, name=name):
                    self.assertIs(getattr(cfg, name), False)

    def test_numeric_enum_and_loopback_contracts(self):
        for kw in ({"control_hz": False}, {"control_hz": 1.5}, {"arm": "unknown"},
                   {"arm_joints": 5}, {"arm_gripper_id": True}, {"camera_count": 2},
                   {"arm_speed_deg_s": float("nan")}, {"watchdog_s": float("inf")},
                   {"watchdog_s": -1}, {"arm_speed_deg_s": -1}, {"camera": "other"},
                   {"listen_host": "0.0.0.0"}, {"motion_host": "192.0.2.1"},
                   {"http_port": 9470}, {"motion_port": -1}, {"http_port": 65536},
                   {"video_hz": 0}, {"telemetry_hz": 0}, {"camera_width": 0}):
            with self.subTest(kw=kw), self.assertRaises(ValueError):
                StationConfig.from_mapping(kw)

    def test_direct_construction_never_grants_write_by_truthiness(self):
        for option in ("false", 1, [], None):
            with self.subTest(option=option):
                with self.assertRaises(ValueError):
                    FafuArm(allow_motion=option)
                with self.assertRaises(ValueError):
                    build_arm("fafu", 6, 40, True, allow_motion=option)
        cfg = StationConfig()
        cfg.arm_allow_motion = "false"
        with self.assertRaises(ValueError):
            MotionCore(cfg)

    def test_cli_checks_before_startup_probe_and_rechecks_child_snapshot(self):
        cfg = StationConfig(arm="sim")
        args = motion_argv(cfg, None)
        self.assertIn("--expected-motion-config", args)
        stored = args[args.index("--expected-motion-config") + 1]
        with patch("robot_station.service.inspect_runtime") as probe, \
                patch("robot_station.service.run_motion_process") as motion:
            self.assertEqual(main(["--motion-only", "--expected-motion-config", stored, "--arm", "mock"]), 1)
            self.assertEqual(main(["--host", "0.0.0.0"]), 1)
            self.assertEqual(main(["--port", "0"]), 1)
            probe.assert_not_called()
            motion.assert_not_called()

    def test_serial_permission_is_reported_by_motion_even_if_web_uses_opposite_config(self):
        import os
        with patch.dict(os.environ, {"STATION_ALLOW_LIVE_ARM": "0"}):
            cfg = StationConfig(arm="fafu", arm_allow_motion=True)
            core = MotionCore(cfg)
            try:
                self.assertEqual(core.snapshot()["permissions"], {"serial": False, "motion": False})
                self.assertFalse(core.snapshot()["arm"]["online"])
            finally:
                core.stop()
        # 仅模拟权限返回值。目标仍是本机仿真，不打开串口。
        with patch("robot_station.serial_guard.live_serial_allowed", return_value=True):
            cfg = StationConfig(arm="sim", arm_allow_motion=True)
            core = MotionCore(cfg)
            try:
                cfg.arm_allow_motion = False
                self.assertEqual(core.snapshot()["permissions"], {"serial": True, "motion": True})
                self.assertEqual(core.snapshot()["control"]["target_hz"], 100)
            finally:
                core.stop()

    def test_ipv6_loopback_url_brackets_and_control_handshake(self):
        from robot_station.bridge import MotionClient
        from robot_station.web.server import local_request
        cfg = StationConfig(listen_host="::1", motion_host="::1")
        self.assertEqual(cfg.local_url, "http://[::1]:9400")
        self.assertTrue(local_request({"Host":"[::1]:9400", "Origin":cfg.local_url}, 9400))
        client = MotionClient("::1", 9470)
        self.assertFalse(client.supports_control())
        client._apply_json({"t":"ready","control_protocol":2})
        self.assertTrue(client.supports_control())
        client._apply_json({"t":"snap","d":{"capabilities":{"control_protocol":1}}})
        self.assertFalse(client.supports_control())
        client._apply_json({"t":"ready","control_protocol":1})
        client._apply_json({"t":"snap","d":{"capabilities":{"control_protocol":2}}})
        self.assertFalse(client.supports_control())
        client.close()

    def test_ipv6_in_process_and_web_only_use_motion_authority(self):
        import http.client
        import json
        import socket
        import threading
        import time
        from robot_station.lock import port_open
        from robot_station.motion_transport import motion_socket, serve_motion
        from robot_station.service import WebFront
        from robot_station.web.server import serve_http

        if not socket.has_ipv6:
            self.skipTest("平台无 IPv6")
        try:
            server = motion_socket("::1", 0)
        except OSError as exc:
            if exc.errno in (97, 99, 10047, 10049):
                self.skipTest("主机未配置 IPv6 回环")
            raise
        self.addCleanup(server.close)
        port = server.getsockname()[1]
        with socket.socket(socket.AF_INET6, socket.SOCK_STREAM) as spare:
            spare.bind(("::1", 0))
            http_port = spare.getsockname()[1]
        core = MotionCore(StationConfig(robot_id="motion-A", arm="sim", control_hz=80,
                                        arm_allow_motion=False, motion_host="::1", motion_port=port))
        other = StationConfig(arm="mock", robot_id="web-B", arm_allow_motion=True, control_hz=50,
                              listen_host="::1", http_port=http_port, motion_host="::1",
                              motion_port=port, open_browser=False)
        front, stop = WebFront(other), threading.Event()
        motion = threading.Thread(target=serve_motion, args=(core, "::1", port, stop, server),
                                  kwargs={"already_listening": True}, daemon=True)
        web = threading.Thread(target=serve_http, args=(front, other, stop), daemon=True)
        try:
            core.start()
            motion.start()
            self.assertTrue(port_open(port, "::1"))
            front.motion.connect(timeout_s=3)
            web.start()
            deadline = time.monotonic() + 5
            while time.monotonic() < deadline:
                conn = http.client.HTTPConnection("::1", http_port, timeout=.5)
                try:
                    conn.request("GET", "/api/info")
                    response = conn.getresponse()
                    self.assertEqual(response.status, 200)
                    info = json.loads(response.read())
                    if info.get("robot_id"):
                        break
                except OSError:
                    pass
                finally:
                    conn.close()
                time.sleep(.03)
            else:
                self.fail("未收到运动服务信息")
            self.assertEqual(info["arm"], "sim")
            self.assertEqual(info["robot_id"], "motion-A")
            self.assertEqual(info["control_hz"], 80)
            self.assertIs(info["arm_allow_motion"], False)
            self.assertTrue(front.motion.supports_control())
        finally:
            stop.set()
            if web.ident is not None:
                web.join(2)
            front.motion.close()
            if motion.ident is not None:
                motion.join(2)
            core.stop()
        self.assertFalse(web.is_alive() or motion.is_alive())
