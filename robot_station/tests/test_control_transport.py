"""仅通过回环接口验证控制权和急停顺序，无实际设备和网络服务依赖。"""
import asyncio
import json
import logging
import socket
import threading
import time
import unittest
from unittest.mock import patch

import websockets
from websockets.exceptions import ConnectionClosedError, InvalidMessage

from robot_station.bridge import MotionClient, coalesce_stream
from robot_station.config import StationConfig
from robot_station.motion import MotionCore, serve_motion
from robot_station.service import Station, WebFront
from robot_station.web.server import _HandshakeLog, local_request, serve_http


def listener():
    sock = socket.socket()
    sock.bind(("127.0.0.1", 0))
    sock.listen(8)
    return sock


class HandshakeLogTests(unittest.TestCase):
    def log_error(self, error, *, msg="opening handshake failed", level=logging.DEBUG):
        logger = logging.getLogger("test.temporary.http")
        with self.assertLogs(logger, level=level) as logs:
            try:
                raise error
            except Exception:
                _HandshakeLog(logger, {}).error(msg, exc_info=True, extra={"websocket": "test"})
        record, = logs.records
        self.assertEqual(record.websocket, "test")
        return record

    def test_only_empty_http_preconnect_is_debug(self):
        for length, expected in [(0, logging.DEBUG), (5, logging.ERROR)]:
            with self.subTest(length=length):
                error = InvalidMessage("did not receive a valid HTTP request")
                error.__cause__ = EOFError("connection closed while reading HTTP request line")
                error.__cause__.__cause__ = EOFError(f"stream ends after {length} bytes, before end of line")
                record = self.log_error(error)
                self.assertEqual(record.levelno, expected)
                self.assertIs(record.exc_info[1], error)
        self.assertEqual(self.log_error(InvalidMessage("malformed")).levelno, logging.ERROR)

    def test_http_success_is_not_logged_as_a_failed_websocket(self):
        logger = logging.getLogger("test.temporary.http")
        bridge = _HandshakeLog(logger, {})
        with self.assertLogs(logger, level=logging.DEBUG) as logs:
            bridge.info("connection rejected (%d %s)", 200, "OK")
            bridge.info("HTTP response sent (%d %s)", 204, "No Content")
            bridge.info("connection rejected (%d %s)", 403, "Forbidden")
            bridge.warning("connection rejected (%d %s)", 200, "unexpected")
        self.assertEqual([r.levelno for r in logs.records],
                         [logging.DEBUG, logging.DEBUG, logging.INFO, logging.WARNING])
        self.assertEqual(logs.records[0].getMessage(), "HTTP response sent (200 OK)")
        self.assertEqual(logs.records[2].getMessage(), "connection rejected (403 Forbidden)")

    def test_closed_handshake_is_distinct_from_command_disconnect(self):
        error = ConnectionClosedError(None, None)
        warning = self.log_error(error, level=logging.INFO)
        self.assertEqual(warning.levelno, logging.WARNING)
        self.assertIn("尚未建立会话", warning.getMessage())
        self.assertFalse(warning.exc_info)
        self.assertIs(self.log_error(error).exc_info[1], error)
        session = self.log_error(error, msg="connection handler failed")
        self.assertEqual(session.levelno, logging.ERROR)
        self.assertIs(session.exc_info[1], error)


class ControlTransportTests(unittest.TestCase):
    def new_core(self):
        core = MotionCore(StationConfig(arm="sim", camera="mock", arm_watch=False))
        core.start()
        self.addCleanup(core.stop)
        for cid in ("a", "b"):
            core.add_client(cid)
        self.assertIsNone(core.on_power("a", True))
        return core

    def test_refused_or_noop_command_cannot_acquire_control(self):
        for request in ({"t": "home"}, {"t": "arm", "q": [0.] * 6}, {"t": "grip"},
                        {"t": "clear"}, {"t": "mode", "mode": "Gravity"},
                        {"t": "link", "action": "unknown"}, {"t": "path", "q": []}):
            with self.subTest(request=request):
                core = MotionCore(StationConfig(arm="sim", camera="mock", arm_watch=False))
                core.start()
                try:
                    for cid in ("a", "b"):
                        core.add_client(cid)
                    session = core._connection_session
                    result = core.handle({**request, "cid": "a", "session": session})
                    if request["t"] != "clear":
                        self.assertFalse(result["ok"], result)
                    self.assertEqual(core.gate.owner, "")
                    self.assertEqual(core._connection_session, session)
                    self.assertIsNone(core.on_power("b", True))
                finally:
                    core.stop()

    def test_missing_mode_must_not_switch_to_position_or_release_existing_owner(self):
        core = self.new_core()
        self.assertIsNone(core.on_mode("a", "Gravity"))
        for mode in ("", None, False, 0, {}, []):
            with self.subTest(mode=mode):
                req = {"t": "mode", "cid": "a", "session": core._connection_session}
                if mode is not None:
                    req["mode"] = mode
                self.assertFalse(core.handle(req)["ok"])
                self.assertEqual(core.arm_mode(), "Gravity")
                self.assertEqual(core.gate.owner, "a")
                self.assertTrue(core.arm.set_ctrl_mode(mode))
                self.assertEqual(core.arm_mode(), "Gravity")

    def test_other_window_cannot_take_control_or_extend_lease(self):
        core = self.new_core()
        previous = core.gate.last_touch
        self.assertIsNotNone(core.on_home("b", 15))
        self.assertIsNotNone(core.on_gripper("b", False))
        self.assertIsNotNone(core.on_link("b", "disconnect"))
        core.on_touch("b")
        self.assertEqual(core.gate.last_touch, previous)
        self.assertIsNone(core.on_arm_targets("a", [13, 40, 40, 0, 0, 0], 10))
        session = core._connection_session
        with core._arm_lock:
            core.drop_client("a")
            self.assertFalse(core.arm.is_homing)
            self.assertEqual(core.gate.owner, "")
            self.assertNotEqual(core._connection_session, session)
            self.assertFalse(core.handle({"t": "home", "cid": "b", "session": session})["ok"])
            self.assertIn("停止确认", core.on_home("b", 20))
            self.assertEqual(core.gate.owner, "", "停止未确认时，拒绝的请求不能抢占控制权")
        deadline = time.monotonic() + 1.0
        while core.arm.poll().interruption.get("status") == "stopping" and time.monotonic() < deadline:
            time.sleep(.01)
        self.assertEqual(core.arm.poll().interruption["status"], "confirmed")
        self.assertIsNone(core.on_home("b", 20))

    def test_observer_touch_not_counted_even_after_timeout(self):
        core = self.new_core()
        old = core._connection_session
        with core._arm_lock:
            self.assertIsNone(core.on_arm_targets("a", [16, 40, 40, 0, 0, 0], 8))
            core.on_touch("b")
            core._step(core.gate.last_touch+2.05, .01)
            self.assertEqual(core.gate.owner, "")
            self.assertNotEqual(core._connection_session, old)
            self.assertFalse(core.arm.is_homing)

    def test_home_cannot_clear_latch_or_reenable_and_observer_can_stop(self):
        core = self.new_core()
        old = core._connection_session
        self.assertTrue(core.handle({"t": "e", "cid": "b", "session": "stale"})["accepted"])
        self.assertFalse(core.gate.motion_allowed())
        self.assertIsNotNone(core.on_home("a", 15))
        self.assertFalse(core.handle({"t": "clear", "cid": "a", "session": old})["ok"])
        self.assertIsNotNone(core.on_clear_estop("b"))
        core.arm._thread_exited(core.arm._brake_th, 1)
        self.assertIsNone(core.on_clear_estop("a"))
        self.assertFalse(core.arm.poll().enabled)
        self.assertIsNotNone(core.on_home("a", 15))

    def test_cannot_replace_device_if_old_connection_failed_to_close(self):
        core = self.new_core()
        arm = core.arm
        with patch.object(arm, "stop", side_effect=RuntimeError("旧资源未释放")) as close:
            with patch("robot_station.motion.build_arm") as build:
                self.assertIn("旧资源", core.on_link("a", "disconnect"))
                close.assert_called_once()
                self.assertIn("旧资源", core.on_link("a", "connect", "simulation"))
                build.assert_not_called()
                self.assertIs(core.arm, arm)
        self.assertIsNone(core.on_link("a", "disconnect"))

    def test_stream_combines_only_same_connection_and_client(self):
        first = {"t": "cart", "cid": "a", "session": "one", "dxyz": [.01, 0, 0]}
        for change in ({"cid": "b"}, {"session": "two"}):
            self.assertEqual(coalesce_stream(first, {**first, **change})["dxyz"], first["dxyz"])
        for bad in ([0, 0], [0, 0, float("nan")]):
            with self.assertRaises(ValueError):
                coalesce_stream(first, {**first, "dxyz": bad})

    def test_origin_and_host_must_agree(self):
        local = {"Host": "127.0.0.1:9011", "Origin": "http://127.0.0.1:9011"}
        self.assertTrue(local_request(local, 9011))
        for change in ({"Host": "example.invalid:9011"}, {"Origin": "null"},
                       {"Origin": "http://127.0.0.1:9000"}, {"Origin": "http://example.invalid"}):
            self.assertFalse(local_request({**local, **change}, 9011))
        with self.assertRaises(ValueError):
            MotionClient("0.0.0.0", 9901)

    def test_stop_socket_works_before_registration_and_rejects_other_actions(self):
        with listener() as probe:
            port = probe.getsockname()[1]
        cfg = StationConfig(arm="sim", camera="mock", http_port=port, open_browser=False)
        station = Station(cfg)
        stop, entered, release = threading.Event(), threading.Event(), threading.Event()
        worker = threading.Thread(target=serve_http, args=(station, cfg, stop), daemon=True)
        original = station.add_client

        def blocked(cid):
            entered.set()
            if not release.wait(4):
                raise RuntimeError("登记未释放")
            original(cid)

        async def check():
            base = f"ws://127.0.0.1:{port}"
            origin = f"http://127.0.0.1:{port}"
            for _ in range(80):
                try:
                    regular = await websockets.connect(base+"/ws/cmd", origin=origin)
                    break
                except OSError:
                    await asyncio.sleep(.025)
            else:
                self.fail("服务未监听")
            try:
                self.assertTrue(await asyncio.to_thread(entered.wait, 1))
                async with websockets.connect(base+"/ws/stop", origin=origin) as urgent:
                    for kind in ("arm", "clear", "power", "touch", "script"):
                        await urgent.send(json.dumps({"t": kind, "name": "enable"}))
                        self.assertFalse(json.loads(await asyncio.wait_for(urgent.recv(), 1))["ok"])
                    self.assertTrue(station.core.gate.motion_allowed())
                    await urgent.send('{"t":"e","request_id":"kbd"}')
                    packet = json.loads(await asyncio.wait_for(urgent.recv(), 1))
                    self.assertEqual((packet.get("op"), packet.get("accepted"), packet.get("request_id")),
                                     ("e", True, "kbd"))
                    self.assertFalse(station.core.gate.motion_allowed())
                    self.assertFalse(station.core.clients)
                    self.assertFalse(release.is_set())
            finally:
                release.set()
                await regular.close()

        station.start()
        worker.start()
        try:
            with patch.object(station, "add_client", side_effect=blocked):
                asyncio.run(check())
        finally:
            release.set()
            stop.set()
            worker.join(4)
            station.stop()
            self.assertFalse(worker.is_alive())

    def test_local_websocket_stop_bypasses_slow_operation(self):
        self.transport(False)

    def test_websocket_tcp_stop_bypasses_slow_operation(self):
        self.transport(True)

    def transport(self, tcp):
        stop = threading.Event()
        with listener() as http:
            port = http.getsockname()[1]
        srv = listener()
        cfg = StationConfig(arm="sim", open_browser=False, http_port=port, camera="mock",
                            arm_watch=False, motion_port=srv.getsockname()[1])
        if tcp:
            core = MotionCore(cfg)
            station = WebFront(cfg)
            core.start()
            thread = threading.Thread(target=serve_motion, args=(core, "127.0.0.1", cfg.motion_port, stop, srv),
                                      kwargs={"already_listening": True}, daemon=True)
            thread.start()
            station.motion.connect(timeout_s=2)
        else:
            srv.close()
            station = Station(cfg)
            core = station.core
            core.start()
        web = threading.Thread(target=serve_http, args=(station, cfg, stop), daemon=True)
        web.start()
        entered, release = threading.Event(), threading.Event()
        enable = core.arm._robot.enable
        command = station.on_command
        reading, touching = threading.Event(), threading.Event()

        def slow_read():
            reading.set()
            if not release.wait(4):
                raise RuntimeError("文件扫描阻塞了急停")
            return []

        def slow_touch(cid, msg):
            if msg["t"] == "touch":
                touching.set()
                if not release.wait(4):
                    raise RuntimeError("保活阻塞了急停")
            return command(cid, msg)

        def slow(**kwargs):
            entered.set()
            if not release.wait(3):
                raise RuntimeError("未收到急停")
            return enable(**kwargs)

        async def exchange():
            address = f"ws://127.0.0.1:{port}/ws/cmd"
            for _ in range(80):
                try:
                    ws = await websockets.connect(address, origin=f"http://127.0.0.1:{port}")
                    break
                except OSError:
                    await asyncio.sleep(.025)
            else:
                self.fail("站控没有启动")
            try:
                hello = json.loads(await ws.recv())
                session = core._connection_session
                self.assertEqual(hello["control_protocol"], 2)
                msg = {"session": session, "cid": "spoofed", "t": "power", "on": True, "control_protocol": 2}
                await ws.send(json.dumps(msg))
                self.assertTrue(await asyncio.to_thread(entered.wait, 1.5))
                self.assertEqual(core.gate.owner, hello["cid"])
                reader, writer = await asyncio.open_connection("127.0.0.1", port)
                writer.write(f"GET /api/traj HTTP/1.1\r\nHost: 127.0.0.1:{port}\r\n\r\n".encode())
                await writer.drain()
                self.assertTrue(await asyncio.to_thread(reading.wait, 1.0))
                await ws.send(json.dumps({"t": "touch", "session": session, "control_protocol": 2}))
                self.assertTrue(await asyncio.to_thread(touching.wait, 1.0))
                before = core.world.executed_ticks
                await ws.send(json.dumps({**msg, "t": "home", "request_id": "stale"}))
                start = time.perf_counter()
                # 应答标识损坏、会话过期都不能妨碍软件急停。
                await ws.send(json.dumps({"t": "e", "request_id": float("nan") if tcp else "now", "session": []}))
                ack = json.loads(await asyncio.wait_for(ws.recv(), 1.0))
                elapsed = time.perf_counter() - start
                self.assertEqual(ack["op"], "e", ack)
                self.assertTrue(ack["accepted"])
                self.assertEqual(ack.get("request_id"), None if tcp else "now")
                self.assertFalse(core.gate.motion_allowed())
                self.assertTrue(core.arm._brake_latched)
                self.assertFalse(release.is_set())
                await asyncio.sleep(.065)
                self.assertGreater(core.world.executed_ticks, before)
                release.set()
                for _ in range(2):
                    ack = json.loads(await asyncio.wait_for(ws.recv(), 1.5))
                    self.assertFalse(ack["ok"], ack)
                response = await asyncio.wait_for(reader.read(), 1.5)
                writer.close()
                await writer.wait_closed()
                self.assertIn(b'200 OK', response)
                self.assertFalse(core.arm._robot.is_enabled)
                self.assertNotIn("servo_j", core.arm._robot.calls)
                print(f"回环 tcp={tcp} 急停受理 {elapsed*1000:.2f} ms，慢使能、文件读取和保活仍未释放")
            finally:
                release.set()
                await ws.close()

        try:
            with (patch.object(core.arm._robot, "enable", side_effect=slow),
                  patch.object(station, "on_command", side_effect=slow_touch),
                  patch("robot_station.traj.list_recordings", side_effect=slow_read)):
                asyncio.run(exchange())
        finally:
            release.set()
            stop.set()
            web.join(3)
            if tcp:
                station.motion.close()
                thread.join(2)
            core.stop()
            self.assertFalse(web.is_alive())
