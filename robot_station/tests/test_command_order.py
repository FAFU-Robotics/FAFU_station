"""用内存套接字和可控屏障复现普通发送、松手和退出之间的竞争。"""
import asyncio
import json
import threading
import unittest
from unittest.mock import Mock, patch

from robot_station.bridge import MotionClient
from robot_station.config import StationConfig
from robot_station.service import Station, WebFront
from tests.control_fixture import ProgramFixture


class WireOrderTests(unittest.TestCase):
    def run_delayed(self, boundary):
        client = MotionClient("127.0.0.1", 0)
        client.connected = True
        written = []
        encoding, release, done = threading.Event(), threading.Event(), threading.Event()
        encoded = client._encoded
        clock = [100.]

        def delayed(msg):
            if msg.get("cid") == "a" and msg["t"] == "arm":
                encoding.set()
                release.wait(3)
            return encoded(msg)

        class MemorySocket:
            @staticmethod
            def sendall(data):
                msg = json.loads(data)
                written.append((msg["cid"], msg["t"]))
                if msg["cid"] == "b":
                    done.set()

        client._sock = MemorySocket()
        msg = {"cid": "a", "t": "arm", "stream": True, "session": "one", "q": [5.]*6}
        with (patch.object(client, "_encoded", side_effect=delayed),
              patch("robot_station.bridge.time.monotonic", side_effect=lambda: clock[0])):
            sender = threading.Thread(target=client._stream_loop, daemon=True)
            sender.start()
            try:
                client.send(msg)
                self.assertTrue(encoding.wait(1))
                if boundary == "time":
                    clock[0] += .251
                elif boundary == "power":
                    # 本用例只关心消息的提交顺序，不等待内存固件的 ACK。
                    client.call({"cid": "a", "t": "power", "on": False, "session": "one"}, timeout_s=0)
                else:
                    client.send({"cid": "a", "t": boundary, "session": "one"})
                client.send({**msg, "cid": "b"})
                release.set()
                self.assertTrue(done.wait(1))
            finally:
                release.set()
                client._stop.set()
                client._stream_ev.set()
                sender.join(2)
        self.assertFalse(sender.is_alive())
        return written

    def test_close_during_reconnect_does_not_install_the_late_socket(self):
        client = MotionClient("127.0.0.1", 0)
        sock = Mock()
        sock.connect.side_effect = lambda _: client.close()
        with patch("robot_station.bridge.socket.socket", return_value=sock):
            with self.assertRaises(OSError):
                client._open_socket()
        self.assertFalse(client.connected)
        self.assertIsNone(client._sock)
        sock.close.assert_called_once()
        sock.sendall.assert_not_called()

    def test_registration_failure_keeps_the_transport_disconnected(self):
        client = MotionClient("127.0.0.1", 0)
        client.send({"t": "add", "cid": "a"})
        sock = Mock()
        sock.sendall.side_effect = OSError("写入失败")
        with patch("robot_station.bridge.socket.socket", return_value=sock):
            with self.assertRaises(OSError):
                client._open_socket()
        self.assertFalse(client.connected)
        self.assertIsNone(client._sock)
        sock.close.assert_called_once()

    def test_invalid_or_unrelated_replies_do_not_confirm_an_operation(self):
        for change in ({"req": True}, {"req": 1.2}, {"req": "1"}, {"ok": "false"},
                       {"ok": 1}, {"op": "grip"}, {"request_id": "stale"}):
            with self.subTest(change=change):
                client = MotionClient("127.0.0.1", 0)
                client.connected = True
                client._sock = Mock()
                client._sock.sendall.side_effect = lambda _: client._apply_json({
                    "t": "ack", "op": "home", "ok": True, "req": 1, "request_id": "w1", **change})
                result = client.call({"t": "home", "request_id": "w1", "cid": "a"}, timeout_s=0.)
                self.assertFalse(result["ok"])
                self.assertFalse(client._pending)

    def test_stale_key_delta_is_not_reissued_with_a_new_timestamp(self):
        ctl = MotionClient("127.0.0.1", 0)
        ctl.connected = True
        req = {"t": "cart", "cid": "a", "session": "s", "drpy": [0.]*3, "dxyz": [.008, 0., 0.]}
        with patch("robot_station.bridge.time.monotonic", return_value=100.):
            ctl.send(req)
        with patch("robot_station.bridge.time.monotonic", return_value=100.4):
            ctl.send(req)
        self.assertEqual(next(iter(ctl._stream_latest.values()))[2]["dxyz"], req["dxyz"])

    def test_stream_already_pulled_from_queue_is_revoked_at_final_send(self):
        for kind in ("park", "drop", "release", "link", "power", "time"):
            with self.subTest(boundary=kind):
                expected = [] if kind == "time" else [("a", kind)]
                self.assertEqual(self.run_delayed(kind), [*expected, ("b", "arm")])


class StationOrderTests(ProgramFixture):
    def test_idle_park_and_release_never_create_a_new_servo_target(self):
        self.assertTrue(self.core.gate.claim("operator"))
        self.core.on_park("operator")
        self.pump(2)
        self.assertFalse(self.sent)
        self.core.drop_client("operator")
        self.pump(2)
        self.assertFalse(self.sent)
        self.assertFalse(self.arm.poll().interruption)

    def test_idle_stop_cannot_acquire_control_or_start_servo(self):
        self.pump(3)
        before = self.arm.poll().interruption
        result = self.command("stop")
        self.assertFalse(result["ok"], result)
        self.pump(15)
        self.assertEqual(self.arm.poll().interruption, before)
        self.assertEqual(self.core.gate.owner, "")
        self.assertFalse(self.sent)
        self.assertFalse(self.grips)

    def test_stop_must_still_cancel_manual_movement_without_a_program(self):
        self.assertIsNone(self.core.on_arm_targets("operator", [12., 0., 0., 0., 0., 0.], 10.))
        self.pump(20)
        self.assertTrue(self.arm.is_homing)
        result = self.accepted("stop")
        self.assertEqual(result["interruption"]["status"], "stopping")
        self.until(lambda: self.arm.poll().interruption.get("status") == "confirmed")
        self.assertFalse(self.arm.is_homing)
        self.assertLess(self.arm.poll().feedback_deg[0], 5.)
        self.assertFalse(self.core.program.active)

    def test_trajectory_preview_must_not_persist_truthy_values(self):
        path = self.path()
        before = set(self.tmp.iterdir())
        for save in ("false", 1, None, {}):
            with self.subTest(save=save):
                result = self.command("traj_process", file=path.name, operations=[], save=save)
                self.assertFalse(result["ok"])
                self.assertEqual(set(self.tmp.iterdir()), before)

    def test_unknown_control_has_a_negative_ack(self):
        result = self.core.handle({"t": "unknown", "cid": "operator", "request_id": "a"})
        self.assertFalse(result["ok"])
        self.assertEqual(result["request_id"], "a")
        self.assertFalse(self.core.gate.owner)

class CommandEndpointTests(unittest.TestCase):
    def test_embedded_and_tcp_helpers_use_the_same_envelope(self):
        for factory in (Station, WebFront):
            with self.subTest(service=factory.__name__):
                service = factory(StationConfig(arm="sim", camera="mock", arm_watch=False))
                if isinstance(service, Station):
                    self.addCleanup(service.core.stop)
                    session = service.core._connection_session
                    service.add_client("a")
                else:
                    session = "tcp"
                    service.clients.add("a")
                    service.motion._snap = {"connection": {"session": session}}
                captured = []
                with patch.object(service, "on_command", side_effect=lambda cid, packet:
                                  captured.append((cid, packet)) or {"ok": False, "error": "拒绝"}):
                    self.assertEqual(service.on_cartesian("a", [.01, 0, 0], [0., 0., 0.], speed=15), "拒绝")
                    self.assertEqual(service.on_gripper("a", "false", None, 100.4), "拒绝")
                    self.assertEqual(service.on_power("a", "0"), "拒绝")
                    self.assertEqual(service.on_home("a", 10), "拒绝")
                    self.assertEqual(service.on_mode("a", "Gravity"), "拒绝")
                self.assertEqual([p["t"] for _, p in captured], ["cart", "grip", "power", "home", "mode"])
                self.assertTrue(all(c == "a" and p["session"] == session for c, p in captured))
                self.assertEqual(captured[0][1]["speed"], 15)
                self.assertEqual(captured[1][1]["open"], "false")
                self.assertEqual(captured[1][1]["effort"], 100.4)
                self.assertEqual(captured[2][1]["on"], "0")

    def test_unknown_client_cannot_change_speed_or_send_motion(self):
        station = Station(StationConfig(arm="sim", camera="mock", arm_watch=False))
        station.start()
        self.addCleanup(station.stop)
        station.add_client("a")
        self.assertIsNone(station.on_power("a", True))
        with patch.object(station.arm, "set_teleop_speed") as setter:
            self.assertTrue(station.on_cartesian("observer", [.01, 0, 0], [0., 0., 0.], speed=15))
            setter.assert_not_called()
        station.drop_client("a")
        self.assertTrue(station.on_arm_targets("a", [8., 40., 40., 0., 0., 0.], 5.))
        self.assertFalse(station.core.gate.owner)

    def test_new_web_service_rejects_older_motion_host_before_sending(self):
        front = WebFront(StationConfig(camera="mock"))
        front.clients.add("a")
        front.motion._snap = {"connection": {"session": "tcp"}, "capabilities": {"control_protocol": 1}}
        with patch.object(front.motion, "call", return_value={"ok": True}) as rpc, \
             patch.object(front.motion, "send", return_value=True) as stream:
            self.assertTrue(front.on_home("a", 5))
            self.assertTrue(front.on_arm_targets("a", [0.]*6, 5, stream=True))
            rpc.assert_not_called()
            stream.assert_not_called()

    def test_disconnected_tcp_does_not_silently_report_follow_accepted(self):
        front = WebFront(StationConfig(camera="mock"))
        front.clients.add("a")
        front.motion._snap = {"connection": {"session": "tcp"}, "capabilities": {"control_protocol": 2}}
        for action in (lambda: front.on_arm_targets("a", [1.]*6, 10., stream=True),
                       lambda: front.on_teach("a", [1.]*6),
                       lambda: front.on_cartesian("a", [0.]*3, [0.]*3)):
            self.assertTrue(action())

class CommandLifetimeTests(unittest.IsolatedAsyncioTestCase):
    async def test_cancel_during_registration_retires_after_late_add(self):
        from robot_station.web.server import _cmd
        entered, release, completed = threading.Event(), threading.Event(), threading.Event()
        history = []

        class Slow:
            def add_client(self, cid):
                entered.set()
                release.wait(3)
                history.append(("add", cid))
                completed.set()

            def drop_client(self, cid):
                history.append(("drop", cid))

        task = asyncio.create_task(_cmd(None, Slow(), StationConfig()))
        try:
            self.assertTrue(await asyncio.to_thread(entered.wait, 1))
            task.cancel()
            await asyncio.sleep(0)
        finally:
            release.set()
        with self.assertRaises(asyncio.CancelledError):
            await asyncio.wait_for(task, 2)
        self.assertTrue(await asyncio.to_thread(completed.wait, 1))
        self.assertEqual(history, [("add", history[0][1]), ("drop", history[0][1])])

    async def test_close_cannot_cancel_a_submitted_stop_in_the_executor(self):
        from concurrent.futures import ThreadPoolExecutor
        from robot_station.web.server import _dispatch

        station = Mock()
        block = threading.Event()
        with ThreadPoolExecutor(max_workers=1) as pool:
            first = pool.submit(block.wait, 2)
            try:
                task = asyncio.create_task(_dispatch(station, "id", {"t": "e"}, None, pool))
                await asyncio.sleep(0)
                task.cancel()
                with self.assertRaises(asyncio.CancelledError):
                    await task
            finally:
                block.set()
            first.result(timeout=2)
        station.on_estop.assert_called_once_with("operator")

    async def test_partial_registration_failure_does_not_leave_a_client(self):
        from robot_station.web.server import _cmd
        state = Mock()
        state.add_client.side_effect = RuntimeError("登记失败")
        with self.assertRaisesRegex(RuntimeError, "登记失败"):
            await _cmd(None, state, StationConfig())
        state.drop_client.assert_called_once_with(state.add_client.call_args.args[0])

    async def test_command_and_touch_response_failure_end_receive_loop(self):
        from robot_station.web.server import _cmd
        for kind in ("arm", "touch"):
            with self.subTest(kind=kind):
                station = Mock()
                station.on_command.return_value = {"t": "ack", "ok": True}
                block = asyncio.Event()

                class Broken:
                    async def __aiter__(self):
                        yield json.dumps({"t": kind, "control_protocol": 2, "session": "a"})
                        await block.wait()

                    async def send(self, raw):
                        if json.loads(raw).get("t") != "hello":
                            raise ConnectionError("应答已断线")

                with self.assertRaisesRegex(ConnectionError, "应答已断线"):
                    await asyncio.wait_for(_cmd(Broken(), station, StationConfig()), 0.6)
                station.drop_client.assert_called_once_with(station.add_client.call_args.args[0])


class BacklogTests(unittest.IsolatedAsyncioTestCase):
    async def test_release_with_full_queue_retires_earlier_stream_or_endpoint_touches(self):
        from robot_station.connection import MAX_PENDING
        from robot_station.web.server import _cmd

        commands, replies = [], []
        for control, release in (
            ({"t": "arm", "stream": True}, {"t": "park"}),
            ({"t": "cart_go", "stream": True}, {"t": "park"}),
            ({"t": "workbench", "action": "traj_endpoint_touch", "hold_id": "one"},
             {"t": "workbench", "action": "traj_endpoint_stop", "hold_id": "one"}),
        ):
            with self.subTest(control=control):
                commands.clear()
                replies.clear()
                fired = threading.Event()

                class StationStub:
                    @staticmethod
                    def add_client(cid):
                        pass

                    @staticmethod
                    def drop_client(cid):
                        pass

                    @staticmethod
                    def on_command(cid, msg):
                        commands.append(msg)
                        return {"ok": True}

                class ScriptedClient:
                    async def __aiter__(self):
                        # 一次从传输层收到整批，不允许用 sleep 让消费速度决定成败。
                        for i in range(MAX_PENDING):
                            yield json.dumps({**control, "session": "s", "control_protocol": 2, "request_id": str(i)})
                        yield json.dumps({**release, "session": "s", "control_protocol": 2, "request_id": "up"})
                        self.received = await asyncio.to_thread(fired.wait, 1.)

                    async def send(self, data):
                        reply = json.loads(data)
                        if reply.get("request_id") is not None:
                            replies.append(reply)
                        if len(replies) == MAX_PENDING + 1:
                            fired.set()

                client = ScriptedClient()
                await _cmd(client, StationStub(), StationConfig(arm="sim"))
                self.assertTrue(client.received)
                self.assertEqual([x["request_id"] for x in commands], ["up"])
                self.assertEqual([r["request_id"] for r in replies if r["ok"]], ["up"])
