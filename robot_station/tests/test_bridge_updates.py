"""TCP 应答与遥测不能从损坏帧、退出中的套接字或过期设备会话恢复控制。"""
import io
import json
import threading
import unittest
from unittest.mock import Mock, patch

from robot_station.bridge import MotionClient, MotionIdentityError
from robot_station.connection import MAX_MESSAGE_BYTES
from robot_station.telem import take_motion_frames, pack_telem, unpack_telem


class WireUpdateTests(unittest.TestCase):
    def test_invalid_json_or_unknown_frames_cannot_become_an_ack(self):
        for data in (
            b'{"t":"ack","op":"home","req":1,"ok":false,"ok":true}\n',
            b'{"t":"ack","ok":true,"d":{"value":1e999}}\n',
            b'{"t":"ack","d":"\\ud800"}\n',
            b'garbage{"t":"ack","op":"home","req":1,"ok":true}\n',
            b'{"t":"ack","data":"' + b"a"*MAX_MESSAGE_BYTES + b'"}\n',
            b'{'+b" "*MAX_MESSAGE_BYTES,
        ):
            with self.subTest(size=len(data), head=data[:70]), self.assertRaises(ValueError):
                take_motion_frames(data)

    def test_invalid_dedicated_stop_response_retries_existing_connection(self):
        client = MotionClient("127.0.0.1", 0)
        urgent = Mock()
        urgent.recv.side_effect = [
            b'{"t":"ack","op":"e","req":1,"ok":false,"ok":true,"accepted":true}\n', b""]
        with patch("robot_station.bridge.socket.create_connection") as connect, \
             patch.object(client, "call", return_value={"ok": False}) as fallback:
            connect.return_value.__enter__.return_value = urgent
            self.assertFalse(client.emergency_stop()["ok"])
            self.assertTrue(fallback.call_args.kwargs.get("_urgent"))

    def test_closed_socket_cannot_publish_packets_already_read(self):
        client = MotionClient("127.0.0.1", 0)
        client._sock = channel = Mock()
        client.connected = True
        channel.recv.return_value = b"data"

        def old_packets():
            client.close()
            yield "json", {"t": "ready", "control_protocol": 2}
            yield "json", {"t": "snap", "d": {"connection": {"session":"old"}, "seq": 41}}
            yield "telem", {"seq": 42, "arm":{"online":True}}

        with patch("robot_station.bridge.take_motion_frames", return_value=(b"", old_packets())):
            client._read_loop()
        self.assertFalse(client.supports_control())
        self.assertEqual(client.latest()["connection"]["session"], "")
        self.assertFalse(client.latest()["arm"]["online"])

    def test_full_status_can_wake_consumers_after_its_binary_pose(self):
        client = MotionClient("127.0.0.1", 0)
        pose = unpack_telem(pack_telem({"seq": 42, "arm": {"online": True}}))
        client._apply_telem(pose)
        before, _ = client.wait_snap(-1, 0)
        client._apply_json({"t": "snap", "d": {"seq": 42, "hud_seq":42, "program":{"status":"error"}}})
        after, data = client.wait_snap(before, 0)
        self.assertNotEqual(before, after)
        self.assertEqual(data["seq"], 42)
        self.assertEqual(data["program"]["status"], "error")

    def test_close_reports_unfinished_writer_and_start_cannot_forget_it(self):
        client = MotionClient("127.0.0.1", 0)
        client._tx = worker = Mock()
        worker.is_alive.return_value = True
        with self.assertRaisesRegex(RuntimeError, "线程"):
            client.close()
        self.assertIs(client._tx, worker)
        with self.assertRaises(ConnectionError):
            client.connect(.01)
        worker.is_alive.return_value = False
        client.close()
        self.assertIsNone(client._tx)

    def test_cancelled_connect_never_enters_socket_open(self):
        cancel = threading.Event()
        cancel.set()
        client = MotionClient("127.0.0.1", 0)
        with patch.object(client, "_open_socket") as open_socket, self.assertRaises(ConnectionError):
            client.connect(.01, cancel=cancel)
        open_socket.assert_not_called()


class MotionIdentityTests(unittest.TestCase):
    def setUp(self):
        self.ready = {"t": "ready", "control_protocol": 2,
                      "boot_rev": "a"*12, "motion_config_rev": "b"*64}
        self.client = MotionClient("127.0.0.1", 12345, boot_rev=self.ready["boot_rev"])
        self.client.send({"t": "add", "cid": "desk"})
        self.addCleanup(self.client.close)

    @staticmethod
    def channel(frame, tail=b""):
        sock = Mock()
        data = frame if isinstance(frame, bytes) else json.dumps(frame).encode("utf-8")
        sock.recv.side_effect = io.BytesIO(data+b"\n"+tail).read
        return sock

    def test_invalid_hello_never_registers_client_or_publishes_socket(self):
        for frame in (
            {**self.ready, "boot_rev": "other"},
            {**self.ready, "control_protocol": 2.0},
            {**self.ready, "motion_config_rev": None},
            {**self.ready, "motion_config_rev": "x"*64},
            {**self.ready, "t": "ack"},
            b'{"t":"ready","t":"ready"}',
            b"a"*2050,
        ):
            sock = self.channel(frame)
            with self.subTest(frame=str(frame)[:70]), patch("robot_station.bridge.socket.socket", return_value=sock):
                with self.assertRaises(MotionIdentityError):
                    self.client._open_socket()
                self.assertFalse(self.client.connected)
                self.assertFalse(self.client.supports_control())
                sock.sendall.assert_not_called()
                sock.close.assert_called_once()

    def test_accepted_hello_does_not_consume_pose_or_allow_reconnect_to_other_config(self):
        tail = pack_telem({"seq": 17, "arm": {"online": True}})
        sock = self.channel(self.ready, tail)
        with patch("robot_station.bridge.socket.socket", return_value=sock):
            self.client._open_socket()
        self.assertTrue(self.client.connected)
        self.assertEqual(sock.recv(len(tail)), tail)
        sock.sendall.assert_called_once()
        self.assertTrue(self.client.supports_control())
        with self.assertRaises(ValueError):
            self.client._apply_json(self.ready, expected=sock)
        self.client._disconnected(expected=sock)
        other = self.channel({**self.ready, "motion_config_rev": "c"*64})
        with patch("robot_station.bridge.socket.socket", return_value=other):
            with self.assertRaises(MotionIdentityError):
                self.client._open_socket()
            self.assertFalse(self.client.connected)
            self.assertFalse(self.client.supports_control())
            other.sendall.assert_not_called()
