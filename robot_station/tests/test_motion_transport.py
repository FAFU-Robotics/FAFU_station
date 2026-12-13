"""同一回环连接内，保留观察窗口，再让控制窗口离开和回来。"""
import json
import socket
import threading
import unittest

from robot_station.config import StationConfig
from robot_station.control_clock import now as control_now
from robot_station.motion import MotionCore, serve_motion


class ProtocolTests(unittest.TestCase):
    def setUp(self):
        self.core = MotionCore(StationConfig(arm="sim", arm_watch=False, camera="mock"))
        self.core._session_required = True
        self.core.wait_snap = lambda last, timeout: (last, self.stop.wait(min(.01, timeout)))
        self.stop = threading.Event()
        self.entered = threading.Event()
        self.resume = threading.Event()
        self.fence = threading.Event()
        self.issued = []
        handle = self.core.handle

        # 真正的 TCP 读者与普通请求线程，替换启动设备和执行动作的部分。
        def intercepted(msg, **kwargs):
            if msg["t"] == "slow":
                self.entered.set()
                self.resume.wait(4.)
                return None
            if msg["t"] == "rtt":
                self.fence.set()
                return None
            return handle(msg, **kwargs)

        def submit_home(cid, speed):
            self.issued.append(cid)
            self.core.arm._joint_action.begin([0.]*6, control_now())

        self.core.handle = intercepted
        self.core.on_home = submit_home
        self.session = self.core._connection_session
        listener = socket.socket()
        listener.bind(("127.0.0.1", 0))
        listener.listen()
        port = listener.getsockname()[1]
        self.thread = threading.Thread(target=serve_motion, args=(self.core, "127.0.0.1", port, self.stop, listener),
                                      kwargs={"already_listening": True}, daemon=True)
        self.thread.start()
        self.addCleanup(self.finish)
        self.sock = socket.create_connection(("127.0.0.1", port), timeout=1.)
        self.addCleanup(self.sock.close)
        self.source = self.sock.makefile("rb")
        self.addCleanup(self.source.close)
        self.assertEqual(self.read()["t"], "ready")
        self.send("add", cid="observer")
        self.send("add")

    def finish(self):
        self.resume.set()
        self.stop.set()
        self.thread.join(2.)
        self.assertFalse(self.thread.is_alive())

    def send(self, kind, cid="operator", **fields):
        packet = {"t": kind, "cid": cid, "session": self.session, "control_protocol": 2, **fields}
        self.sock.sendall((json.dumps(packet) + "\n").encode())

    def read(self):
        return json.loads(self.source.readline())

    def test_drop_and_add_does_not_revive_a_queued_command(self):
        self.send("slow", cid="observer")
        self.assertTrue(self.entered.wait(1.))
        self.send("home", req=7)
        self.send("drop")
        self.send("add")
        self.send("rtt")
        self.assertTrue(self.fence.wait(1.))
        self.assertEqual(self.core._connection_session, self.session)
        self.resume.set()
        reply = self.read()
        self.assertEqual(reply["req"], 7)
        self.assertIs(reply["ok"], False)
        self.assertEqual(self.issued, [])
        self.send("home", req=8)
        ack = self.read()
        self.assertIs(ack["ok"], True)
        self.assertEqual(ack["data"]["joint_id"], self.core.arm.joint_receipt()["joint_id"])
        self.assertEqual(self.issued, ["operator"])

    def test_no_receipt_from_an_earlier_call_when_submission_is_missing(self):
        self.send("home", req=8)
        self.assertTrue(self.read()["ok"])
        self.core.on_home = lambda cid, speed: None
        self.send("home", req=9)
        reply = self.read()
        self.assertFalse(reply["ok"], reply)
        self.assertNotIn("joint_id", reply.get("data", {}))
        self.assertEqual(self.issued, ["operator"])

    def test_receipt_from_a_different_producer_is_not_this_command(self):
        def race(cid, speed):
            other = threading.Thread(target=self.core.arm._joint_action.begin, args=([3.]*6, control_now()))
            other.start()
            other.join(1.)
        self.core.on_home = race
        self.send("home", req=13)
        reply = self.read()
        self.assertFalse(reply["ok"], reply)
        self.assertNotIn("joint_id", reply.get("data", {}))

    def test_unversioned_or_old_control_cannot_move_but_can_latch_stop(self):
        for version in (None, 1, "2", 2., True, 3):
            self.send("home", req=1, control_protocol=version)
            self.assertFalse(self.read()["ok"])
        self.assertFalse(self.issued)
        self.send("e", req=2, control_protocol=1)
        self.assertTrue(self.read()["ok"])
        self.assertFalse(self.core.gate.motion_allowed())

    def test_invalid_request_numbers_do_not_break_the_worker(self):
        for invalid in (float("nan"), 1.2, True, "\ud800"):
            self.send("home", req=invalid)
        self.send("home", req=9)
        reply = self.read()
        self.assertEqual(reply.get("req"), 9)
        self.assertIs(reply["ok"], True)
        self.assertEqual(self.issued, ["operator"])

    def test_malformed_correlation_still_latches_an_emergency(self):
        self.send("e", req=float("nan"))
        self.send("rtt")
        self.assertTrue(self.fence.wait(1.))
        self.assertFalse(self.core.gate.motion_allowed())

    def test_disconnected_claim_is_rechecked_after_decoding(self):
        # 在报文验收与最终请求控制权之间离开，即使同名窗口立刻回来也不能继承旧请求。
        self.send("rtt")
        self.assertTrue(self.fence.wait(1.))
        handle = self.core._handle

        def suspend(msg):
            self.entered.set()
            self.resume.wait(4.)
            return handle(msg)

        self.core._handle = suspend
        self.core.on_home = lambda cid, speed: (None if self.core._claim(cid) else "控制窗口已变化")
        self.send("home", req=11)
        self.assertTrue(self.entered.wait(1.))
        self.fence.clear()
        self.send("drop")
        self.send("add")
        self.send("rtt")
        self.assertTrue(self.fence.wait(1.))
        self.resume.set()
        self.assertIs(self.read()["ok"], False)
        self.assertFalse(self.core.gate.owner)
