"""启动、停机和控制权交接的并发回归。只用内存设备、本机临时端口和私有目录。"""
from __future__ import annotations

import os
import socket
import tempfile
import threading
import time
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

from robot_station.config import StationConfig
from robot_station.control_clock import now
from robot_station.lock import lock_held, port_open
from robot_station.maintenance import ServiceLease, request_exit
from robot_station.motion import MotionCore, run_motion_process
from robot_station.service import WebFront, _release_motion_child, _replace_old


class MaintenanceTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.path = Path(tmp.name)
        for key, value in (("maintenance._registry", lambda: self.path),
                           ("lock.MOTION_LOCK", self.path / "motion.lock"),
                           ("service.MOTION_LOCK", self.path / "motion.lock")):
            override = patch("robot_station." + key, value)
            override.start()
            self.addCleanup(override.stop)
        with socket.socket() as sock:
            sock.bind(("127.0.0.1", 0))
            self.port = sock.getsockname()[1]

    def test_stop_idle_never_starts_or_attaches_and_preserves_rejection(self):
        from robot_station import service

        with (patch.object(service, "_replace_old") as retire,
              patch.object(service, "inspect_runtime", side_effect=AssertionError("不能进入启动路径")),
              patch.object(service, "_setup_logging"), patch.object(service, "load_config", return_value=StationConfig())):
            for accepted in (False, True):
                retire.return_value = accepted
                self.assertEqual(service.main(["--stop-idle"]), 0 if accepted else 1)
            self.assertEqual(retire.call_count, 2)
            for flag in ("--motion-only", "--service", "--web-only", "--replace", "--in-process"):
                self.assertEqual(service.main(["--stop-idle", flag]), 1)
            self.assertEqual(retire.call_count, 2)

    def test_unknown_listener_and_wrong_pid_preserved(self):
        proc = Mock(pid=os.getpid()+1)
        proc.poll.return_value = None
        with socket.socket() as listener:
            listener.bind(("127.0.0.1", self.port))
            listener.listen(4)
            self.assertFalse(_replace_old(StationConfig(motion_port=self.port), web=False))
            self.assertTrue(port_open(self.port))
        stop = threading.Event()
        with ServiceLease("motion", self.port, stop, lambda: True):
            _release_motion_child(proc, self.port)
            self.assertFalse(stop.is_set())
            proc.terminate.assert_not_called()
            proc.kill.assert_not_called()

    def test_rejects_busy_lease_duplicate_and_stale_request(self):
        stop = threading.Event()
        check = Mock(return_value=False)
        with ServiceLease("web", self.port, stop, check) as lease:
            with self.assertRaises(RuntimeError):
                with ServiceLease("web", self.port, stop, check):
                    self.fail("不允许双重登记")
            lease.request.write_text(f"{time.monotonic()-4}\n", encoding="ascii")
            deadline = time.monotonic()+1
            while lease.request.exists() and time.monotonic() < deadline:
                time.sleep(.01)
            self.assertFalse(lease.request.exists())
            check.assert_not_called()
            self.assertFalse(request_exit("web", self.port))
            check.assert_called_once()
            self.assertFalse(stop.is_set())
        self.assertFalse(lease.path.exists())

    def test_idle_motion_process_releases_socket_and_lock(self):
        cfg = StationConfig(arm="sim", camera="mock", open_browser=False, motion_port=self.port)
        stop = threading.Event()
        failures = []

        def run():
            try:
                run_motion_process(cfg, stop)
            except Exception as exc:
                failures.append(exc)

        worker = threading.Thread(target=run, daemon=True)
        worker.start()
        try:
            end = time.monotonic()+4
            while not list(self.path.glob("*.owner")) and time.monotonic() < end:
                time.sleep(.01)
            self.assertTrue(port_open(self.port), failures)
            self.assertTrue(lock_held(self.path / "motion.lock"))
            while time.monotonic() < end and not request_exit("motion", self.port, expected_pid=os.getpid()):
                time.sleep(.02)
            self.assertTrue(stop.is_set(), failures)
            worker.join(timeout=3)
            self.assertFalse(worker.is_alive())
            self.assertFalse(lock_held(self.path / "motion.lock"))
            self.assertFalse(port_open(self.port))
            self.assertEqual(failures, [])
        finally:
            stop.set()
            worker.join(timeout=3)

    def test_live_connection_reference_blocks_shutdown_even_if_link_lost(self):
        core = MotionCore(StationConfig(arm="fafu", camera="mock"))
        self.assertFalse(core.begin_retirement())
        core._link_disconnected = True
        with patch.object(core.arm, "_robot", object()):
            self.assertFalse(core.begin_retirement())
        core.add_client("a")
        self.assertFalse(core.begin_retirement())
        core.drop_client("a")
        self.assertTrue(core.begin_retirement())
        self.assertIn("退出", core.on_power("a", True))
        self.assertFalse(core.handle({"t":"link", "action":"connect", "cid":"a"})["ok"])

    def test_web_retirement_needs_no_clients(self):
        front = WebFront(StationConfig(arm="sim", camera="mock"))
        front.clients.add("owner")
        self.assertFalse(front.begin_retirement())
        front.clients.clear()
        self.assertTrue(front.begin_retirement())
        with self.assertRaises(RuntimeError):
            front.add_client("late")

    def test_skipped_ticks_cannot_refresh_cached_sample(self):
        core = MotionCore(StationConfig(arm="sim", camera="mock"))
        t = now()-1
        core._arm_switching = True
        core.world.t_mono = t
        a = core.world.arm
        a.online = a.enabled = a.command_enabled = True
        a.feedback_deg, a.gripper_deg, a.gripper_open = [1]*6, 75, True
        core._step(now(), .01)
        state = core.snapshot()
        self.assertEqual(state["control"]["ticks"], 0)
        self.assertEqual(state["control"]["skipped"], 1)
        self.assertEqual(state["t_mono"], t)
        self.assertFalse(state["arm"]["command_enabled"])
        self.assertIsNone(state["arm"]["feedback_deg"])
        self.assertIsNone(state["arm"]["gripper_deg"])
        self.assertIsNone(state["arm"]["gripper_open"])

    def test_owner_transfer_blocked_while_previous_release_runs(self):
        core = MotionCore(StationConfig(arm="sim", camera="mock"))
        self.assertTrue(core.gate.claim("a"))
        inside, release = threading.Event(), threading.Event()

        def rotate():
            inside.set()
            release.wait(2)

        core._link_disconnected = True
        with patch.object(core, "_rotate_session", rotate):
            worker = threading.Thread(target=core.drop_client, args=("a",))
            worker.start()
            try:
                self.assertTrue(inside.wait(1))
                self.assertFalse(core.gate.claim("b"))
            finally:
                release.set()
                worker.join(2)
        self.assertFalse(worker.is_alive())
        self.assertTrue(core.gate.claim("b"))


if __name__ == "__main__":
    unittest.main()
