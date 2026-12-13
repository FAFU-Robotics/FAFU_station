"""用受控线程和内存相机检查关闭、重入和热插拔，不访问设备。"""
import threading
import unittest
from unittest.mock import Mock

from robot_station.adapters.camera import AutoCameraBank, CamInfo, MockCameraBank, RealSenseCameraBank
from robot_station.adapters.fafu_arm import FafuArm
from robot_station.adapters.fafu_sim import FakeFafuController
from robot_station.config import StationConfig
from robot_station.service import WebFront
from robot_station.usb_watch import UsbWatcher


class AuxiliaryLifecycleTests(unittest.TestCase):
    def setUp(self):
        self.entered = threading.Event()
        self.release = threading.Event()
        self.errors = []

    def pause(self):
        self.entered.set()
        self.release.wait(3)

    def background(self, fn):
        def run():
            try:
                fn()
            except Exception as exc:
                self.errors.append(exc)

        job = threading.Thread(target=run, daemon=True)
        job.start()
        self.addCleanup(job.join, 2)
        self.addCleanup(self.release.set)
        return job

    def test_adapter_stop_waits_for_controller_constructor(self):
        def create(**kwargs):
            self.pause()
            return FakeFafuController(**kwargs)
        arm = FafuArm(controller_cls=create, required=True)
        self.addCleanup(arm.stop)
        opening = self.background(arm.start)
        self.assertTrue(self.entered.wait(1))
        closing = self.background(arm.stop)
        closing.join(.04)
        self.assertTrue(closing.is_alive())
        self.release.set()
        opening.join(2)
        closing.join(2)
        self.assertFalse(self.errors, self.errors)
        self.assertIsNone(arm._robot)

    def test_watcher_retains_stalled_thread_and_suppresses_late_callback(self):
        seen = []

        def slow():
            if watcher.checks == 1:
                return ((),)
            self.pause()
            return (("USB",),)

        watcher = UsbWatcher(interval_s=.05, serial_fn=slow, on_arm=seen.append, settle_rounds=1)
        watcher.start()
        self.addCleanup(watcher.stop)
        self.addCleanup(self.release.set)
        self.assertTrue(self.entered.wait(1))
        old = watcher._thread
        with self.assertRaises(TimeoutError):
            watcher.stop(timeout=.01)
        self.assertIs(watcher._thread, old)
        with self.assertRaises(RuntimeError):
            watcher.start()
        self.release.set()
        watcher.stop()
        watcher.rescan()
        self.assertIsNone(watcher._thread)
        self.assertFalse(seen)

    def test_rescan_while_running_never_enumerates_in_the_caller(self):
        def slow():
            if threading.current_thread() is worker[0]:
                self.pause()
            calls.append(threading.current_thread())
            return ((),)

        calls, worker = [], [None]
        watcher = UsbWatcher(interval_s=.05, serial_fn=slow)
        watcher.start()
        self.addCleanup(watcher.stop)
        self.addCleanup(self.release.set)
        worker[0] = watcher._thread
        self.assertTrue(self.entered.wait(1))
        watcher.rescan()
        self.release.set()
        watcher.stop()
        self.assertTrue(calls)
        self.assertEqual(set(calls), {worker[0]})

    def test_failed_confirmation_is_not_a_settled_change(self):
        serial = Mock(side_effect=[((),), (("COM5",),), OSError("probe")])
        seen = []
        watcher = UsbWatcher(serial_fn=serial, on_arm=seen.append, settle_s=0, settle_rounds=2)
        watcher.rescan()
        watcher.rescan()
        self.assertEqual(seen, [])

    def test_mock_start_is_idempotent_and_stopped_camera_is_offline(self):
        bank = MockCameraBank(1, 16, 8, 5)
        self.addCleanup(bank.stop)
        self.assertFalse(bank.poll().online[0])
        bank.start()
        bank.start()
        self.assertEqual(len(bank._threads), 1)
        bank.stop()
        self.assertIsNone(bank.latest_png(0))
        self.assertFalse(bank.poll().online[0])

    def test_realsense_keeps_the_pipeline_if_stop_failed(self):
        bank = RealSenseCameraBank(CamInfo("camera"), 16, 8, 5)
        pipe = Mock()
        pipe.stop.side_effect = [OSError("busy"), None]
        bank._pipeline = pipe
        with self.assertRaisesRegex(OSError, "busy"):
            bank.stop()
        self.assertIs(bank._pipeline, pipe)
        bank.stop()
        self.assertIsNone(bank._pipeline)
        self.assertEqual(pipe.stop.call_count, 2)

    def test_real_camera_cannot_be_opened_twice_or_leave_a_stale_frame(self):
        bank = RealSenseCameraBank(CamInfo("camera"), 16, 8, 5)
        pipe = Mock()
        pipe.wait_for_frames.side_effect = lambda **kwargs: self.pause()
        bank._open_pipeline = Mock(return_value=pipe)
        self.addCleanup(bank.stop)
        self.addCleanup(self.release.set)
        bank.start()
        self.assertTrue(self.entered.wait(1))
        bank.start()
        self.assertEqual(bank._open_pipeline.call_count, 1)
        with bank._lock:
            bank._online = True
            bank._png = b"old"
        self.release.set()
        bank.stop()
        self.assertFalse(bank.poll().online[0])
        self.assertIsNone(bank.latest_png(0))
        self.assertEqual(pipe.stop.call_count, 1)

    def test_late_discovery_cannot_start_a_camera_after_stop(self):
        bank = AutoCameraBank(1, 16, 8, 5)
        picked = Mock(device="late")
        bank._choose = lambda: self.pause() or picked
        opening = self.background(bank.start)
        self.assertTrue(self.entered.wait(1))
        closing = self.background(bank.stop)
        closing.join(.04)
        self.release.set()
        opening.join(1)
        closing.join(1)
        self.assertFalse(self.errors, self.errors)
        bank.rescan()
        picked.start.assert_not_called()
        self.assertFalse(bank.poll().online[0])

    def test_rescan_compares_camera_serial_not_just_model(self):
        bank = AutoCameraBank(1, 16, 8, 5)
        one = RealSenseCameraBank(CamInfo("D405", serial="1"), 16, 8, 5)
        two = RealSenseCameraBank(CamInfo("D405", serial="2"), 16, 8, 5)
        two.start = Mock()
        bank._inner = one
        bank._choose = lambda: two
        self.addCleanup(bank.stop)
        self.assertIs(bank.rescan(), two)
        two.start.assert_called_once()

    def test_failed_camera_release_blocks_replacement_and_can_retry(self):
        bank = AutoCameraBank(1, 16, 8, 5)
        old = Mock(device="one")
        old.stop.side_effect = [TimeoutError("busy"), None]
        bank._inner = old
        picked = Mock(device="two")
        bank._choose = lambda: picked
        with self.assertRaises(TimeoutError):
            bank.rescan()
        self.assertIs(bank._inner, old)
        picked.start.assert_not_called()
        bank.stop()
        self.assertEqual(old.stop.call_count, 2)

    def test_front_closes_motion_and_waits_for_camera_boot(self):
        events = []
        front = WebFront(StationConfig(camera="mock"))
        front.motion = Mock()
        front.camera = Mock()
        front.camera.start.side_effect = lambda: self.pause() or events.append("opened")
        front.camera.stop.side_effect = lambda: events.append("closed")
        front.start()
        self.assertTrue(self.entered.wait(1))
        stopping = self.background(front.stop)
        stopping.join(.05)
        self.assertTrue(stopping.is_alive())
        front.motion.close.assert_called()
        self.release.set()
        stopping.join(2)
        self.assertFalse(stopping.is_alive())
        self.assertFalse(self.errors, self.errors)
        self.assertEqual(events, ["opened", "closed"])
        front._watch_camera(True)
        front.camera.rescan.assert_not_called()
        with self.assertRaises(RuntimeError):
            front.start()
