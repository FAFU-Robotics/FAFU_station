"""启动和释放使用内存设备。不允许握手重入或停止返回后启动写者。"""
import threading
import time
import unittest
from unittest.mock import patch

from robot_station.config import StationConfig
from robot_station.motion import MotionCore


class LifecycleTests(unittest.TestCase):
    def setUp(self):
        self.core = MotionCore(StationConfig(arm="sim", camera="mock"))
        self.addCleanup(self.core.stop)
        self.errors = []
        self.entered = threading.Event()
        self.resume = threading.Event()
        self.addCleanup(self.resume.set)

    def run_async(self, fn):
        def run():
            try:
                fn()
            except Exception as exc:
                self.errors.append(exc)
        thread = threading.Thread(target=run, daemon=True)
        thread.start()
        self.addCleanup(thread.join, 3)
        return thread

    def slow_boot(self):
        start = self.core.arm.start
        def delayed():
            self.entered.set()
            self.resume.wait(2)
            start()
        self.core.arm.start = delayed
        boot = self.run_async(self.core.start)
        self.assertTrue(self.entered.wait(1))
        return boot

    def test_startup_refuses_a_second_connection_but_still_takes_emergency(self):
        boot = self.slow_boot()
        arm = self.core.arm
        try:
            self.core.add_client("user")
            self.assertTrue(self.core.on_link("user", "connect", "simulation"))
            self.assertIs(self.core.arm, arm)
            self.core.on_estop("启动尚未完成")
        finally:
            self.resume.set()
            boot.join(2)
        self.assertFalse(boot.is_alive())
        self.assertFalse(self.core.gate.motion_allowed())
        self.assertFalse(self.core.snapshot()["arm"]["command_enabled"])
        self.assertFalse(self.errors, self.errors)

    def test_slow_boot_cannot_resurrect_a_stopped_motion_core(self):
        boot = self.slow_boot()
        stop = self.run_async(self.core.stop)
        try:
            self.assertTrue(self.core._stop.wait(.5))
            stop.join(.05)
            self.assertTrue(stop.is_alive(), "设备仍在打开，stop 不得先报告退出")
        finally:
            self.resume.set()
            boot.join(2)
            stop.join(2)
        self.assertFalse(stop.is_alive() or boot.is_alive())
        self.assertFalse(self.errors, self.errors)
        self.assertTrue(self.core._stop.is_set())
        self.assertIsNone(self.core._tick_th)
        self.assertIsNone(self.core.arm._robot)
        self.assertIsNone(self.core.add_client("late"))

    def test_repeated_start_does_not_leave_an_untracked_tick_loop(self):
        self.core.start()
        previous = self.core._tick_th
        with self.assertRaises(RuntimeError):
            self.core.start()
        self.assertIs(self.core._tick_th, previous)

    def test_stopped_core_will_not_open_a_new_arm(self):
        self.core.start()
        self.core.add_client("user")
        self.core.stop()
        self.assertTrue(self.core.on_link("user", "connect", "simulation"))
        self.assertIsNone(self.core.arm._robot)
        self.assertFalse(self.core.snapshot()["arm"]["online"])

    def test_rt_setup_and_teardown_belong_to_the_control_thread(self):
        changed = []
        with patch("robot_station.motion._linux_rt_begin",
                   side_effect=lambda: changed.append(("setup", threading.current_thread())) or True), \
             patch("robot_station.motion._linux_rt_end",
                   side_effect=lambda: changed.append(("reset", threading.current_thread()))):
            self.core.start()
            worker = self.core._tick_th
            self.core.stop()
        self.assertEqual(changed, [("setup", worker), ("reset", worker)])

    def test_busy_connect_cannot_publish_online_or_keep_an_arm_after_stop(self):
        self.core.start()
        self.core.add_client("user")
        self.assertIsNone(self.core.on_link("user","disconnect"))
        from robot_station.adapters.arm import build_arm
        arm = build_arm("sim", 6, 40., True)
        start = arm.start
        def slow():
            self.entered.set()
            self.resume.wait(2)
            start()
        arm.start = slow
        result = []
        with patch("robot_station.motion.build_arm", return_value=arm):
            link = self.run_async(lambda: result.append(self.core.on_link("user","connect","simulation")))
            self.assertTrue(self.entered.wait(1))
            stop = self.run_async(self.core.stop)
            try:
                self.assertTrue(self.core._stop.wait(.5))
                time.sleep(.03)
            finally:
                self.resume.set()
                link.join(2)
                stop.join(2)
        self.assertFalse(link.is_alive() or stop.is_alive())
        self.assertFalse(self.errors, self.errors)
        self.assertTrue(result and result[0], result)
        self.assertIsNone(arm._robot)
        self.assertFalse(self.core.snapshot()["arm"]["online"])
