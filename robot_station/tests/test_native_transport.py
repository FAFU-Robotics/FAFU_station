"""站控调用实际 ABI 扩展，只有底层字节流来自可选 CMake 测试模块。"""
from __future__ import annotations

import json
import os
import tempfile
import struct
import threading
import time
import unittest
from pathlib import Path
from unittest.mock import patch

import numpy as np

from robot_station.adapters.fafu_arm import default_cfg_path, import_fafu_sdk
from robot_station.config import StationConfig
from robot_station.motion import MotionCore
from robot_station.programs import parse_script
from tests.native_device import _stream_path, check_pair, load_test_stream, new_arm


class StreamDiscovery(unittest.TestCase):
    def test_linux_script_output_matches_current_suffix(self):
        with tempfile.TemporaryDirectory() as temp:
            sdk = Path(temp)
            folder = sdk / "fafu_robot_cpp" / "build_linux" / "bin"
            folder.mkdir(parents=True)
            (folder / "fafu_test_stream.other.so").touch()
            with self.assertRaises(unittest.SkipTest):
                _stream_path(sdk, "linux", ".target.so")
            expected = folder / "fafu_test_stream.target.so"
            expected.touch()
            self.assertEqual(_stream_path(sdk, "linux", ".target.so"), expected)
            with self.assertRaises(unittest.SkipTest):
                _stream_path(sdk, "win32", ".target.so")

    def test_missing_and_other_builds_are_rejected(self):
        with tempfile.TemporaryDirectory() as name:
            paired, installed = Path(name)/"built", Path(name)/"installed"
            installed.write_bytes(b"runtime")
            with self.assertRaises(RuntimeError):
                check_pair(paired, installed)
            paired.write_bytes(b"different")
            with self.assertRaises(RuntimeError):
                check_pair(paired, installed)
            paired.write_bytes(installed.read_bytes())
            check_pair(paired, installed)


class NativeTransport(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.pm, cls.controller = import_fafu_sdk()
        cls.stream = load_test_stream()

    def setUp(self):
        self.device = self.stream.Fixture()
        self.bus = self.device.driver
        self.arm = new_arm(self.pm, self.controller, self.device)
        self.addCleanup(self.bus.close)
        self.addCleanup(self.arm.stop)

    def enable(self, *, tick=True):
        self.arm.start()
        self.assertIs(self.arm._robot.driver, self.bus)
        self.assertEqual(self.device.controls, [])
        self.assertIsNone(self.arm.set_powered(True))
        if tick:
            self.arm.servo(.01)
        snap = self.arm.poll()
        self.assertTrue(snap.command_enabled, snap.writer_error)
        self.assertFalse(snap.writer_error)
        return self.arm._robot

    def test_model_reload_leaves_and_reconfirms_real_mit_before_torque(self):
        driver = self.enable(tick=False)
        self.assertIsNone(self.arm.set_ctrl_mode("Gravity"))
        self.assertEqual(driver._mit_epoch, self.bus.write_epoch())
        starting = self.arm._model
        before = len(self.device.controls)
        with patch("robot_station.adapters.fafu_arm.persist_selected_urdf") as commit:
            self.assertIsNone(self.arm.set_grav_urdf("fafu_baseV1_teach.urdf"))
            commit.assert_called_once()
        self.assertIsNot(self.arm._model, starting)
        self.assertEqual(driver.model_sha256, self.arm._model.sha256)
        self.assertEqual(driver._mit_epoch, self.bus.write_epoch())
        self.assertTrue(self.arm._float_writer_active())
        sent = self.device.controls[before:]
        hold = next(i for i, (mid, _) in enumerate(sent) if mid == 0x90)
        self.assertTrue(any(mid == 0x93 for mid, _ in sent[hold+1:]))
        self.assertIsNone(self.arm.set_ctrl_mode("Position"))

    def test_torque_startup_cannot_accept_write_return_without_mit_feedback(self):
        driver = self.enable(tick=False)
        with patch.object(driver, "apply_compensation_torque", return_value=None) as ignored:
            error = self.arm.set_ctrl_mode("Gravity")
            self.assertTrue(error, "未进入 MIT 仍返回重力启动成功")
            self.assertIn("MIT", error)
            ignored.assert_called_once()
        self.assertFalse(self.arm.poll().command_enabled)
        self.assertFalse(self.arm.float_writer_active())

    def test_station_refuses_position_torque_path_before_sending_any_mit_control(self):
        driver = self.enable(tick=False)
        driver._use_group_mit = False
        before = len(self.device.controls)
        self.assertIn("MIT", self.arm.set_ctrl_mode("Impedance") or "")
        self.assertEqual(len(self.device.controls), before)
        self.assertFalse(self.arm.float_writer_active())

    def test_mit_exit_refusal_does_not_enable_reset_or_resume_motion(self):
        driver = self.enable(tick=False)
        self.assertIsNone(self.arm.set_ctrl_mode("Gravity"))
        self.device.alter(3, {"refuse_mode": 1})
        try:
            with (patch.object(driver, "enable", wraps=driver.enable) as enable,
                  patch.object(driver, "recover", wraps=driver.recover) as recover,
                  patch.object(driver, "hold_position", wraps=driver.hold_position) as hold):
                self.assertTrue(self.arm.set_ctrl_mode("Position"))
                snap = self.arm.poll()
                self.assertFalse(snap.enabled)
                self.assertFalse(snap.command_enabled)
                self.assertEqual(snap.mode_results[3]["status"], "failed")
                self.assertTrue(all(snap.mode_results[mid]["status"] == "confirmed" for mid in (1, 2, 4, 5, 6)))
                self.assertTrue(self.arm.apply_targets([0.]*6, 15))
                self.arm.servo(.01)
                enable.assert_not_called()
                recover.assert_not_called()
                hold.assert_not_called()
        finally:
            self.device.alter(3, {"refuse_mode": 0})

    def test_model_reload_refused_if_position_not_confirmed(self):
        self.enable(tick=False)
        self.assertIsNone(self.arm.set_ctrl_mode("Gravity"))
        starting = self.arm._model
        self.device.alter(3, {"refuse_mode": 1})
        with patch("robot_station.adapters.fafu_arm.persist_selected_urdf") as commit:
            error = self.arm.set_grav_urdf("fafu_baseV1_teach.urdf")
            self.assertIn("位置", error or "")
            commit.assert_not_called()
        self.assertIs(self.arm._model, starting)
        self.assertFalse(self.arm._float_writer_active())
        self.device.alter(3, {"refuse_mode": 0})

    def test_actual_packets_position_and_gripper_are_independent(self):
        self.enable()
        for opened, angle in ((True, 105.), (False, 0.)):
            self.assertIsNone(self.arm.set_gripper_open(opened, 300))
            self.arm.servo(.01)
            measured = self.bus.read_motor_state(7, .15)
            self.assertAlmostEqual(measured.position * 360., angle, delta=.0361)
            self.assertAlmostEqual(self.arm.poll().gripper_deg, measured.position * 360.)
        self.arm.servo(.01)
        groups = [bytes.fromhex(h) for mid, h in self.device.controls if mid == 0x90]
        self.assertGreaterEqual(len(groups), 2)
        for wire in groups:
            self.assertEqual(wire[36:42], bytes.fromhex("008000800080"))
            self.assertEqual(wire[-2:], bytes.fromhex("1701"))
        m7 = [bytes.fromhex(h) for mid, h in self.device.controls
              if mid == 7 and h.startswith("01000A0620")]
        self.assertEqual([struct.unpack_from("<hh", frame, 11) for frame in m7],
                         [(0, 0), (300, 2916), (300, 0)])

    def test_partial_mode_feedback_does_not_refresh_fault(self):
        self.enable()
        fresh = self.bus.read_fields(2, 31, .15)
        self.assertIsNotNone(fresh)
        ages = fresh.field_ages_ms()
        self.assertEqual(len(ages), 5)
        self.assertTrue(all(0 <= age < 250 for age in ages))
        for i, stamp in enumerate(fresh.field_rx_s):
            if stamp == fresh.field_rx_s[0]:
                self.assertEqual(ages[i], ages[0])
        self.device.alter(2, {"only_position": 1})
        self.assertIsNone(self.bus.read_fields(2, 17, .05))
        time.sleep(.26)
        stale = self.bus.read_fields(2, 2, .1)
        self.assertLess(stale.field_age_ms(2), 100)
        self.assertGreater(stale.field_age_ms(17), 250)
        ages = stale.field_ages_ms()
        self.assertLess(ages[1], 100)
        self.assertTrue(all(ages[i] > 250 for i in (0, 2, 3, 4)), ages)
        before = len(self.device.controls)
        self.arm.servo(.01)
        self.assertFalse(any(mid == 0x90 for mid, _ in self.device.controls[before:]))
        self.assertFalse(self.arm.poll().command_enabled)

    def test_latched_brake_retry_and_old_threads(self):
        self.enable()
        epoch = self.bus.write_epoch()
        self.device.alter(4, {"refuse_mode": 1})
        self.arm.emergency_stop()
        self.assertFalse(self.arm.poll().brake_confirmed)
        self.assertTrue(self.arm.resume_motion())
        self.device.alter(4, {"refuse_mode": 0})
        before = len(self.device.controls)
        self.arm.emergency_stop()
        self.assertEqual([mid for mid, _ in self.device.controls[before:]], [4])
        self.assertTrue(self.arm.poll().brake_confirmed)
        locked = self.bus.write_epoch()
        self.assertIsNone(self.arm.resume_motion())
        self.assertFalse(self.arm.poll().command_enabled)
        for old in (epoch, locked):
            with self.assertRaises(RuntimeError):
                self.bus.bind_writer(old)
            with self.assertRaises(RuntimeError):
                self.bus.brake_latched(4, old)

    def test_position_only_m7_requires_explicit_reenable_after_recovery(self):
        self.enable()
        self.device.alter(7, {"only_position": 1})
        time.sleep(.26)
        self.assertIn("M7", self.arm.set_gripper_open(True) or "")
        self.device.alter(7, {"only_position": 0})
        self.assertIsNotNone(self.bus.read_motor_state(7, .15))
        self.assertIn("重新使能", self.arm.set_gripper_open(True) or "")
        self.assertFalse(self.arm.poll().gripper_authorized)
        self.assertIsNone(self.arm.set_powered(False))
        self.arm.servo(.01)
        self.assertIsNone(self.arm.set_powered(True))
        self.assertIsNone(self.arm.set_gripper_open(True))

    def test_gripper_write_exception_retains_unconfirmed_stop(self):
        self.enable()
        self.assertIsNone(self.arm.set_gripper_open(True))
        self.device.fail_next(7)
        self.arm.servo(.01)
        snap = self.arm.poll()
        self.assertEqual(snap.gripper_action["status"], "failed")
        self.assertIn("写入失败", snap.writer_error)
        # 物理串口的短写和异常不能证明设备未收到指令。
        self.assertEqual(snap.interruption.get("status"), "unknown")
        self.assertIn("停止未确认", snap.writer_error)

    def direct_controller(self):
        # 独立 SDK 使用同步读取。测试工厂替换串口构造器，保留实际配置解析和原生协议。
        from fafu_robot_controller import FafuRobotController
        with patch.object(self.pm, "HightorqueSerial", return_value=self.bus), \
                patch.object(self.pm, "find_likely_debug_boards", side_effect=AssertionError("禁止枚举设备")):
            driver = FafuRobotController(
                cfg_path=str(default_cfg_path()), port="memory-only", auto_enable=False,
                has_gripper=True, gripper_motor_id=7, auto_polling=False, async_rx=False)
        self.assertIs(driver.driver, self.bus)
        return driver

    def test_calibrated_torque_frames_obey_limits_and_keep_m7_independent(self):
        with self.direct_controller() as driver:
            limits = np.array([15., 30., 30., 15., 5., 5.])
            driver.set_torque_limits(limits)
            # 配置传入后调用方改数组不能改变设备上限。
            limits[5] = 50.
            driver.set_torque_scale([1.]*5 + [1.3])
            driver.enable()
            initial = driver.get_joint_values(prefer_cache=False)
            before = len(self.device.controls)
            for group in (False, True):
                driver._use_group_mit = group
                with self.assertRaisesRegex(ValueError, "M6.*力矩"):
                    driver.apply_compensation_torque([0.]*5 + [4.])
                self.assertEqual(len(self.device.controls), before)
            # 同一组校准后 Nm，单轴和 MIT 中对应的有符号码必须完全一致。
            for group in (False, True):
                driver._use_group_mit = group
                start = len(self.device.controls)
                driver.apply_compensation_torque([15., 30., -30., -15., 5., -3.])
                commands = [(mid, bytes.fromhex(h)) for mid,h in self.device.controls[start:]]
                if group:
                    self.assertEqual([mid for mid,_ in commands],[0x93])
                    codes = [struct.unpack_from("<h",commands[0][1],10*i+4)[0] for i in range(6)]
                else:
                    self.assertEqual([mid for mid,_ in commands],list(range(1,7)))
                    codes = [struct.unpack_from("<h",frame,10)[0] for _,frame in commands]
                self.assertEqual(codes, [2238,4545,-4545,-2238,781,-609])
            np.testing.assert_array_equal(driver.get_joint_values(prefer_cache=False), initial)

    def test_no_unlimited_gripper_command_when_effort_omitted(self):
        with self.direct_controller() as driver:
            driver.enable()
            driver.cfg.gripper_max_torque_raw = 500  # 不能通过修改公开配置对象放宽本次连接的上限。
            start = len(self.device.controls)
            for kwargs in ({"effort":301}, {"effort":120,"effort_threshold":121}):
                with self.subTest(kwargs=kwargs), self.assertRaisesRegex(ValueError, "力矩|阈值"):
                    driver.gripper_control(0., block=False, **kwargs)
                self.assertEqual(len(self.device.controls), start)
            driver.open_gripper(block=False)
            driver.close_gripper(effort=120, block=False)
            commands = [(mid,bytes.fromhex(h)) for mid,h in self.device.controls[start:]]
            self.assertEqual([mid for mid,_ in commands],[7,7])
            self.assertEqual([struct.unpack_from("<hh", frame, 11) for _,frame in commands],
                             [(300,2916),(120,0)])

    def test_direct_sdk_without_polling_obtains_independent_terminal_samples(self):
        driver = self.direct_controller()
        with driver:
            driver.enable()
            driver.move_j([0.] * 6, block=True, timeout=.45)
            driver.open_gripper(block=True, effort=150, timeout=.45)
            self.assertAlmostEqual(driver.get_gripper_state().position * 360, 105., delta=.05)
            self.assertFalse(self.bus.is_polling())

    def test_pending_effort_is_part_of_current_command(self):
        self.enable()
        self.assertIsNone(self.arm.set_gripper_open(True, 150))
        self.assertIsNone(self.arm.set_gripper_effort(300))
        self.arm.servo(.01)
        m7 = [struct.unpack_from("<hh", bytes.fromhex(h), 11) for mid, h in self.device.controls
              if mid == 7 and h.startswith("01000A0620")]
        self.assertEqual(m7[-1], (150, 2916))
        self.assertEqual(self.arm.poll().gripper_action["effort"], 150)

    def test_power_off_never_leaves_a_queued_grip(self):
        self.enable()
        self.assertIsNone(self.arm.set_gripper_open(True))
        self.assertIsNone(self.arm.set_powered(False))
        self.arm.servo(.01)
        self.assertEqual(self.arm.poll().gripper_action["status"], "cancelled")
        self.assertIsNone(self.arm.set_powered(True))
        self.arm.servo(.01)
        self.assertAlmostEqual(self.arm.poll().gripper_deg, 0.)

    def test_power_off_during_unverified_contact_cannot_restart_old_monitor(self):
        self.enable()
        self.device.alter(7, {"stuck": 1})
        self.assertIsNone(self.arm.set_gripper_open(True))
        self.arm.servo(.01)
        self.assertEqual(self.arm.poll().gripper_action["status"], "sent")
        self.assertIsNone(self.arm.set_powered(False))
        self.arm.servo(.01)
        state = self.arm.poll()
        self.assertEqual(state.gripper_action["status"], "unknown")
        self.assertEqual(state.interruption.get("status"), "unknown")
        self.assertFalse(self.arm._grip.monitoring)
        self.assertIn("停止未确认", self.arm.set_powered(True) or "")

    def test_motion_requires_exact_integer_ids_no_wrapping(self):
        self.enable()
        ids = np.arange(1, 7, dtype=np.int32)
        before = len(self.device.controls)
        for bad in (ids + .25, ids.astype(np.int64) + 2**32, np.ones(6, dtype=bool)):
            with self.subTest(dtype=str(bad.dtype)), self.assertRaises((ValueError, TypeError)):
                self.bus.set_many_pos_vel_tqe_partial(bad, np.zeros(6), np.zeros(6), 0,
                                                       np.array([], dtype=np.int32), self.pm.PosUnit.Turns, 7)
        self.assertEqual(before, len(self.device.controls))

    def _run_close(self, failure=None):
        # 使用正式程序入口和真实节拍。记录目录、串口、设备全在夹具中隔离。
        nodes = parse_script("sleep(0.5)\ngripper_close()\nmovej([2,0,0,0,0,0])")
        self.device.alter(7, {"position": 2916, "stuck": int(bool(failure))})
        core = MotionCore(StationConfig(arm="sim", camera="mock", control_hz=100))
        core.arm = self.arm
        with tempfile.TemporaryDirectory() as tmp, patch.dict(os.environ, {"STATION_RECORDINGS_DIR": tmp}):
            core.start()
            try:
                self.assertIs(self.arm._robot.driver, self.bus)
                self.assertFalse(self.device.controls)
                core.add_client("cell")
                self.assertIsNone(core.on_power("cell", True))
                ack = core.on_workbench("cell", {
                    "action": "run", "session": core.snapshot()["connection"]["session"],
                    "request_id": "attempt", "name": "内存夹爪", "nodes": nodes,
                })
                self.assertTrue(ack["ok"], ack)
                deadline = time.monotonic() + 5
                injected = False
                while True:
                    core.on_touch("cell")
                    state = core.snapshot()
                    job = state["program"]
                    grip = state["arm"]["gripper_action"]
                    if job["status"] in ("completed", "error", "stopped"):
                        break
                    if failure and not injected:
                        if job["phase"] == "waiting" and failure == "before":
                            self.device.alter(7, {"silent": 1})
                            injected = True
                        elif grip.get("status") == "sent":
                            self.device.alter(7, {
                                "after": {"silent": 1}, "partial": {"only_position": 1},
                                "overtravel": {"position": -10},
                                "stuck": {"torque": -300}, "contact": {"torque": -300, "position": 1500},
                            }[failure])
                            injected = True
                    self.assertLess(time.monotonic(), deadline, job)
                    time.sleep(.005)
                sent = self.device.controls
                self.assertEqual(injected, bool(failure))
            finally:
                core.stop()
            self.assertFalse(self.bus.is_open())
            self.assertFalse(core._trace.dropped)
            events = [json.loads(line) for file in sorted((Path(tmp)/"workspace/diagnostics").glob("*.jsonl"))
                      for line in file.read_text(encoding="utf-8").splitlines()]
        timeline = [(row["event"], row["node"]) for row in events if row["event"] in ("dispatch", "verified")]
        m7 = [struct.unpack_from("<hh", bytes.fromhex(h), 11) for mid, h in sent
              if mid == 7 and h.startswith("01000A0620")]
        self.assertEqual(m7, [(0, 2916)] + ([(300, 0)] if failure != "before" else []))
        expected = [(event, node["id"]) for node in nodes for event in ("dispatch", "verified")]
        if failure:
            self.assertEqual(job["status"], "error", job)
            self.assertEqual(job["completed"], 1)
            self.assertEqual(timeline, expected[:2 if failure == "before" else 3])
            self.assertTrue(all(struct.unpack_from("<h", bytes.fromhex(h))[0] == 0
                                for mid, h in sent if mid == 0x90))
            self.assertTrue(job["error"])
        else:
            self.assertEqual(job["status"], "completed", job)
            self.assertEqual(timeline, expected)
            self.assertEqual(grip["result"], "at_angle")
        return state, events

    def test_close_requires_verified_endpoint_before_next_motion(self):
        self._run_close()

    def test_missing_m7_blocks_dispatch(self):
        self._run_close("before")

    def test_loss_after_close_never_releases_next_motion(self):
        state, _ = self._run_close("after")
        self.assertEqual(state["arm"]["interruption"]["status"], "unknown")
        self.assertIn("未确认", state["program"]["error"])

    def test_outside_grip_limit_but_within_tolerance_cannot_release_next_joint(self):
        state, _ = self._run_close("overtravel")
        self.assertIn("超出", state["program"]["error"])
        self.assertEqual(state["arm"]["interruption"]["status"], "unknown")
        self.assertAlmostEqual(state["arm"]["gripper_deg"], -.36)
        self.assertIsNone(state["arm"]["gripper_open"])

    def test_out_of_range_state_is_visible_but_cannot_command_the_gripper(self):
        driver = self.enable(tick=False)
        self.device.alter(7, {"position": 2920})
        self.bus.read_motor_state(7, .1)
        before = len(self.device.controls)
        snap = self.arm.poll()
        self.assertTrue(snap.enabled)
        self.assertAlmostEqual(snap.gripper_deg, 105.12)
        self.assertFalse(snap.gripper_authorized)
        self.assertIsNone(snap.gripper_open)
        self.assertTrue(snap.motors[-1]["online"])
        self.assertFalse(snap.motors[-1]["ok"])
        self.assertIn("超出", self.arm.set_gripper_open(False) or "")
        with self.assertRaises(RuntimeError):
            driver.close_gripper(block=False)
        self.assertEqual(before, len(self.device.controls))

    def test_partial_fields_after_close_block_dispatch(self):
        self._run_close("partial")

    def test_contact_does_not_imply_completed_or_holding(self):
        state, _ = self._run_close("contact")
        self.assertEqual(state["arm"]["gripper_action"]["result"], "contact")
        self.assertIn("接触", state["program"]["error"])
        self.assertEqual(state["arm"]["interruption"].get("status"), "unknown")
        self.assertIn("停止未确认", state["program"]["error"])

    def test_stall_reports_uncertain_stop_in_job_and_diagnostics(self):
        state, events = self._run_close("stuck")
        self.assertEqual(state["arm"]["gripper_action"]["result"], "stalled")
        self.assertEqual(state["arm"]["interruption"]["status"], "unknown")
        self.assertIn("未确认", state["program"]["error"])
        error = next(e for e in events if e["event"] == "error")
        self.assertEqual(error["reason"], state["program"]["error"])
        self.assertEqual(error["interruption"]["status"], "unknown")

    def test_control_loop_callback_and_abort_error(self):
        ticks, errors = [], []
        def tick(index, elapsed):
            ticks.append(index)
            if index == 2:
                raise ValueError("injected")
            return True
        result = self.bus.run_control_loop(200., [], tick, on_exception=errors.append)
        self.assertEqual((result, ticks), (2, [0, 1, 2]))
        self.assertIn("injected", str(errors))
        self.assertFalse(self.bus.is_async_rx())
        result = self.bus.run_control_loop(200., [], tick, abort_check=lambda: True)
        self.assertEqual(result, 1)
        self.assertEqual(self.device.controls, [])

    def test_revoke_during_python_control_loop(self):
        started = threading.Event()
        release = threading.Event()
        result = []
        def tick(index, elapsed):
            started.set()
            release.wait(1)
            return False
        runner = threading.Thread(target=lambda: result.append(
            self.bus.run_control_loop(100., [], tick, stop_on_abort=False)))
        runner.start()
        try:
            self.assertTrue(started.wait(1))
            self.bus.revoke_motion()
        finally:
            release.set()
            runner.join(2)
        self.assertFalse(runner.is_alive())
        self.assertNotEqual(result, [0])
        self.assertFalse(self.device.controls)


if __name__ == "__main__":
    unittest.main()
