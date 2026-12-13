"""站控、实际 Python SDK、原生配置/命令对象的离线联调。

只有串口边界被替换，所有位姿都由内存设备明确发布。禁止枚举或打开 USB。
"""
from __future__ import annotations

import copy
import math
import tempfile
import threading
import time
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

from robot_station.adapters.fafu_arm import FafuArm, default_cfg_path, import_fafu_sdk
from robot_station.adapters.fafu_kin import load_cfg_limits, load_gripper_effort
from robot_station.adapters.fafu_sim import FakeMotorState


class MemoryBus:
    def __init__(self):
        self.epoch = 0
        self.bound = threading.local()
        self.online = True
        self.async_rx = False
        self.polled = ()
        self.writes = []
        self.missing, self.stuck, self.silent = set(), set(), set()
        self.states = {}
        for mid in range(1, 8):
            state = FakeMotorState(mode=0, position=75 / 360 if mid == 7 else 0)
            state.id = mid
            self.states[mid] = state
        self.limits = {}
        self.fail_servo = False
        self.follow = True
        self.fail_gripper = False
        self.servo_hook = None

    def configure_motion_guard(self, ids, max_age):
        self.guarded = (tuple(ids), max_age)

    def write_epoch(self):
        return self.epoch

    def bind_writer(self, epoch):
        if epoch != self.epoch or epoch & 1:
            raise RuntimeError("普通写入已撤销")
        self.bound.epoch = epoch

    def revoke_motion(self):
        self.epoch = (self.epoch + 1) | 1
        return self.epoch

    def resume_motion(self, epoch):
        if self.epoch != epoch or not epoch & 1:
            return False
        self.epoch += 1
        return True

    def _commit(self, *event):
        self.bind_writer(self.bound.epoch)
        self.writes.append(event)

    def publish(self, mid, **changes):
        state = self.states[mid]
        vars(state).update(changes)
        state.field_seq = [x + 1 for x in state.field_seq]
        state.field_rx_s = [time.perf_counter()] * 5

    def get_cached_state(self, mid):
        return None if mid in self.missing else copy.copy(self.states[mid])

    def get_states(self, ids):
        return {m: self.get_cached_state(m) for m in ids if m not in self.missing}

    def read_fields(self, mid, fields, timeout):
        if mid in self.missing or mid in self.silent:
            return None
        self.publish(mid)
        return self.get_cached_state(mid)

    def read_motor_state(self, mid, timeout):
        return self.read_fields(mid, 31, timeout)

    def get_position_limit_turns(self, mid):
        return self.limits.get(mid)

    def get_stats(self):
        return SimpleNamespace(last_rx_age_ms=1)

    def is_open(self):
        return self.online

    def close(self):
        self.online = False

    def is_async_rx(self):
        return self.async_rx

    def enable_async_rx(self):
        self.async_rx = True

    def disable_async_rx(self):
        self.async_rx = False

    def is_polling(self):
        return bool(self.polled)

    def start_state_polling(self, ids, hz):
        self.polled = tuple(ids)

    def stop_state_polling(self):
        self.polled = ()

    def set_timeout(self, mid, ms):
        self._commit("watchdog", mid, ms)

    def brake_latched(self, mid, epoch):
        if not epoch & 1 or self.epoch != epoch:
            raise RuntimeError("制动代次已失效")
        self.writes.append(("mode", mid, 15))
        if mid not in self.stuck and mid not in self.missing:
            self.publish(mid, mode=15)

    def set_motor_mode(self, mid, mode):
        self._commit("mode", mid, mode)
        if mid not in self.stuck and mid not in self.missing:
            self.publish(mid, mode=mode)

    def motor_reset(self, mid):
        self._commit("reset", mid)
        raise AssertionError("禁止隐式复位")

    def set_many_pos_vel_tqe_partial(self, ids, positions, velocities, effort, hold, unit, slots, timeout):
        if self.servo_hook:
            self.servo_hook()
        if self.fail_servo:
            return False
        self._commit("servo", tuple(ids), slots, tuple(hold), tuple(positions))
        if self.follow:
            for mid, pos in zip(ids, positions):
                self.publish(int(mid), position=float(pos))

    def set_many_pos_vel_tqe(self, commands, unit, slots, timeout):
        self._commit("hold", tuple(c.motor_id for c in commands), slots, tuple(c.vel_rps for c in commands))

    def set_pos_vel_tqe(self, mid, target, velocity, effort, unit):
        if self.fail_gripper:
            return False
        self._commit("grip", mid, target, effort)
        if self.follow:
            self.publish(mid, position=target)

    def set_many_mit(self, ids, *args):
        self._commit("mit", tuple(ids))
        for mid in ids:
            if mid not in self.stuck:
                self.publish(mid, mode=11)


class SdkIntegration(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.pm, cls.Controller = import_fafu_sdk()
        cls.cfg = default_cfg_path()

    def setUp(self):
        bus = self.bus = MemoryBus()
        native = self.pm.RobotConfig
        self.native = native

        def load_config(path):
            # 原生配置做全部解析，内存设备只接收已归一化的限位。
            parsed = native.load(path)
            def apply(target):
                self.assertIs(target, bus)
                target.limits = dict(parsed.limits)
            return SimpleNamespace(apply_limits_to=apply, **{key: getattr(parsed, key) for key in (
                "limits", "motor_ids", "port", "baudrate", "motor_types", "max_torque_raw",
                "gripper_max_torque_raw", "control_rate_hz", "use_async_rx", "trajectory_dt_s")})

        for stub in (
            patch.object(self.pm, "HightorqueSerial", return_value=bus),
            patch.object(self.pm, "find_likely_debug_boards", side_effect=AssertionError("禁止枚举")),
            patch.object(self.pm, "RobotConfig", SimpleNamespace(load=load_config)),
            patch.object(self.Controller, "_pick_serial_port", return_value="memory-only"),
        ):
            stub.start()
            self.addCleanup(stub.stop)

        def factory(**kwargs):
            kwargs.pop("allow_motion")
            self.assertIs(kwargs["auto_enable"], False)
            return self.Controller(**kwargs)

        self.arm = FafuArm(controller_cls=factory, required=True, allow_motion=True,
                           cfg_path=str(self.cfg))
        self.addCleanup(self.arm.stop)

    def enable(self):
        self.arm.start()
        self.assertFalse(self.bus.writes)
        self.assertIsNone(self.arm.set_powered(True))
        self.arm.servo(0.01)
        snap = self.arm.poll()
        self.assertFalse(snap.writer_error, snap.writer_error)
        self.assertTrue(snap.command_enabled)
        return self.arm._robot

    def test_startup_summary_does_not_reuse_expired_first_axis(self):
        first = self.bus.states[1]

        def read(mid, timeout):
            if mid == 7:
                first.age = 251
            return self.bus.states[mid]

        with patch.object(self.bus, "read_motor_state", side_effect=read):
            self.arm.start()
        health = self.arm._robot.startup_health
        self.assertIn("过期", health[1])
        self.assertEqual(health[7], "")
        self.assertFalse(self.bus.writes)

    def test_preserve_close_only_stops_polling_and_closes_transport(self):
        # 使用完整构造的控制器，验证真实的读线程、写入许可与释放路径。
        self.arm.start()
        robot, bus = self.arm._robot, self.bus
        self.assertTrue(bus.is_polling() and bus.is_async_rx() and bus.is_open())
        with patch.object(bus, "close", wraps=bus.close) as close:
            robot.close_connection(joint_release="preserve")
            robot.close_connection(joint_release="preserve")
            close.assert_called_once_with()
        self.assertFalse(bus.is_polling())
        self.assertFalse(bus.is_async_rx())
        self.assertFalse(bus.is_open())
        self.assertTrue(bus.write_epoch() & 1)
        self.assertEqual(bus.writes, [])

    def test_original_configuration_and_slots_never_follow_online_set(self):
        self.bus.missing.add(7)
        robot = self.enable()
        self.assertEqual(tuple(robot.cfg.motor_ids), tuple(range(1, 8)))
        self.assertEqual(self.bus.guarded, (tuple(range(1, 7)), 250.0))
        self.assertEqual(self.bus.polled, tuple(range(1, 8)))
        self.assertEqual(self.bus.writes[-1][0:4], ("servo", tuple(range(1, 7)), 7, ()))
        self.arm._freeze_measured_pose()
        self.assertEqual(self.bus.writes[-1], ("hold", tuple(range(1, 7)), 7, (0.0,) * 6))
        self.assertFalse(robot.gripper_online)
        self.assertIn("M7", self.arm.set_gripper_open(False) or "")
        self.bus.missing.clear()
        self.assertTrue(robot.gripper_online)
        self.assertIn("模式 0", self.arm.set_gripper_open(False) or "")
        self.bus.publish(7, mode=10)
        # 重新上线只恢复可观测性，不得从外部位置模式自动接管。
        self.assertIn("重新使能", self.arm.set_gripper_open(False, 300) or "")
        self.assertFalse(self.arm.poll().gripper_authorized)
        self.assertFalse(any(w[0] == "grip" for w in self.bus.writes))
        self.assertIsNone(self.arm.set_powered(False))
        self.arm.servo(.01)
        self.assertIsNone(self.arm.set_powered(True))
        self.assertTrue(self.arm.poll().gripper_authorized)
        self.assertIsNone(self.arm.set_gripper_open(False, 300))
        self.arm.servo(0.01)
        self.assertEqual(self.bus.writes[-1], ("grip", 7, 0.0, 300))
        self.assertEqual(self.arm.poll().gripper_action["status"], "sent")
        self.assertEqual(self.bus.polled, tuple(range(1, 8)))

    def test_gripper_status_cannot_mix_two_feedback_revisions(self):
        self.enable()
        fetch = self.bus.get_states
        calls = []

        def overtravel_just_after_read(ids):
            current = fetch(ids)
            if 7 in ids:
                calls.append(current[7].position)
                self.bus.publish(7, position=-.001)
            return current

        with patch.object(self.bus, "get_states", side_effect=overtravel_just_after_read):
            snap = self.arm.poll()
        # 第一帧仍对应正常回包，不能把下一次越限撤权套在这一帧上。
        self.assertTrue(snap.gripper_authorized, (calls, snap.gripper_deg))
        self.assertEqual(len(calls), 1)
        self.assertAlmostEqual(snap.gripper_deg, calls[0]*360.)
        self.assertIn("超出", self.arm.set_gripper_open(False) or "")
        snap = self.arm.poll()
        self.assertFalse(snap.gripper_authorized)
        self.assertAlmostEqual(snap.gripper_deg, -.36)
        self.assertFalse(any(w[0] == "grip" for w in self.bus.writes))

    def test_gripper_transient_overtravel_cannot_reauthorize_after_recovery(self):
        self.enable()
        self.bus.publish(7, position=-.001)
        fetch = self.bus.get_states

        def recover_just_after_read(ids):
            current = fetch(ids)
            if 7 in ids:
                self.bus.publish(7, position=.08)
            return current

        with patch.object(self.bus, "get_states", side_effect=recover_just_after_read):
            snap = self.arm.poll()
        self.assertFalse(snap.gripper_authorized)
        self.assertAlmostEqual(snap.gripper_deg, -.36)
        self.assertIn("超出", snap.samples[7].limit_error)
        recovered = self.arm.poll()
        self.assertAlmostEqual(recovered.gripper_deg, .08*360.)
        self.assertFalse(recovered.gripper_authorized)
        self.assertIn("重新使能", self.arm.set_gripper_open(False) or "")
        self.assertFalse(any(w[0] == "grip" for w in self.bus.writes))

    def test_observed_m7_loss_revokes_only_gripper_until_enable(self):
        from robot_station.feedback import device_problem
        robot = self.enable()
        self.bus.missing.add(7)
        snap = self.arm.poll()
        self.assertFalse(snap.gripper_authorized)
        self.bus.missing.clear()
        self.bus.publish(7, mode=10)
        snap = self.arm.poll()
        # 逐个设备读取原生时钟，完整快照在最后一个设备采样后才可消费。
        now = max(m.observed_s for m in snap.samples.values())
        self.assertEqual(device_problem(snap, now), "")
        self.assertIn("重新使能", device_problem(snap, now, gripper=True))
        with self.assertRaisesRegex(RuntimeError, "重新使能"):
            robot.close_gripper(block=False, effort=300)
        self.assertFalse(any(w[0] == "grip" for w in self.bus.writes))

    def test_missing_joint_never_shrinks_the_original_configuration(self):
        self.bus.missing.add(3)
        self.arm.start()
        self.assertIn("J3", self.arm.set_powered(True) or "")
        self.assertFalse(self.bus.writes)
        self.assertFalse(self.arm.poll().command_enabled)
        self.bus.missing.clear()
        self.assertIsNone(self.arm.set_powered(True))

    def test_explicit_enable_requires_new_readback_for_each_joint(self):
        self.bus.silent.add(4)
        self.arm.start()
        self.assertIn("M4", self.arm.set_powered(True) or "")
        self.assertEqual(self.arm.poll().mode_results[4]["status"], "unknown")
        self.assertFalse(self.arm.poll().command_enabled)

    def test_blocked_mode_does_not_trigger_motor_reset(self):
        self.bus.publish(2, mode=11)
        self.bus.stuck.add(2)
        self.arm.start()
        self.assertIn("M2", self.arm.set_powered(True) or "")
        self.assertFalse(any(w[0] == "reset" for w in self.bus.writes))
        self.assertEqual(self.arm.poll().mode_results[2]["status"], "failed")

    def test_feedback_is_independent_from_the_gripper_command(self):
        self.enable()
        self.bus.follow = False
        self.assertIsNone(self.arm.set_gripper_deg(10, 225))
        self.arm.servo(0.01)
        self.assertEqual(self.bus.writes[-1][0:2], ("grip", 7))
        self.assertAlmostEqual(self.bus.writes[-1][2], 10/360)
        self.assertEqual(self.bus.writes[-1][3], 225)
        snap = self.arm.poll()
        self.assertAlmostEqual(snap.gripper_deg, 75)
        self.assertEqual(snap.gripper_target_deg, 10)
        self.bus.missing.add(7)
        self.arm.servo(0.01)
        snap = self.arm.poll()
        self.assertIsNone(snap.gripper_open)
        self.assertTrue(snap.writer_error)
        self.assertEqual(snap.interruption["status"], "unknown")
        self.assertIsNotNone(self.arm.home(20))

    def test_estop_needs_all_devices_and_no_auto_enable_on_clear(self):
        self.enable()
        self.bus.stuck.add(2)
        self.arm.emergency_stop()
        self.assertFalse(self.arm.poll().brake_confirmed)
        self.assertIsNotNone(self.arm.resume_motion())
        self.bus.stuck.clear()
        self.bus.writes.clear()
        self.arm.emergency_stop()
        self.assertEqual(self.bus.writes, [("mode", 2, 15)])
        self.assertTrue(self.arm.poll().brake_confirmed)
        self.assertIsNone(self.arm.resume_motion())
        self.assertFalse(self.arm.poll().command_enabled)
        self.assertIsNotNone(self.arm.home(20))
        self.assertIsNone(self.arm.set_powered(True))
        self.arm.servo(0.01)
        self.assertTrue(self.arm.poll().command_enabled)

    def test_rejected_motion_frame_does_not_advance_serial(self):
        self.enable()
        count = self.arm.poll().joint_serial
        self.bus.fail_servo = True
        self.arm.servo(0.01)
        self.assertIn("拒绝", self.arm.poll().writer_error)
        self.assertEqual(self.arm.poll().joint_serial, count)
        self.assertFalse(self.arm.poll().command_enabled)

    def _prepare_gravity(self):
        self.arm.start()
        self.assertIsNone(self.arm.set_powered(True))
        self.bus.writes.clear()

    def test_gravity_requires_real_six_axis_mode_readback(self):
        self._prepare_gravity()
        self.bus.stuck.add(3)
        self.assertIn("M3", self.arm.set_ctrl_mode("Gravity") or "")
        self.assertEqual(self.arm.poll().mode_results[3]["status"], "failed")
        self.assertFalse(self.arm.poll().command_enabled)
        self.assertEqual(len([w for w in self.bus.writes if w[0] == "mit"]), 1)
        self.assertFalse(any(w[0] == "reset" for w in self.bus.writes))

    def test_float_transition_and_runtime_mode_loss(self):
        self._prepare_gravity()
        self.assertIsNone(self.arm.set_ctrl_mode("Gravity"))
        self.assertTrue(self.arm.poll().enabled)
        self.assertTrue(all(row["measured"] == 11 for row in self.arm.poll().mode_results.values()))
        self.assertIsNone(self.arm.set_ctrl_mode("Gra+Fri"))
        self.assertIsNone(self.arm.set_ctrl_mode("Position"))
        self.assertTrue(self.arm.poll().enabled)
        self.assertIsNone(self.arm.set_ctrl_mode("Impedance"))
        self.bus.publish(3, mode=10)
        self.arm._torque.thread.join(1)
        self.assertFalse(self.arm._torque.thread.is_alive())
        self.arm.servo(0.01)
        snap = self.arm.poll()
        self.assertFalse(snap.enabled)
        self.assertIn("M3", snap.writer_error)
        self.assertFalse(any(w[0] == "reset" for w in self.bus.writes))

    def test_revoke_at_commit_boundary_rejects_old_frame(self):
        self.enable()
        waiting = threading.Event()
        release = threading.Event()
        def before_write():
            waiting.set()
            if not release.wait(2):
                raise TimeoutError("测试未释放")
        self.bus.servo_hook = before_write
        self.bus.writes.clear()
        thread = threading.Thread(target=self.arm.servo, args=(0.01,))
        thread.start()
        try:
            self.assertTrue(waiting.wait(1))
            self.arm.emergency_stop()
            self.assertIsNotNone(self.arm.resume_motion())
        finally:
            release.set()
            thread.join(2)
        self.assertFalse(thread.is_alive())
        self.assertTrue(self.bus.writes)
        self.assertTrue(all(w[0] == "mode" and w[2] == 15 for w in self.bus.writes))
        self.assertIsNone(self.arm.resume_motion())

    def test_native_lag_refuses_the_offending_frame(self):
        self.enable()
        prior = len(self.bus.writes)
        self.bus.publish(1, position=.05)
        self.arm.servo(0.01)
        self.assertEqual(len(self.bus.writes), prior)
        self.assertIn("跟随误差", self.arm.poll().writer_error)

    def test_close_revokes_and_releases_without_mode_changes(self):
        self.enable()
        self.bus.writes.clear()
        self.arm.stop()
        self.assertFalse(self.bus.online)
        self.assertFalse(self.bus.async_rx)
        self.assertFalse(self.bus.polled)
        self.assertFalse(self.bus.writes)

    def test_native_and_station_configuration_same_units_and_unicode(self):
        with tempfile.TemporaryDirectory() as folder:
            for unit, factor in (("degrees", 1), ("radians", math.pi/180), ("turns", 1/360)):
                path = Path(folder)/("机械臂_" + unit)/"同名.cfg"
                path.parent.mkdir()
                path.write_text(f"motor_ids=1,2,3,4,5,6,7\npos_unit={unit}\n"
                                + "".join(f"limits.{i}=0, {i * factor:.15f}\n" for i in range(1, 8))
                                + "gripper_max_torque_raw=123\n", encoding="utf-8-sig")
                cfg = self.native.load(str(path))
                joints, grip = load_cfg_limits(path)
                for mid, limits in enumerate(joints + [grip], 1):
                    self.assertAlmostEqual(limits[1], mid)
                    self.assertAlmostEqual(cfg.limits[mid][1] * 360, limits[1])
                self.assertEqual(cfg.gripper_max_torque_raw, load_gripper_effort(path))

    def test_misspelt_limit_or_unit_is_not_a_default(self):
        base = self.cfg.read_text(encoding="utf-8")
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "误写.cfg"
            for key in ("gripper_max_torque_raw", "pos_unit", "max_torque_raw", "motor_type.7"):
                text = base.replace("\n" + key, "\n" + key + "_typo")
                self.assertNotEqual(text, base)
                path.write_text(text, encoding="utf-8")
                for label, parser, error in (("sdk", self.native.load, RuntimeError),
                                             ("station", load_gripper_effort, ValueError)):
                    with self.subTest(key=key, layer=label), self.assertRaises(error):
                        parser(str(path))
            self.pm.HightorqueSerial.assert_not_called()

    def test_missing_device_selection_does_not_pick_a_developer_port(self):
        base = self.cfg.read_text(encoding="utf-8")
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "未指定端口.cfg"
            path.write_text("\n".join(s for s in base.splitlines() if not s.startswith("port")), encoding="utf-8")
            with self.assertRaisesRegex(ValueError, "端口"):
                self.Controller(str(path), has_gripper=True, gripper_motor_id=7)
            self.pm.HightorqueSerial.assert_not_called()
            controller = self.Controller(str(path), has_gripper=True, gripper_motor_id=7, port="explicit")
            controller.close_connection()
            self.pm.HightorqueSerial.assert_called_once()

    def test_missing_gripper_cap_never_replaced_for_seven_motor_config(self):
        base = self.cfg.read_text(encoding="utf-8")
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "缺夹爪上限.cfg"
            path.write_text("\n".join(s for s in base.splitlines() if not s.startswith("gripper_max_torque_raw")),
                            encoding="utf-8")
            with self.assertRaisesRegex(RuntimeError, "gripper_max_torque_raw"):
                self.native.load(str(path))
            with self.assertRaisesRegex(ValueError, "gripper_max_torque_raw"):
                load_gripper_effort(path)
            self.pm.HightorqueSerial.assert_not_called()

    def test_invalid_configuration_fails_before_serial(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder)/"坏配置.cfg"
            for item in ("control_rate_hz=nan", "motor_ids=1,2,3,3", "motor_ids=1,2,",
                         "motor_ids=1,broken", "limits.2=1,2,3", "limits.2=3,1",
                         "use_async_rx=maybe", "gripper_max_torque_raw=100x",
                         "limits.1=0,1\nlimits.01=1,2", "max_torque_raw=-1"):
                with self.subTest(item=item):
                    path.write_text(("" if item.startswith("motor_ids") else "motor_ids=1,2,3\n") + item,
                                    encoding="utf-8")
                    with self.assertRaises(RuntimeError):
                        self.native.load(str(path))
            text = self.cfg.read_text(encoding="utf-8")
            path.write_text(text.replace("M6036_02", "unknown"), encoding="utf-8")
            with self.assertRaisesRegex(ValueError, "型号"):
                self.Controller(str(path), has_gripper=True, gripper_motor_id=7)
            self.pm.HightorqueSerial.assert_not_called()


if __name__ == "__main__":
    unittest.main()
