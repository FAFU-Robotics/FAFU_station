"""撤销、制动、资源释放和失败传播。只使用内存控制器。"""
import threading
import unittest
from unittest.mock import PropertyMock, patch

from robot_station.adapters.fafu_arm import FafuArm
from robot_station.adapters.fafu_sim import FakeFafuController
from robot_station.control_session import Revoked, WriteAccess


class BlockingServo(FakeFafuController):
    def servo_j(self, goal):
        self.started.set()
        if not self.go.wait(2):
            raise TimeoutError("测试未释放伺服")
        return super().servo_j(goal)


class ControlSessionTests(unittest.TestCase):
    def arm(self, cls=FakeFafuController, power=True):
        arm = FafuArm(allow_motion=True, controller_cls=cls)
        arm.start()
        self.addCleanup(arm.stop)
        if power:
            self.assertIsNone(arm.set_powered(True))
        return arm

    def test_blocked_servo_cannot_commit_after_latch(self):
        arm = self.arm(BlockingServo)
        device = arm._robot
        device.started, device.go = threading.Event(), threading.Event()
        before = list(device.q_rad)
        self.assertIsNone(arm.apply_targets([14, 40, 40, 0, 0, 0], 20, stream=True))
        self.assertIsNone(arm.set_gripper_open(False))
        worker = threading.Thread(target=arm.servo, args=(.01,))
        worker.start()
        try:
            self.assertTrue(device.started.wait(1))
            arm.emergency_stop()
            self.assertTrue(arm.poll().brake_confirmed)
            self.assertTrue(worker.is_alive())
            self.assertIsNotNone(arm.resume_motion())
        finally:
            device.go.set()
            worker.join(1)
        self.assertFalse(worker.is_alive())
        self.assertEqual(device.q_rad, before)
        self.assertNotIn("close_gripper", device.calls)
        self.assertIsNone(arm.resume_motion())
        self.assertFalse(device.is_enabled)
        self.assertFalse(arm._servo_intent)
        self.assertIsNotNone(arm.apply_targets([0]*6, 20))
        self.assertIsNone(arm.set_powered(True))
        arm.servo(.01)
        self.assertEqual(device.q_rad, before)
        self.assertEqual(arm._joint_serial, 0)

    def test_latched_cancel_during_slow_enable(self):
        arm = self.arm(power=False)
        device = arm._robot
        started, go = threading.Event(), threading.Event()
        enable = device.enable
        results = []

        def slow(**kw):
            started.set()
            go.wait(2)
            return enable(**kw)

        with patch.object(device, "enable", side_effect=slow):
            worker = threading.Thread(target=lambda: results.append(arm.set_powered(True)))
            worker.start()
            try:
                self.assertTrue(started.wait(1))
                arm.emergency_stop()
                self.assertIsNotNone(arm.resume_motion())
            finally:
                go.set()
                worker.join(1)
        self.assertTrue(results[0])
        self.assertTrue(arm._brake_latched)
        self.assertFalse(device.is_enabled)
        self.assertFalse(arm._user_enabled)
        self.assertTrue(arm.poll().brake_confirmed)

    def test_explicit_repeat_handles_failed_and_missing_axes(self):
        arm = self.arm()
        device = arm._robot
        states = device.get_motor_states

        def partial(**kw):
            data = states(**kw)
            if device._braked:
                data[2].mode = 10
                data.pop(7)
            return data

        with patch.object(device, "get_motor_states", side_effect=partial):
            arm.emergency_stop()
            view = arm.poll()
            self.assertFalse(view.brake_confirmed)
            self.assertEqual(view.mode_results[1]["status"], "confirmed")
            self.assertEqual(view.mode_results[2]["status"], "failed")
            self.assertEqual(view.mode_results[7]["status"], "unknown")
            self.assertIsNotNone(arm.resume_motion())
            for _ in range(10):
                arm.servo(.01)
            self.assertEqual(device.calls.count("brake"), 1)
        arm.emergency_stop()
        self.assertTrue(arm.poll().brake_confirmed)
        self.assertEqual(device.calls.count("brake"), 2)
        self.assertIsNone(arm.resume_motion())
        self.assertFalse(device.is_enabled)

    def test_repeated_readback_cannot_upgrade_an_unchanged_sample(self):
        arm = self.arm()
        device = arm._robot
        device.brake()
        before = device.get_motor_states()
        with patch.object(device, "get_motor_states", return_value=before):
            arm.emergency_stop()
            self.assertFalse(arm._brake_applied)
            self.assertTrue(all(r["status"] == "unknown" for r in arm._mode_results.values()))
        arm.emergency_stop()
        self.assertTrue(arm._brake_applied)

    def test_brake_not_reported_on_exception_or_false(self):
        for result in (False, RuntimeError("模拟制动写失败")):
            arm = self.arm()
            with patch.object(arm._robot, "brake", side_effect=[result]):
                arm.emergency_stop()
                self.assertFalse(arm.poll().brake_confirmed)
                self.assertIsNotNone(arm.resume_motion())
                self.assertEqual(len(arm._mode_results), 7)
                self.assertTrue(all(r["status"] == "failed" for r in arm._mode_results.values()))

    def test_new_latch_during_resume_readback_wins(self):
        arm = self.arm()
        arm.emergency_stop()
        started, go = threading.Event(), threading.Event()
        original = arm._verify_brakes
        results = []

        def slow(device, *, retry):
            if not retry:
                started.set()
                go.wait(2)
            return original(device, retry=retry)

        with patch.object(arm, "_verify_brakes", side_effect=slow):
            worker = threading.Thread(target=lambda: results.append(arm.resume_motion()))
            worker.start()
            try:
                self.assertTrue(started.wait(1))
                arm.emergency_stop(background=True)
            finally:
                go.set()
                worker.join(1)
                arm._thread_exited(arm._brake_th, 1)
        self.assertTrue(results[0])
        self.assertTrue(arm._brake_latched)
        self.assertFalse(arm._robot.is_enabled)
        self.assertFalse(arm._servo_intent)

    def test_new_device_cannot_inherit_ticket_or_bind_before_attach(self):
        from types import SimpleNamespace
        access = WriteAccess()
        device = object()
        for unknown in (None, device):
            with self.assertRaises(Revoked):
                access.issue(unknown)
        for version in (1, 2, 3., "3", True):
            with self.subTest(version=version), self.assertRaisesRegex(RuntimeError, "反馈接口"):
                access.attach(SimpleNamespace(feedback_api=version))
        broken = SimpleNamespace(feedback_api=3, _ht=SimpleNamespace(write_epoch=lambda: 1/0))
        with self.assertRaises(ZeroDivisionError):
            access.attach(broken)
        access.attach(device)
        with self.assertRaises(Revoked):
            access.issue(object())
        self.assertIs(access.issue(device).device, device)

    def test_c14_slow_drag_cannot_teleport_after_estop(self):
        arm = self.arm()
        robot = arm._robot
        self.assertIsNone(arm.set_ctrl_mode("Gravity"))
        before = robot.get_joint_values()
        entered, go, result = threading.Event(), threading.Event(), []
        teleport = robot.teleport

        def slow(*args, **kwargs):
            entered.set()
            if not go.wait(2):
                raise TimeoutError()
            return teleport(*args, **kwargs)

        with patch.object(robot, "teleport", side_effect=slow):
            thread = threading.Thread(target=lambda: result.append(arm.teach_pose([8,40,40,0,0,0])))
            thread.start()
            try:
                self.assertTrue(entered.wait(1))
                arm.emergency_stop()
            finally:
                go.set()
                thread.join(1)
        self.assertFalse(thread.is_alive())
        self.assertTrue(result[0])
        self.assertEqual(before, robot.get_joint_values())
        self.assertTrue(arm._brake_latched)
        self.assertFalse(arm._servo_intent)

    def test_ticket_never_reenters_new_session(self):
        access = WriteAccess()
        device = object()
        access.attach(device)
        old = access.issue(device)
        epoch = access.latch()
        access.resume(epoch)
        with self.assertRaises(Revoked):
            access.check(device, old)
        ticket = access.issue(device)
        access.retire()
        access.detach()
        access.attach(device)
        with self.assertRaises(Revoked):
            access.check(device, ticket)

    def test_start_requires_the_active_session_before_the_first_frame(self):
        arm = self.arm()
        robot = arm._robot
        self.assertIsNone(arm.apply_targets([12, 40, 40, 0, 0, 0], 20, stream=True))
        self.assertIsNone(arm.set_gripper_open(False))
        with patch.object(robot, "servo_start", return_value=True):
            arm.servo(.01)
        self.assertNotIn("servo_j", robot.calls)
        self.assertNotIn("close_gripper", robot.calls)
        self.assertIn("伺服", arm.poll().writer_error)

    def test_end_requires_idle_before_another_mode_takes_over(self):
        arm = self.arm()
        self.assertIsNone(arm.apply_targets([12, 40, 40, 0, 0, 0], 20, stream=True))
        arm.servo(.01)
        self.assertTrue(arm._robot.is_servoing)
        with patch.object(arm._robot, "servo_end", return_value=True):
            self.assertFalse(arm._end_servo())
            self.assertFalse(arm._servo_writer_idle())
            self.assertIn("伺服", arm.poll().writer_error)

    def test_unknown_gravity_owner_refuses_motion_and_cannot_look_enabled(self):
        arm = self.arm()
        for response in [dict(side_effect=OSError("lost")), dict(return_value=None),
                         dict(return_value=0), dict(return_value=True)]:
            with self.subTest(response=response), patch.object(
                FakeFafuController, "is_gravity_compensating", PropertyMock(**response), create=True
            ):
                self.assertIsNotNone(arm.apply_targets([12, 40, 40, 0, 0, 0], 20, stream=True))
                self.assertIsNotNone(arm.set_gripper_open(False))
                self.assertIsNotNone(arm.set_ctrl_mode("Gravity"))
                self.assertFalse(arm.poll().command_enabled)
                self.assertTrue(arm.poll().writer_error)
                self.assertNotIn("servo_start", arm._robot.calls)

    def test_unreadable_servo_owner_is_not_idle_or_a_new_control_session(self):
        arm = self.arm(power=False)
        for value in (None, 0, True):
            with self.subTest(value=value), patch.object(
                FakeFafuController, "is_servoing", PropertyMock(return_value=value), create=True
            ):
                self.assertFalse(arm._servo_writer_idle())
                self.assertIsNotNone(arm.set_powered(True))
                self.assertNotIn("enable", arm._robot.calls)
        with patch.object(FakeFafuController, "is_servoing",
                          PropertyMock(side_effect=OSError("lost")), create=True):
            self.assertFalse(arm._servo_writer_idle())
            self.assertIsNotNone(arm.set_powered(True))
            self.assertFalse(arm.poll().command_enabled)

    def test_mode_change_excludes_other_direct_commands_until_handoff(self):
        arm = self.arm()
        entered, go = threading.Event(), threading.Event()
        end = arm._end_stream
        nested, results = [], []

        def yield_position(timeout):
            nested.append(arm.set_gripper_open(False))
            entered.set()
            if not go.wait(2):
                raise TimeoutError
            return end(timeout)

        with patch.object(arm, "_end_stream", side_effect=yield_position):
            worker = threading.Thread(target=lambda: results.append(arm.set_ctrl_mode("Gravity")))
            worker.start()
            try:
                self.assertTrue(entered.wait(1))
                attempts = [arm.set_gripper_deg(55), arm.home(20), arm.apply_targets([0.]*6, 20),
                            arm.run_mapped_script("gripper.py")]
            finally:
                go.set()
                worker.join(1)
        self.assertFalse(worker.is_alive())
        self.assertTrue(all(nested + attempts), (nested, attempts))
        self.assertEqual(results, [None])
        snap = arm.poll()
        self.assertEqual(snap.ctrl_mode, "Gravity")
        self.assertFalse(snap.gripper_action or snap.joint_action or snap.motion_target)
        self.assertIsNone(arm.set_ctrl_mode("Position"))
        self.assertIsNone(arm.set_gripper_open(False))

    def test_mapped_estop_bypasses_ordinary_adapter_operations(self):
        arm = self.arm()
        with arm._access.command(model_update=True):
            self.assertIsNone(arm.run_mapped_script("06_emergency_stop.py"))
        self.assertTrue(arm.poll().brake_confirmed)
        self.assertIsNotNone(arm.run_mapped_script("home.py"))

    def test_position_handoff_reports_the_missing_hold(self):
        arm = self.arm()
        self.assertIsNone(arm.set_ctrl_mode("Gravity"))
        restore = arm._leave_mit_for_position

        def lose_authority():
            error = restore()
            arm._writer_err = "已丢失位置写入权限"
            return error

        with patch.object(arm, "_leave_mit_for_position", side_effect=lose_authority):
            error = arm.set_ctrl_mode("Position")
        self.assertIn("丢失位置写入权限", error or "")
        self.assertFalse(arm.poll().command_enabled)
        self.assertEqual(arm.poll().ctrl_mode, "Gravity")

    def test_rejected_position_drops_grip_and_does_not_retry(self):
        for result in (False, None, RuntimeError("内存总线拒绝")):
            arm = self.arm()
            device = arm._robot
            self.assertIsNone(arm.apply_targets([12, 40, 40, 0, 0, 0], 20, stream=True))
            self.assertIsNone(arm.set_gripper_open(False))
            with patch.object(device, "servo_j", side_effect=[result]) as send:
                for _ in range(8):
                    arm.servo(.01)
                send.assert_called_once()
            self.assertTrue(arm.poll().writer_error)
            self.assertEqual(arm.poll().gripper_action["status"], "cancelled")
            self.assertNotIn("close_gripper", device.calls)
            self.assertFalse(arm._servo_intent)

    def test_failed_gripper_cannot_be_cleared_by_next_servo(self):
        arm = self.arm()
        self.assertIsNone(arm.set_gripper_open(False))
        with patch.object(arm._robot, "close_gripper", return_value=False):
            arm.servo(.01)
        reason = arm.poll().writer_error
        self.assertIn("M7", reason)
        self.assertEqual(arm.poll().gripper_action["status"], "failed")
        arm.servo(.01)
        self.assertEqual(arm.poll().writer_error, reason)
        self.assertIsNotNone(arm.home(10))

    def test_pending_grip_cannot_be_relabelled_during_driver_call(self):
        arm = self.arm()
        device = arm._robot
        self.assertIsNone(arm.set_gripper_open(False, 130))
        first = arm.gripper_receipt()["grip_id"]
        close = device.close_gripper
        errors = []

        def delayed(**kw):
            errors.append(arm.set_gripper_open(True, 160))
            errors.append(arm.set_gripper_deg(48, 170))
            return close(**kw)

        with patch.object(device, "close_gripper", side_effect=delayed):
            arm.servo(.01)
        snap = arm.poll()
        self.assertEqual(len(errors), 2)
        self.assertTrue(all(errors), errors)
        self.assertEqual(snap.gripper_action["id"], first)
        self.assertEqual(snap.gripper_action["kind"], "close")
        self.assertEqual(snap.gripper_action["status"], "sent")
        self.assertEqual(device.last_gripper_effort, 130)
        self.assertEqual(snap.gripper_effort, 130)
        self.assertIsNone(arm.set_gripper_open(True))
        arm.servo(.01)
        next_action = arm.poll().gripper_action
        self.assertEqual(next_action["kind"], "open")
        self.assertEqual(next_action["id"], first + 1)
        self.assertEqual(device.last_gripper_effort, 130)

    def test_inflight_write_cannot_undo_interrupt_when_driver_returns(self):
        arm = self.arm()
        device = arm._robot
        close = device.close_gripper
        reasons = []

        def delayed(**kw):
            reasons.append(arm.interrupt())
            return close(**kw)

        initial = device.gripper_deg
        self.assertIsNone(arm.set_gripper_open(False))
        with patch.object(device, "close_gripper", side_effect=delayed):
            arm.servo(.01)
        self.assertEqual(len(reasons), 1)
        self.assertIn("停止未确认", reasons[0] or "")
        for _ in range(4):
            arm.servo(.01)
        snap = arm.poll()
        self.assertEqual(snap.gripper_action["status"], "unknown")
        self.assertEqual(snap.interruption["status"], "unknown")
        self.assertEqual(snap.gripper_deg, initial)
        self.assertFalse(snap.command_enabled)
        self.assertIsNotNone(arm.set_gripper_open(True))

    def test_interrupt_in_gripper_preflight_drops_the_unsent_frame(self):
        arm = self.arm()
        device = arm._robot
        self.assertIsNone(arm.set_gripper_open(False))
        reasons = []

        def cancel_before_send(_):
            reasons.append(arm.interrupt())
            return None

        with patch.object(arm, "_gripper_offline_reason", side_effect=cancel_before_send):
            arm.servo(.01)
        self.assertEqual(reasons, [None])
        self.assertNotIn("close_gripper", device.calls)
        self.assertEqual(arm.poll().gripper_action["status"], "cancelled")

    def test_servo_has_one_writer_including_simulation_and_recording(self):
        arm = self.arm()
        device = arm._robot
        ready, go = threading.Event(), threading.Event()
        close = device.close_gripper

        def delayed(**kw):
            ready.set()
            if not go.wait(3):
                raise TimeoutError
            return close(**kw)

        self.assertIsNone(arm.set_gripper_open(False))
        with (patch.object(device, "close_gripper", side_effect=delayed),
              patch.object(device, "step", wraps=device.step) as step):
            worker = threading.Thread(target=arm.servo, args=(.01,))
            worker.start()
            try:
                self.assertTrue(ready.wait(1))
                arm.servo(.05)
                step.assert_not_called()
                self.assertTrue(arm.has_pending_motion())
            finally:
                go.set()
                worker.join(1)
            self.assertFalse(worker.is_alive())
            step.assert_called_once_with(.01)
            self.assertEqual(arm.poll().gripper_action["status"], "sent")

    def test_target_exists_at_zero_monotonic_origin(self):
        arm = self.arm()
        with patch("robot_station.adapters.fafu_arm.control_now", return_value=0.):
            self.assertIsNone(arm.set_gripper_open(False))
        snap = arm.poll()
        self.assertEqual(snap.gripper_action["requested_at"], 0.)
        self.assertEqual(snap.gripper_target_deg, snap.gripper_action["target_deg"])

    def test_reopen_cannot_inherit_activity_from_previous_device(self):
        arm = self.arm()
        self.assertIsNone(arm.home(20))
        self.assertIsNone(arm.set_gripper_open(False))
        arm.servo(.01)
        first = arm.poll().gripper_action
        self.assertEqual(first["status"], "sent")
        arm.stop()
        arm.start()
        view = arm.poll()
        self.assertFalse(view.gripper_action)
        self.assertFalse(view.joint_action)
        self.assertFalse(view.motion_target)
        self.assertFalse(arm.has_pending_motion())
        self.assertIsNone(view.gripper_target_deg)
        self.assertFalse(view.command_enabled)
        self.assertIsNone(arm.set_powered(True))
        self.assertIsNone(arm.interrupt())
        self.assertNotIn("cancel_gripper", arm._robot.calls)
        self.assertEqual(arm.poll().interruption.get("gripper"), "idle")

    def test_stop_on_writer_timeout_preserves_resource_and_allows_retry(self):
        for name in ("thread", "_rec_recovery", "_brake_th"):
            arm = self.arm()
            owner = arm._torque if name == "thread" else arm
            device = arm._robot
            worker = threading.Thread(target=lambda: None)
            setattr(owner, name, worker)
            with patch.object(worker, "is_alive", return_value=True), patch.object(worker, "join"):
                with self.assertRaises(RuntimeError):
                    arm.stop()
                self.assertIs(arm._robot, device)
                self.assertIs(getattr(owner, name), worker)
                self.assertFalse(device.closed)
                self.assertIsNotNone(arm.set_powered(True))
                arm.start()
                self.assertIs(arm._robot, device)
            arm.stop()
            self.assertTrue(device.closed)
            self.assertIsNone(arm._robot)

    def test_delayed_disconnect_worker_cannot_close_new_session(self):
        arm = self.arm()
        old = arm._robot
        with (patch.object(old, "sim_teach", False),
              patch("robot_station.adapters.fafu_arm._hardware_link_up", return_value=False),
              patch("robot_station.adapters.fafu_arm.threading.Thread") as task):
            self.assertFalse(arm.poll().online)
            release = task.call_args.kwargs["target"]
        arm.stop()
        arm.start()
        new = arm._robot
        self.assertTrue(old.closed)
        self.assertIsNot(new, old)
        release()
        self.assertIs(arm._robot, new)
        self.assertFalse(new.closed)
        self.assertTrue(arm.poll().online)

    def test_close_does_not_release_controller_while_poll_is_running(self):
        arm = self.arm()
        old = arm._robot
        read = old.get_motor_states
        ready, go = threading.Event(), threading.Event()
        reads = []
        result = []

        def slow(**kw):
            ready.set()
            if not go.wait(3):
                raise TimeoutError
            reads.append(old.closed)
            return read(**kw)

        def close():
            try:
                arm.stop()
            except RuntimeError as exc:
                result.append(str(exc))

        with patch.object(old, "get_motor_states", side_effect=slow):
            reader = threading.Thread(target=lambda: result.append(arm.poll()))
            reader.start()
            closer = threading.Thread(target=close)
            try:
                self.assertTrue(ready.wait(1))
                closer.start()
                closer.join(.1)
                self.assertFalse(old.closed)
                self.assertFalse(arm.poll().online)
            finally:
                go.set()
                reader.join(1)
                if closer.ident:
                    closer.join(1)
        self.assertFalse(reader.is_alive() or closer.is_alive())
        self.assertEqual(reads, [False])
        views = [snap for snap in result if not isinstance(snap, str)]
        self.assertEqual(len(views), 1)
        self.assertFalse(views[0].command_enabled)
        self.assertFalse(views[0].online)
        arm.stop()
        self.assertTrue(old.closed)

    def test_partial_send_after_cancel_cannot_move_the_simulator(self):
        for result in (False, OSError("应答丢失")):
            with self.subTest(result=result):
                arm = self.arm()
                device = arm._robot
                close = device.close_gripper
                initial = device.gripper_deg

                def partial(**kw):
                    arm.interrupt()
                    close(**kw)
                    if isinstance(result, Exception):
                        raise result
                    return result

                self.assertIsNone(arm.set_gripper_open(False))
                with patch.object(device, "close_gripper", side_effect=partial):
                    arm.servo(.01)
                for _ in range(3):
                    arm.servo(.01)
                view = arm.poll()
                self.assertEqual(view.gripper_deg, initial)
                self.assertEqual(view.gripper_action["status"], "unknown")
                self.assertEqual(view.interruption["status"], "unknown")

    def test_close_failure_does_not_release_or_fall_back(self):
        arm = self.arm()
        device = arm._robot
        with patch.object(device, "close_connection", side_effect=TypeError("关闭失败")) as close:
            with self.assertRaisesRegex(TypeError, "关闭失败"):
                arm.stop()
            close.assert_called_once()
            self.assertIs(arm._robot, device)
            self.assertIsNotNone(arm.home(10))
        arm.stop()
        self.assertTrue(device.closed)

    def test_final_gravity_boundary_blocks_bad_axis_after_computation(self):
        for name, value in (("age", 1500.), ("fault", 38), ("valid_mask", 27),
                            ("velocity", 4.01 / 6.2831853), ("online", False)):
            for mode in ("Gravity", "Impedance"):
                with self.subTest(field=name, mode=mode):
                    arm = self.arm()
                    device = arm._robot
                    device.sim_teach = False
                    read = device.get_motor_states
                    changed = threading.Event()

                    def states(**kwargs):
                        rows = read(**kwargs)
                        if changed.is_set():
                            setattr(rows[2], name, value)
                        return rows

                    def compute(q, v, **kwargs):
                        changed.set()
                        return [1.] * 6

                    with (patch.object(device, "get_motor_states", side_effect=states),
                          patch.object(device, "compute_compensation_torque", side_effect=compute)):
                        self.assertIsNotNone(arm.set_ctrl_mode(mode))
                        self.assertTrue(changed.is_set())
                        self.assertTrue(arm._writer_err)
                        self.assertNotIn("apply_compensation_torque", device.calls)
                        self.assertNotIn("hold_position", device.calls)
                        self.assertEqual(device.calls.count("enable"), 1)

    def test_invalid_torque_and_failed_send_are_not_retried(self):
        for values in ([1.] * 5, [0.]*5 + [float("nan")], [float("inf")]*6):
            arm = self.arm()
            device = arm._robot
            device.sim_teach = False
            with patch.object(device, "compute_compensation_torque", return_value=values):
                self.assertIsNotNone(arm.set_ctrl_mode("Gra+Fri"))
                self.assertNotIn("apply_compensation_torque", device.calls)
        for value in (False, TypeError("计算后拒绝写入")):
            arm = self.arm()
            device = arm._robot
            device.sim_teach = False
            with patch.object(device, "apply_compensation_torque", side_effect=[value]) as send:
                self.assertIsNotNone(arm.set_ctrl_mode("Gravity"))
                send.assert_called_once()

    def test_estop_during_gravity_compute_stops_before_write_and_restart(self):
        arm = self.arm()
        device = arm._robot
        device.sim_teach = False
        started, go = threading.Event(), threading.Event()

        def compute(q, v, **kwargs):
            started.set()
            go.wait(2)
            return [1.] * 6

        status = []
        with patch.object(device, "compute_compensation_torque", side_effect=compute):
            worker = threading.Thread(target=lambda: status.append(arm.set_ctrl_mode("Gravity")))
            worker.start()
            try:
                self.assertTrue(started.wait(1))
                arm.emergency_stop()
                self.assertTrue(arm.poll().brake_confirmed)
            finally:
                go.set()
                worker.join(1)
            self.assertIsNone(arm.resume_motion())
        self.assertTrue(status[0])
        self.assertFalse(device.is_enabled)
        self.assertNotIn("apply_compensation_torque", device.calls)
        self.assertNotIn("hold_position", device.calls)
