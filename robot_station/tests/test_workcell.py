"""C01–C16 作业联动。使用站控真实执行入口和可控反馈的内存设备。"""
from __future__ import annotations

import math
from dataclasses import replace
import threading
from unittest.mock import patch

from robot_station.programs import WorkbenchStore, format_script, parse_script
from tests.control_fixture import ProgramFixture


class WorkcellTests(ProgramFixture):
    def events(self):
        return list(self.core._trace.queue.queue)

    def test_c01_five_steps_flat_channels_no_extra_grip_command(self):
        self.path("out", grip=[0, 0])
        self.path("back", start=5, end=0, grip=[75, 75])
        job = self.program('replay("out.jsonl")\ngripper_open()\nsleep(0.5)\ngripper_close()\nreplay("back.jsonl")')
        self.until(lambda: not job.active, 800)
        self.assertEqual(job.status, "completed", job.error)
        self.assertEqual(job.completed, 5)
        self.assertEqual([g[1] for g in self.grips], [75, 8])
        events = [row for row in self.events() if row["event"] in ("dispatch", "verified")]
        self.assertEqual(len(events), 10)
        self.assertEqual(events[7]["result"], "closed_endpoint")
        self.assertEqual(events[7]["gripper"]["actual_deg"], 8)
        self.assertLess(events[7]["t"], events[8]["t"])
        self.assertEqual(events[8]["receipt"]["file"], "back.jsonl")
        self.assertAlmostEqual(self.fake.gripper_deg, 8)
        self.assertAlmostEqual(self.fake.q_rad[0], 0)

    def test_two_identical_grips_need_two_fresh_action_ids(self):
        job = self.program("gripper_close()\ngripper_close()")
        self.until(lambda: not job.active)
        self.assertEqual(job.status, "completed", job.error)
        commands = [row["receipt"]["grip_id"] for row in self.events() if row["event"] == "dispatch"]
        self.assertEqual(len(commands), 2)
        self.assertNotEqual(commands[0], commands[1])
        self.assertEqual([g[1] for g in self.grips], [8., 8.])

    def test_missing_close_cannot_borrow_previous_identical_close_to_lift(self):
        job = self.program("gripper_close()\ngripper_close()\nmovej([5,0,0,0,0,0])")
        submit = self.arm.set_gripper_open
        with patch.object(self.arm, "set_gripper_open",
                          side_effect=lambda *a, **kw: None if self.grips else submit(*a, **kw)):
            self.until(lambda: not job.active)
        self.assertEqual(job.status, "error", (job.completed, self.grips))
        self.assertIn("夹爪动作编号", job.error)
        self.assertEqual(len(self.grips), 1)
        self.assertEqual(job.completed, 1)
        self.assertFalse(any(row[1][0] > 0. for row in self.sent))

    def test_missing_move_cannot_borrow_previous_endpoint_to_release(self):
        job = self.program("movej([3,0,0,0,0,0])\nmovej([3,0,0,0,0,0])\ngripper_open()")
        submit = self.arm.run_path
        with patch.object(self.arm, "run_path",
                          side_effect=lambda *a, **kw: None if self.sent else submit(*a, **kw)):
            self.until(lambda: not job.active)
        self.assertEqual(job.status, "error", (job.completed, self.grips))
        self.assertIn("关节动作编号", job.error)
        self.assertEqual(job.completed, 1)
        self.assertFalse(self.grips)

    def test_runner_rejects_recycled_grip_receipt_from_dispatch(self):
        job = self.program("gripper_close()\ngripper_close()\nmovej([5,0,0,0,0,0])")
        self.until(lambda: job.completed == 1)
        old = self.arm.gripper_receipt()
        with patch.object(self.core, "_dispatch_program_node", return_value=old):
            self.pump(3)
        self.assertEqual(job.status, "error", (job.completed, job.error))
        self.assertEqual(job.completed, 1)
        self.assertIn("夹爪动作编号", job.error)
        self.assertEqual(len(self.grips), 1)

    def test_runner_rejects_wrong_open_receipt_before_write(self):
        job = self.program("gripper_close()\nmovej([5,0,0,0,0,0])")
        submit = self.arm.set_gripper_open
        with patch.object(self.arm, "set_gripper_open", side_effect=lambda *a, **kw: submit(True, **kw)):
            self.pump(10)
        self.assertFalse(self.grips)
        self.assertEqual(job.status, "error", job.error)
        self.assertIn("夹爪", job.error)

    def test_runner_rejects_wrong_joint_goal_before_write(self):
        job = self.program("movej([3,0,0,0,0,0])\ngripper_open()")
        submit = self.arm.run_path
        with patch.object(self.arm, "run_path", side_effect=lambda q, speed: submit([[-3,0,0,0,0,0]], speed)):
            self.pump(10)
        self.assertFalse(any(abs(row[1][0]) > 1e-9 for row in self.sent), self.sent)
        self.assertEqual(job.status, "error", job.error)
        self.assertIn("关节", job.error)
        self.assertFalse(self.grips)

    def test_resume_receipt_failure_after_submission_cannot_move_a_paused_job(self):
        job = self.program("movej([20,0,0,0,0,0],speed=10)\ngripper_open()")
        self.pump(20)
        self.pause(job)
        stopped = job.checkpoint["stopped_deg"][0]
        before = len(self.sent)
        with patch.object(self.arm, "joint_receipt", side_effect=ValueError("本次恢复未获动作编号")):
            reply = self.command("resume")
        self.assertFalse(reply["ok"])
        self.assertIn("本次恢复", reply["error"])
        self.pump(20)
        travelled = max([abs(row[1][0]-stopped) for row in self.sent[before:]] or [0.])
        self.assertLess(travelled, 1e-8, (job.status, stopped, self.sent[-1]))
        self.assertEqual(job.status, "error")
        self.assertFalse(self.grips)

    def test_reused_numeric_zero_request_id_never_restarts_a_program(self):
        job = self.program("sleep(0.01)", request_id=0)
        self.until(lambda: not job.active)
        self.assertEqual(job.status, "completed")
        reply = self.command("run", request_id=0, nodes=parse_script("gripper_close()"))
        self.assertFalse(reply["ok"])
        self.assertIn("重复", reply["error"])
        self.assertIs(self.core.program, job)
        self.assertFalse(self.grips)

    def test_any_axis_source_change_invalidates_pending_dispatch(self):
        job = self.program("sleep(0.02)\ngripper_close()")
        original = self.arm.poll
        def poll():
            snap = original()
            snap.samples[3] = replace(snap.samples[3], source="different/controller")
            return snap
        with patch.object(self.arm, "poll", side_effect=poll):
            self.pump(8)
        self.assertEqual(job.status, "error")
        self.assertFalse(self.grips)
        self.assertIn("变化", job.error)

    def test_lost_authorization_on_one_tick_cancels_queued_m7(self):
        job = self.program("gripper_close()\nmovej([10,0,0,0,0,0])")
        self.until(lambda: self.arm.poll().gripper_action.get("status") == "queued")
        before = self.arm.poll()
        before.command_enabled = False
        original = self.arm.poll
        with patch.object(self.arm, "poll", side_effect=[before, original(), original(), original()]):
            self.pump(1)
        self.pump(3)
        self.assertEqual(job.status, "error")
        self.assertFalse(self.grips)
        self.assertEqual(self.arm.poll().gripper_action["status"], "cancelled")
        self.assertFalse(self.arm.poll().command_enabled)

    def test_source_change_during_motion_cannot_target_the_replacement_device(self):
        job = self.program("movej([10,0,0,0,0,0])\ngripper_close()")
        self.until(lambda: len(self.sent) >= 3)
        sent = list(self.sent)
        original = self.arm.poll

        def replaced():
            snap = original()
            snap.samples[1] = replace(snap.samples[1], source="another/arm")
            return snap

        with patch.object(self.arm, "poll", side_effect=replaced):
            self.pump(1)
        self.pump(3)
        self.assertEqual(job.status, "error")
        self.assertEqual(len(self.sent), len(sent))
        self.assertFalse(self.grips)
        self.assertFalse(self.arm.poll().command_enabled)

    def lost_operator_while_closing(self, *, timeout):
        job = self.program("gripper_close()\nmovej([10,0,0,0,0,0])")
        self.until(lambda: self.arm.poll().gripper_action.get("status") == "sent")
        with patch.object(self.fake, "cancel_gripper", return_value=False):
            if timeout:
                self.core._program_session.touched_at = self.clock.t - 4
                self.core._step(self.clock.t, .01)
            else:
                self.core.drop_client("operator")
        self.assertEqual(job.status, "error")
        self.assertEqual(len(self.grips), 1)
        self.assertFalse(self.sent)
        self.assertIn("停止未确认", job.error)
        terminal = [e for e in self.events() if e["event"] == "error"]
        self.assertEqual(len(terminal), 1)
        self.assertEqual(terminal[0]["interruption"]["status"], "unknown")
        self.assertEqual(terminal[0]["gripper"]["cancel_status"], "unknown")
        self.assertEqual(terminal[0]["reason"], job.error)

    def moving_then_stop(self, fault, *, repeat=False, action="stop"):
        job = self.program("movej([20,0,0,0,0,0],speed=10)\ngripper_open()")
        self.pump(15)
        if repeat:
            self.pause(job)
            self.accepted("resume")
            self.pump(15)
        before = len(self.sent)
        with fault:
            reply = self.command(action)
        self.pump(25)
        moved = self.sent[before:]
        self.assertFalse(moved, (reply, job.status, moved[-1:]))
        self.assertFalse(reply["ok"], reply)
        self.assertEqual(job.status, "error")
        self.assertFalse(self.grips)
        self.assertFalse(self.arm.poll().command_enabled)
        return job

    def test_silent_stop_cannot_reuse_the_confirmed_pause(self):
        job = self.moving_then_stop(patch.object(self.arm, "interrupt", return_value=None), repeat=True)
        self.assertIn("停止未确认", job.error)
        self.assertEqual(self.arm.poll().interruption.get("status"), "unknown")

    def test_interrupt_exception_does_not_leave_a_moving_program(self):
        job = self.moving_then_stop(patch.object(self.arm, "interrupt", side_effect=OSError("取消通道故障")),
                                    action="pause")
        self.assertIn("取消通道故障", job.error)
        self.assertEqual(self.arm.poll().interruption.get("status"), "unknown")

    def test_stop_snapshot_failure_revokes_motion(self):
        self.moving_then_stop(patch.object(self.arm, "poll", side_effect=OSError("取停止快照失败")))
        self.assertFalse(self.core.gate.motion_allowed())

    def test_repeated_pause_then_immediate_stop_never_resumes_replay(self):
        self.path("pause")
        job = self.program('replay("pause.jsonl")\ngripper_open()')
        self.until(lambda: job.phase == "playing")
        self.accepted("pause")
        self.accepted("stop")
        self.until(lambda: not job.active)
        self.assertEqual(job.status, "stopped", job.error)
        self.assertFalse(self.arm.poll().replay_active)
        self.assertFalse(self.grips)
        self.assertFalse(self.command("resume")["ok"])

    def test_explicit_stop_trace_includes_failed_cancellation(self):
        job = self.program("gripper_close()")
        self.until(lambda: self.arm.poll().gripper_action.get("status") == "sent")
        with patch.object(self.fake, "cancel_gripper", return_value=False):
            self.assertFalse(self.command("stop")["ok"])
        self.assertIn("停止未确认", job.error)
        terminal = [e for e in self.events() if e["event"] == "error"]
        self.assertEqual(len(terminal), 1)
        self.assertEqual(terminal[0]["interruption"]["status"], "unknown")

    def test_owner_disconnect_trace_includes_failed_cancellation(self):
        self.lost_operator_while_closing(timeout=False)

    def test_program_timeout_trace_includes_failed_cancellation(self):
        self.lost_operator_while_closing(timeout=True)

    def setup_pick(self):
        WorkbenchStore().save_points([{"name": "放置", "q": [6, 0, 0, 0, 0, 0]}])
        self.path("lift", start=3, end=5, seconds=0.25, grip=[0, 0])
        return '''for _ in range(2):
    movej([2,0,0,0,0,0])
    gripper_open()
    if gripper_is_open():
        movej([3,0,0,0,0,0])
    gripper_close(effort=300, release_at="放置")
    replay("lift.jsonl")
    sleep(0.05)
    movej("放置")
    gripper_open()
    movej([0,0,0,0,0,0])'''

    def object_sensor(self):
        step = self.fake._step_gripper

        def simulate(dt):
            step(dt)
            touching = self.fake._grip_tgt_deg < 35 and self.fake.gripper_deg <= 35
            if touching:
                self.fake.gripper_deg = 35
            self.fake.gripper_torque_raw = -280 if touching else 0
            self.fake.grip_confirmed = touching

        self.fake._step_gripper = simulate

    def test_c02_w1_verified_pick_carry_release_and_repeat(self):
        script = self.setup_pick()
        self.object_sensor()
        self.assertEqual(parse_script(format_script(parse_script(script))), parse_script(script))
        job = self.program(script)
        self.until(lambda: not job.active, ticks=1200)
        self.assertEqual(job.status, "completed", job.error)
        self.assertEqual(job.completed, 18)
        self.assertEqual([g[1] for g in self.grips], [75, 8, 75]*2)
        events = [r for r in self.events() if r["event"] == "verified"]
        self.assertEqual(len({r["op"] for r in events}), 18)
        self.assertEqual([r["result"] for r in events].count("grasp_confirmed"), 2)
        self.assertIsNone(job.carry)
        self.assertAlmostEqual(self.fake.q_rad[0], 0)

    def test_c02_empty_close_blocks_lift(self):
        job = self.program(self.setup_pick())
        self.until(lambda: not job.active, 400)
        self.assertEqual(job.status, "error")
        self.assertIn("夹持确认", job.error)
        self.assertEqual(job.completed, 3)
        self.assertEqual(len(self.grips), 2)
        self.assertAlmostEqual(math.degrees(self.fake.q_rad[0]), 3)
        self.assertFalse(self.arm._replay_result)

    def test_c02_release_policy_checks_alternate_branch_before_motion(self):
        self.setup_pick()
        for tail in ['movej("放置")', 'gripper_open()', 'if gripper_is_closed():\n    movej("放置")\ngripper_open()']:
            self.assertIn("放置", self.refused_program('gripper_close(release_at="放置")\n'+tail))

    def test_c02_loss_of_holding_evidence_does_not_open_or_lift_further(self):
        self.object_sensor()
        job = self.program(self.setup_pick())
        self.until(lambda: job.carry and job.phase == "playing")
        self.fake.grip_confirmed = None
        before = list(self.fake.q_rad)
        self.pump(12)
        self.assertEqual(job.status, "error")
        self.assertIn("工件状态未知", job.error)
        self.assertEqual(len(self.grips), 2)
        self.assertEqual(self.fake.q_rad, before)
        self.assertEqual(job.snapshot()["holding"], "unknown")

    def test_c03_false_feedback_does_not_release_next_move(self):
        self.fake._step_gripper = lambda dt: None
        job = self.program("gripper_close()\nmovej([10,0,0,0,0,0])")
        self.pump(100)
        self.assertEqual(job.completed, 0)
        snap = self.core.snapshot()["arm"]
        self.assertEqual((snap["gripper_target_deg"], snap["gripper_deg"]), (8, 75))
        self.assertFalse(self.sent)
        self.clock.t += 16
        self.pump(1)
        self.assertEqual(job.status, "error")
        self.assertFalse(self.sent)

    def _loss_during_close(self, after_send):
        job = self.program("sleep(0.1)\ngripper_close()\nmovej([10,0,0,0,0,0])")
        self.until(lambda: job.completed == 1)
        if after_send:
            self.pump(3)
        self.fake._missing_motors = [7]
        self.pump(10)
        self.assertIn("M7", job.error)
        self.assertTrue(self.arm.poll().enabled)
        self.assertEqual(job.completed, 1)
        self.assertEqual(len(self.grips), int(after_send))
        self.assertEqual(self.fake.q_rad, [0]*6)
        self.fake._missing_motors = []
        self.pump(10)
        self.assertEqual(self.arm.poll().interruption["status"], "unknown")
        self.assertFalse(self.command("run", nodes=parse_script("gripper_open()"))["ok"])
        self.assertEqual(len(self.grips), int(after_send))

    def test_c05_lost_before_close(self):
        self._loss_during_close(False)

    def test_c05_lost_after_dispatch(self):
        self._loss_during_close(True)

    def test_c06_passive_channel_requires_no_gripper_active_channel_does(self):
        self.fake._missing_motors = [7]
        self.path("empty")
        self.path("flat", start=5, end=0, grip=[0, 0])
        self.path("active", grip=[75, 8])
        job = self.program('replay("empty.jsonl")\nreplay("flat.jsonl")')
        self.until(lambda: not job.active, 500)
        self.assertEqual(job.status, "completed", job.error)
        self.assertFalse(self.grips)
        before = len(self.sent)
        self.command("run", nodes=parse_script('movej([5,0,0,0,0,0])\nreplay("active.jsonl")'))
        self.core._prepare_th.join(2)
        self.assertEqual(self.core.program.status, "error")
        self.assertIn("M7", self.core.program.error)
        self.assertEqual(len(self.sent), before)

    def test_c06_active_m7_channel_end_verified_before_next_move(self):
        self.path("active", grip=[75, 8])
        job = self.program('replay("active.jsonl")\nmovej([8,0,0,0,0,0])')
        self.until(lambda: job.completed == 1)
        self.assertGreater(len(self.grips), 2)
        self.assertAlmostEqual(self.grips[0][1], 75)
        self.assertAlmostEqual(self.grips[-1][1], 8)
        self.assertEqual(self.fake.gripper_deg, 8)
        result = self.arm.poll().replay_result
        self.assertEqual(result["gripper_id"], result["verified_grip"])
        self.assertEqual(result["status"], "completed")
        self.assertAlmostEqual(math.degrees(self.fake.q_rad[0]), 5)
        self.until(lambda: not job.active)
        self.assertEqual(job.status, "completed", job.error)

    def test_c09_invalid_in_later_unselected_loop_branch_never_dispatches(self):
        program = parse_script("""movej([4,0,0,0,0,0])
for _ in range(3):
    if gripper_is_open():
        gripper_open()
    else:
        replay("broken.jsonl")""")
        bad = self.tmp/"broken.jsonl"
        good = self.path("start").read_text(encoding="utf-8").splitlines()
        for name, fragment in [("missing", None), ("syntax", "{"),
                               ("nan", "[NaN,0,0,0,0,0]"), ("infinity", "[1e999,0,0,0,0,0]"),
                               ("short", "[0,0,0,0,0]")]:
            with self.subTest(name=name):
                if fragment:
                    row = fragment if name == "syntax" else '{"t":0.5,"pos":'+fragment+'}'
                    bad.write_text("\n".join([*good[:-1], row])+"\n", encoding="utf-8")
                self.command("run", nodes=program)
                self.core._prepare_th.join(2)
                self.pump(10)
                self.assertEqual(self.core.program.status, "error")
                self.assertIn("broken.jsonl", self.core.program.error)
                self.assertFalse(self.sent or self.grips)

    def test_c09_prepared_program_is_frozen_across_file_and_source_edits(self):
        path = self.path("one")
        raw = parse_script('sleep(0.2)\nreplay("one.jsonl")\nmovej([6,0,0,0,0,0])')
        job = self.program(raw)
        self.pump(5)
        saved = job.plan.sources[0][1]
        raw[-1]["q"][0] = 80
        path.write_text("{", encoding="utf-8")
        self.until(lambda: not job.active)
        self.assertEqual(job.status, "completed", job.error)
        self.assertEqual(self.arm.poll().replay_result["sha256"], saved)
        self.assertAlmostEqual(math.degrees(self.fake.q_rad[0]), 6)
        self.assertLessEqual(max(q[0] for _, q in self.sent), 6.0001)

    def test_c13_unknown_grip_cannot_select_else(self):
        job = self.program("""sleep(0.1)
if gripper_is_closed():
    gripper_open()
else:
    movej([5,0,0,0,0,0])""")
        self.until(lambda: job.completed == 1)
        self.fake.gripper_deg = self.fake._grip_tgt_deg = 40
        self.pump(5)
        self.assertEqual(job.status, "error")
        self.assertIn("未知", job.error)
        self.assertFalse(self.grips)
        self.assertEqual(self.fake.q_rad, [0]*6)

    def test_c13_long_pause_excludes_time_from_wait(self):
        job = self.program("sleep(1.0)\ngripper_close()")
        self.pump(32)
        self.accepted("pause")
        self.until(lambda: job.status == "paused")
        self.clock.t += 5000
        self.pump(3)
        self.assertEqual(job.status, "paused", job.error)
        self.assertFalse(self.grips)
        remain = job.checkpoint["remaining_wait"]
        resumed = self.clock.t
        self.accepted("resume")
        self.until(lambda: self.grips)
        self.assertGreaterEqual(self.grips[0][0]-resumed, remain)
        self.assertLess(self.grips[0][0]-resumed, remain+0.04)

    def test_c13_one_instance_per_step_in_loop(self):
        job = self.program("""for _ in range(2):
    gripper_close()
    gripper_open()""", single=True)
        for count in range(1, 5):
            if count > 1:
                self.accepted("step")
            self.until(lambda: job.status in ("paused", "completed"))
            self.pump(25)
            self.assertEqual(job.completed, count)
            self.assertEqual(len(self.grips), count)
            self.assertEqual(job.status, "paused" if count < 4 else "completed")
        self.assertEqual([g[1] for g in self.grips], [8, 75, 8, 75])

    def test_c14_cancel_preparation_no_late_activation(self):
        from robot_station.program_plan import prepare_program
        self.path("one")
        script = parse_script('replay("one.jsonl")')
        for command in ("stop", "estop"):
            ready, release = threading.Event(), threading.Event()
            def block(*args, **kwargs):
                plan = prepare_program(*args, **kwargs)
                ready.set()
                if not release.wait(3):
                    raise TimeoutError("测试超时")
                return plan
            with patch("robot_station.program_session.prepare_program", block):
                self.accepted("run", nodes=script)
                try:
                    self.assertTrue(ready.wait(2))
                    self.assertEqual(self.core.program.status, "preparing")
                    self.assertFalse(self.command("run", nodes=script)["ok"])
                    self.pump(10)
                    if command == "stop":
                        self.accepted("stop")
                    else:
                        self.core.on_estop()
                finally:
                    release.set()
                    self.core._prepare_th.join(2)
            self.assertFalse(self.core._prepare_th.is_alive())
            self.pump(20)
            self.assertEqual(self.core.program.status, "stopped" if command == "stop" else "error")
            self.assertFalse(self.sent or self.grips)

    def test_c14_estop_inside_last_activation_check_cannot_publish_ready(self):
        from robot_station.program_runner import ProgramRunner
        check = ProgramRunner.check_health
        entered, release = threading.Event(), threading.Event()
        self.path("inside")

        def blocked(job, *args, **kwargs):
            check(job, *args, **kwargs)
            entered.set()
            if not release.wait(2):
                raise RuntimeError("预检等待超时")

        with patch.object(ProgramRunner, "check_health", blocked):
            result = self.accepted("run", nodes=parse_script('replay("inside.jsonl")'))
            try:
                self.assertTrue(entered.wait(2))
                self.core.on_estop()
                revoked = self.core.program.snapshot()
            finally:
                release.set()
                self.core._prepare_th.join(2)
        self.assertEqual(self.core.program.snapshot(), revoked)
        self.assertGreater(revoked["state_seq"], result["state_seq"])
        self.assertEqual(revoked["status"], "error")
        self.assertEqual(revoked["phase"], "error")
        self.assertFalse(any(e["event"] == "ready" for e in self.events()))
        self.assertFalse(self.sent or self.grips)

    def test_c22_active_control_requires_current_run_and_connected_operator(self):
        self.core._session_required = True
        session = self.core._connection_session
        ask = lambda action, **extra: self.command(action, session=session, **extra)
        job = ask("run", nodes=parse_script("sleep(10)"))
        self.assertTrue(job["ok"], job)
        token = job["data"]["run_id"]
        self.assertEqual(job["session"], session)
        for action in ("step", "pause", "resume", "stop"):
            self.assertFalse(ask(action)["ok"])
            self.assertFalse(ask(action, run_id="old")["ok"])
        self.assertEqual(self.core.program.status, "running")
        self.assertTrue(ask("pause", run_id=token)["ok"])
        self.until(lambda: self.core.program.status == "paused")
        self.assertFalse(ask("step", nodes=parse_script("gripper_close()"))["ok"])
        self.assertTrue(ask("resume", run_id=token)["ok"])
        self.assertTrue(ask("stop", run_id=token)["ok"])
        self.until(lambda: self.core.program.status == "stopped")
        self.core.add_client("observer")
        self.core.drop_client("operator")
        session = self.core._connection_session
        self.assertFalse(ask("run", nodes=parse_script("gripper_close()"))["ok"])
        self.assertFalse(self.grips)

    def test_c14_unhandled_tick_error_revokes_manual_writes_and_gripper(self):
        self.assertIsNone(self.core.on_arm_targets("operator", [9,0,0,0,0,0], 10))
        self.pump(5)
        self.assertTrue(self.sent)
        self.assertIsNone(self.core.on_gripper("operator", False))
        before = list(self.sent)
        with patch.object(self.arm, "servo", side_effect=RuntimeError("模拟控制异常")):
            try:
                self.pump(1)
            except RuntimeError:
                self.core._note_tick_error()
        self.pump(50)
        self.assertFalse(self.core.gate.motion_allowed())
        self.assertEqual(self.sent, before)
        self.assertFalse(self.grips)
        self.assertFalse(self.arm.has_pending_motion())
        self.assertEqual(self.arm.poll().gripper_action["status"], "cancelled")

    def test_c16_j2_fault_at_rest_blocks_even_a_noop_and_following_m7(self):
        self.fake.faults[1] = 38
        ack = self.command("run", nodes=parse_script('movej([0,0,0,0,0,0])\ngripper_close()'))
        self.assertFalse(ack["ok"])
        self.assertIn("38", ack["error"])
        self.assertFalse(self.sent or self.grips)

    def test_c16_j2_missing_while_running_blocks_new_writes(self):
        job = self.program("movej([12,0,0,0,0,0])\ngripper_close()")
        self.pump(20)
        self.assertTrue(self.sent)
        before = list(self.sent)
        self.fake._missing_motors = [2]
        self.pump(30)
        self.assertIn("J2", job.error)
        self.assertEqual(job.status, "error")
        self.assertEqual(self.sent, before)
        self.assertFalse(self.grips)

    def test_c10_written_positions_follow_velocity_and_acceleration_scale(self):
        from robot_station.traj import TrajectoryWriter
        for rate, scale in [(0.5, 0.1), (1.0, 0.25), (0.5, 1.0), (1.0, 1.0)]:
            with self.subTest(rate=rate, scale=scale):
                filename = f"r{rate}_s{scale}.jsonl"
                rows = [{"t": i/100, "pos": [math.radians(2+10*(i/100)**2)]+[0]*5}
                        for i in range(41)]
                TrajectoryWriter(self.tmp/filename, teach="soft", mode="Position", n=6, prefix=rows).close()
                start = len(self.sent)
                job = self.program(f"""movej([1,0,0,0,0,0], speed=5)
replay("{filename}", rate={rate}, speed=10)
sleep(0.1)
gripper_open(effort=125)
movej([0,0,0,0,0,0])""", speed_scale=scale)
                self.until(lambda: not job.active, 2000)
                self.assertEqual(job.status, "completed", job.error)
                rows = self.sent[start:]
                def at(goal):
                    return next(i for i, (_, q) in enumerate(rows) if q[0] >= goal-1e-8)
                self.assertAlmostEqual((at(1)-at(1e-5)+1)*0.01, 1/(5*scale), places=6)
                self.assertAlmostEqual((at(2)-at(1+1e-5)+1)*0.01, 1/(10*0.35*scale), delta=0.010001)
                replay = next(e for e in self.events() if e["run"] == job.run_id and e.get("node_type") == "replay")
                self.assertAlmostEqual(replay["speed"], 10*0.35*scale)
                r = rate*scale
                last = at(3.6)
                first = at(2+1e-5)-1
                self.assertAlmostEqual(rows[last][0]-rows[first][0], 0.4/r, places=5)
                # 取原时轴 0.1、0.2、0.3 s 的真实发送点，检查中心差分。
                x, y, z = [rows[first+round(i/r)][1][0] for i in (10,20,30)]
                self.assertAlmostEqual((z-x)/(0.2/r), 4*r, places=6)
                self.assertAlmostEqual((x-2*y+z)/(0.1/r)**2, 20*r*r, places=6)
                self.assertEqual(self.grips[-1][2], 125)
                waits = [r["t"] for r in self.events() if r["run"] == job.run_id
                         and (r.get("node_type") == "wait" or r.get("result") == "wait_elapsed")]
                self.assertTrue(0.09999 <= waits[1]-waits[0] < 0.111)
                print("倍率", scale, rate, "实际速度/加速度", round((z-x)/(0.2/r), 5),
                      round((x-2*y+z)/(0.1/r)**2, 5))

    def pause(self, job):
        self.accepted("pause")
        self.assertEqual(job.status, "pausing")
        self.assertFalse(self.command("resume")["ok"])
        self.until(lambda: job.status == "paused", 250)
        self.assertGreater(job.checkpoint["confirmed_at"], job.checkpoint["requested_at"])

    def test_replaced_prepared_trajectory_cannot_send_even_the_first_approach(self):
        from robot_station.trajectory_playback import prepare_file
        self.path("verified", start=2, end=3)
        wrong = prepare_file(self.path("other", start=-5, end=-7), self.arm.path_spec(), rate=1)
        job = self.program('replay("verified.jsonl")\ngripper_open()')
        submit = self.arm.replay_prepared
        with patch.object(self.arm, "replay_prepared", side_effect=lambda path, *args: submit(wrong, *args)):
            self.pump(10)
        self.assertFalse(any(abs(q[0]) > 1e-9 for _, q in self.sent), self.sent)
        self.assertEqual(job.status, "error", job.error)
        self.assertIn("回放", job.error)
        self.assertFalse(self.grips)

    def test_silent_replay_resume_is_not_an_accepted_request(self):
        self.path("keep")
        job = self.program('replay("keep.jsonl")\ngripper_open()')
        self.until(lambda: job.phase == "playing")
        self.pause(job)
        with patch.object(self.arm, "resume_replay", return_value=None):
            reply = self.command("resume")
        self.assertFalse(reply["ok"])
        self.assertEqual(job.status, "error", job.error)
        self.assertIn("回放", job.error)
        self.assertFalse(self.grips)

    def test_stop_verification_and_revocation_exceptions_latch_estop(self):
        job = self.program("movej([20,0,0,0,0,0])")
        self.until(lambda: len(self.sent) >= 3)
        before = len(self.sent)
        with patch.object(self.arm, "interrupt", side_effect=OSError("中断失败")), \
                patch.object(self.arm, "abort_unverified_motion", side_effect=RuntimeError("撤销失败")):
            self.assertFalse(self.command("stop")["ok"])
        self.pump(5)
        self.assertFalse(self.core.gate.motion_allowed())
        self.assertEqual(job.status, "error")
        self.assertEqual(len(self.sent), before)

    def test_c11_pause_at_approach_replay_and_confirmation(self):
        self.path("one", start=3, end=10, seconds=1)
        job = self.program('replay("one.jsonl", speed=5)\ngripper_close()')
        self.pump(25)
        for phase in ["approach", "settling", "playing", "confirming"]:
            self.assertEqual(job.phase, phase)
            old_cursor = self.arm._replay.cursor
            self.pause(job)
            x = self.sent[-1][1][0]
            self.pump(10)
            self.assertEqual(self.arm._replay.cursor, old_cursor)
            self.assertEqual(job.checkpoint["replay"]["cursor"], old_cursor)
            self.assertFalse(self.grips)
            self.accepted("resume")
            self.pump(2)
            self.assertGreaterEqual(self.sent[-1][1][0], x-1e-8)
            self.assertLessEqual(self.sent[-1][1][0], x+0.21)
            if phase == "approach":
                self.until(lambda: job.phase == "settling")
            elif phase == "settling":
                self.until(lambda: job.phase == "playing")
                self.pump(25)
            elif phase == "playing":
                self.until(lambda: job.phase == "confirming")
                self.pump(2)
            else:
                self.assertEqual(job.completed, 0)
                self.assertEqual(job.phase, "confirming")
        self.until(lambda: not job.active)
        self.assertEqual(job.status, "completed", job.error)
        self.assertEqual(len(self.grips), 1)

    def test_c11_post_request_travel_is_measured_and_cannot_be_ignored(self):
        self.path("one")
        job = self.program('replay("one.jsonl")\ngripper_close()')
        self.until(lambda: job.phase == "playing")
        self.pump(30)
        servo = self.fake.servo_j
        def coast(q):
            result = servo(q)
            self.fake.q_rad[0] = q[0]+math.radians(1.5)
            return result
        self.fake.servo_j = coast
        self.pause(job)
        checkpoint = job.checkpoint
        self.assertAlmostEqual(checkpoint["stopped_deg"][0]-checkpoint["request_deg"][0], 1.5)
        self.assertFalse(self.command("resume")["ok"])
        self.assertEqual(job.status, "paused")
        self.assertFalse(self.grips)

    def test_c11_suspended_program_rejects_moved_pose_and_other_client(self):
        job = self.program("movej([6,0,0,0,0,0])")
        self.pump(15)
        self.pause(job)
        self.core.add_client("other")
        self.assertFalse(self.core.handle({"t": "workbench", "cid": "other", "action": "resume"})["ok"])
        self.fake.q_rad[0] += math.radians(2)
        self.assertIn("偏离", self.command("resume")["error"])
        self.assertEqual(job.status, "paused")
        self.core.drop_client("operator")
        self.assertFalse(job.active)
        self.assertFalse(self.command("resume")["ok"])

    def test_c12_cancel_before_close_confirmation_requires_new_run(self):
        self.object_sensor()
        job = self.program(self.setup_pick())
        self.until(lambda: job.phase == "wait_gripper" and len(self.grips) == 2)
        self.pause(job)
        self.assertFalse(self.command("resume")["ok"])
        self.accepted("stop")
        self.until(lambda: not job.active)
        self.assertEqual(job.status, "stopped")
        self.assertEqual(len(self.grips), 2)
        self.assertGreater(self.fake.gripper_deg, 35)
        self.assertAlmostEqual(math.degrees(self.fake.q_rad[0]), 3)

    def test_c12_carry_pause_then_stop_does_not_release(self):
        self.object_sensor()
        job = self.program(self.setup_pick())
        self.until(lambda: job.carry and job.phase == "playing")
        self.pump(4)
        self.pause(job)
        self.assertEqual(self.fake.gripper_deg, 35)
        self.accepted("resume")
        self.pump(5)
        self.accepted("stop")
        self.assertEqual(job.status, "stopping")
        self.until(lambda: not job.active)
        self.assertEqual(job.status, "stopped", job.error)
        self.assertEqual(job.snapshot()["holding"], "unknown")
        self.assertEqual(self.fake.gripper_deg, 35)
        self.assertEqual(len(self.grips), 2)
        self.assertTrue(3 < math.degrees(self.fake.q_rad[0]) < 5)

    def test_c12_stop_during_release_does_not_retreat(self):
        self.object_sensor()
        job = self.program(self.setup_pick())
        self.until(lambda: len(self.grips) == 3, 800)
        self.pump(3)
        x = self.fake.gripper_deg
        self.accepted("stop")
        self.until(lambda: not job.active)
        self.pump(100)
        self.assertEqual(job.status, "stopped", job.error)
        self.assertAlmostEqual(self.fake.gripper_deg, x)
        self.assertAlmostEqual(math.degrees(self.fake.q_rad[0]), 6)
        self.assertEqual(len(self.grips), 3)
