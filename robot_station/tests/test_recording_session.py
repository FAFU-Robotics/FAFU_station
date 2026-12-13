"""C19 与 C23。只用隔离目录和内存设备，独立注入采样、存储及模式交接错误。"""
from __future__ import annotations

import hashlib
import math
import os
import threading
from types import SimpleNamespace
from unittest.mock import patch

from robot_station.recording import Recording
from robot_station.traj import TrajectoryWriter
from robot_station.trajectory_data import read_trajectory
from tests.control_fixture import ProgramFixture


class RecordingTests(ProgramFixture):
    def test_c23_file_identity_is_compared_without_mixing_handle_and_path_times(self):
        from robot_station.traj import delete_recording

        source = self.path("clock")
        expected = hashlib.sha256(source.read_bytes()).hexdigest()
        actual = source.stat()

        def handle_at(time, delta=0):
            return SimpleNamespace(st_dev=actual.st_dev, st_ino=actual.st_ino+delta, st_size=actual.st_size,
                                   st_mtime_ns=actual.st_mtime_ns, st_ctime_ns=time)

        # Windows CPython 3.12 上 fstat 和 stat 的 ctime 可能分别为修改、创建时间。
        with patch.object(os, "fstat", side_effect=[handle_at(1), handle_at(2)]):
            with self.assertRaisesRegex(ValueError, "文件已变化"):
                delete_recording(source.name, expected_sha256=expected)
        with patch.object(os, "fstat", return_value=handle_at(1, 1)):
            with self.assertRaisesRegex(ValueError, "文件已变化"):
                delete_recording(source.name, expected_sha256=expected)
        self.assertTrue(source.is_file())
        with patch.object(os, "fstat", return_value=handle_at(1)):
            delete_recording(source.name, expected_sha256=expected)
        self.assertFalse(source.exists())

    def test_c23_requested_version_is_checked_at_delete_and_rename(self):
        source = self.path("demo")
        stale = hashlib.sha256(source.read_bytes()).hexdigest()
        source.write_bytes(source.read_bytes()+b"\n")
        expected = hashlib.sha256(source.read_bytes()).hexdigest()
        self.core._session_required = True
        session = self.core._connection_session
        for kind, action in (("workbench", "traj_delete"), ("workbench", "traj_rename"),
                             ("rec_delete", ""), ("rec_rename", "")):
            msg = {"cid": "operator", "file": source.name, "session": session, "action": action,
                   "t": kind, "name": "new"}
            for changes in ({}, {"source_sha256": stale}, {"session": "old", "source_sha256": expected}):
                reply = self.core.handle({**msg, **changes})
                self.assertFalse(reply["ok"], reply)
                self.assertTrue(source.is_file())
        ack = self.command("traj_rename", session=session, file=source.name, name="new", source_sha256=expected)
        self.assertTrue(ack["ok"], ack)
        self.assertEqual(ack["data"]["name"], "new.jsonl")
        self.assertFalse(source.exists())
        self.assertTrue(self.command("traj_delete", session=session, file="new.jsonl", source_sha256=expected)["ok"])
        self.assertFalse((self.tmp/"new.jsonl").exists())

    def record(self, **opts):
        result = self.accepted("traj_record", **opts)
        self.assertTrue(self.arm.poll().recording)
        self.assertFalse((self.tmp/result["name"]).exists())
        return self.tmp/result["name"]

    def finish(self, path):
        self.accepted("traj_record_stop")
        snap = self.arm.poll()
        self.assertFalse(snap.recording)
        self.assertFalse(snap.rec_error)
        self.assertFalse(list(self.tmp.glob("*.partial")))
        return read_trajectory(path)

    def test_sim_captures_completed_tick_and_preserves_real_elapsed_time(self):
        from robot_station.trajectory_playback import prepare_file

        # 使能后手动改变过姿态，先单独隔离时间问题。下一个测试覆盖起点变化。
        self.fake.teleport([0.,40.,40.,0.,0.,0.], is_radians=False)
        path = self.record(teach="soft")
        self.assertIsNone(self.core.on_arm_targets("operator", [14.,40.,40.,0.,0.,0.], 80., stream=True))
        for dt in [.018, .007]*5 + [.018]:
            self.pump(1, dt)
        end = self.fake.get_joint_values()
        self.clock.t += .0004
        data = self.finish(path)
        frames = data.frames
        self.assertAlmostEqual(frames[-1]["t"], .1434, places=5)
        self.assertAlmostEqual(frames[-1]["pos"][0], end[0], places=6)
        self.assertGreater(math.degrees(end[0]), 10.)
        slopes = [math.degrees(abs(b["pos"][0]-a["pos"][0])) / (b["t"]-a["t"])
                  for a,b in zip(frames, frames[1:])]
        self.assertLessEqual(max(slopes), 80.01)
        self.assertLessEqual(prepare_file(path, self.arm.path_spec()).peak_deg_s, 80.01)

    def test_first_stream_send_refreshes_measured_origin_after_admission(self):
        path = self.record(teach="soft")
        self.assertIsNone(self.core.on_arm_targets("operator", [14.,0.,0.,0.,0.,0.], 80., stream=True))
        self.fake.teleport([2.,0.,0.,0.,0.,0.], is_radians=False)
        self.pump(1)
        self.assertAlmostEqual(self.sent[0][1][0], 2.8)
        self.assertEqual(self.sent[0][1][1:], [0.]*5)
        self.pump(3)
        self.finish(path)

    def test_c19_unwritable_storage_cannot_change_prior_mode(self):
        for before, teach in (("Position", "drag"), ("Gravity", "soft")):
            self.assertIsNone(self.core.on_mode("operator", before))
            with patch("robot_station.recording.TrajectoryWriter", side_effect=OSError("磁盘只读")), \
                    patch.object(self.arm, "_change_ctrl_mode", wraps=self.arm._change_ctrl_mode) as switch:
                reply = self.command("traj_record", teach=teach)
                self.assertIn("磁盘只读", reply["error"])
                self.assertEqual(self.core.arm_mode(), before)
                self.assertFalse(self.arm.poll().recording)
                switch.assert_not_called()

    def test_c19_failure_after_switch_restores_prior_mode(self):
        for before, teach in (("Position", "drag"), ("Gravity", "soft")):
            self.assertIsNone(self.core.on_mode("operator", before))
            with patch.object(Recording, "begin", side_effect=RuntimeError("首帧无效")):
                error = self.core.on_rec_start("operator", teach=teach)
            self.assertIn("首帧无效", error)
            self.assertEqual(self.core.arm_mode(), before)
            self.assertFalse(list(self.tmp.glob("*.partial")))
            self.assertFalse(list(self.tmp.glob("*.jsonl")))

    def test_c19_restore_failure_keeps_original_error_and_block(self):
        with patch.object(Recording, "begin", side_effect=OSError("首帧写入失败")), \
                patch.object(self.arm, "_reenter_position", return_value="回读失败"):
            error = self.core.on_rec_start("operator", teach="drag")
        self.assertIn("首帧写入失败", error)
        self.assertIn("回读失败", error)
        self.assertFalse(self.arm.poll().command_enabled)
        self.assertEqual(self.core.arm_mode(), "Gravity")

    def test_c19_estop_during_activation_cannot_restore_gravity(self):
        self.assertIsNone(self.core.on_mode("operator", "Gravity"))
        switched, finish = threading.Event(), threading.Event()
        def start(*args):
            switched.set()
            finish.wait(2)
            raise OSError("启动已取消")
        result = []
        with patch.object(Recording, "begin", start):
            th = threading.Thread(target=lambda: result.append(self.core.on_rec_start("operator", teach="soft")))
            th.start()
            try:
                self.assertTrue(switched.wait(2))
                self.assertEqual(self.core.arm_mode(), "Position")
                self.core.on_estop()
            finally:
                finish.set()
                th.join(2)
        self.assertFalse(th.is_alive())
        self.assertTrue(result[0])
        self.assertEqual(self.core.arm_mode(), "Position")
        self.assertFalse(self.arm.poll().recording)
        self.assertFalse(self.arm.poll().command_enabled)
        self.assertFalse(self.sent or self.grips)
        self.assertFalse(list(self.tmp.glob("*.partial")))

    def test_c19_disk_full_closes_partial_file_and_restores_mode(self):
        failed = threading.Event()
        def fail(*args, **kwargs):
            failed.set()
            raise OSError("磁盘已满")
        path = self.record(teach="drag")
        rec = self.arm._rec
        with patch.object(rec.writer, "log", fail):
            self.pump(3)
            self.assertTrue(failed.wait(2))
            rec.thread.join(2)
        self.pump(2)
        self.arm._rec_recovery.join(2)
        snap = self.arm.poll()
        self.assertFalse(snap.recording)
        self.assertEqual(snap.ctrl_mode, "Position")
        self.assertIn("磁盘已满", snap.rec_error)
        self.assertFalse(path.exists())
        self.assertFalse(list(self.tmp.glob("*.partial")))

    def test_c19_no_io_on_servo_tick_or_silent_queue_overrun(self):
        ready, unblock = threading.Event(), threading.Event()
        def stall(*args, **kwargs):
            ready.set()
            unblock.wait(3)
        with patch("robot_station.recording.QUEUE_LIMIT", 2), patch.object(TrajectoryWriter, "log", stall):
            path = self.record(teach="soft")
            rec = self.arm._rec
            try:
                self.assertTrue(ready.wait(2))
                self.pump(6)
                self.assertEqual(self.core.world.executed_ticks, 6)
                self.assertIn("队列已满", rec.error)
            finally:
                unblock.set()
                rec.thread.join(2)
        self.arm._rec_recovery.join(2)
        self.assertFalse(path.exists())
        self.assertFalse(self.arm.poll().recording)

    def test_c19_measured_position_and_m7_despite_unreached_targets(self):
        path = self.record(teach="soft")
        self.fake.servo_j = lambda q: True
        self.fake._step_gripper = lambda dt: None
        self.assertIsNone(self.core.on_arm_targets("operator", [8,0,0,0,0,0], 20, stream=True))
        self.assertIsNone(self.arm.set_gripper_open(False))
        self.pump(21)
        self.assertEqual(self.arm.poll().gripper_target_deg, 8)
        data = self.finish(path)
        self.assertEqual(data.header["model_sha256"], self.arm.path_spec().model.sha256)
        self.assertEqual(data.header["position_source"], "measured")
        self.assertEqual(data.header["gripper_source"], "measured")
        self.assertEqual(data.header["gripper_channel"], "required")
        self.assertEqual(data.channel.kind, "flat")
        self.assertEqual(len(data.frames), 22)
        for i, frame in enumerate(data.frames):
            self.assertAlmostEqual(frame["t"], i*0.01, places=6)
            self.assertAlmostEqual(math.degrees(frame["gpos"]), 75)
            self.assertEqual(frame["pos"], [0]*6)

    def test_c19_unavailable_m7_requires_explicit_joint_only_when_configured(self):
        self.fake._missing_motors = [7]
        self.assertIn("M7", self.command("traj_record", teach="soft")["error"])
        path = self.record(teach="soft", include_gripper=False)
        self.pump(4)
        data = self.finish(path)
        self.assertEqual(data.channel.kind, "none")
        self.assertTrue(all("gpos" not in row for row in data.frames))

    def test_c19_missing_m7_in_required_channel_aborts_recording(self):
        path = self.record(teach="soft")
        self.pump(3)
        self.fake._missing_motors = [7]
        self.pump(1)
        self.arm._rec_recovery.join(2)
        self.assertIn("M7", self.arm.poll().rec_error)
        self.assertFalse(path.exists())
        self.assertFalse(self.command("traj_record_stop")["ok"])

    def test_c23_passive_continuation_cannot_introduce_a_close(self):
        src = self.path("one", start=1, end=0, grip=[0, 0])
        original = src.read_bytes()
        path = self.record(file=src.name, teach="soft")
        self.pump(5)
        data = self.finish(path)
        self.assertEqual(src.read_bytes(), original)
        self.assertEqual(data.header["source_sha256"], hashlib.sha256(original).hexdigest())
        self.assertEqual(data.header["continuation"]["channel"], "flat")
        self.assertEqual(data.header["gripper_channel"], "none")
        self.assertEqual(data.channel.kind, "none")
        self.assertAlmostEqual(data.frames[2]["t"]-data.frames[1]["t"], 0.01)
        self.assertFalse(self.grips)

    def test_c23_active_continuation_requires_all_samples_same_model_and_m7(self):
        source = self.path("one", end=0, grip=[8, 75])
        self.fake.gripper_deg = 20
        self.assertIn("夹爪", self.command("traj_record", file=source.name)["error"])
        self.fake.gripper_deg = 75
        self.assertFalse(self.command("traj_record", file=source.name, include_gripper=False)["ok"])
        path = self.record(file=source.name, teach="soft")
        self.pump(10)
        data = self.finish(path)
        self.assertTrue(data.channel.active)
        self.assertEqual(data.header["gripper_source"], "derived")
        self.assertAlmostEqual(math.degrees(data.frames[-1]["gpos"]), 75)
        self.assertFalse(self.grips)

    def test_c23_append_cannot_bypass_owner(self):
        path = self.path("one", end=0)
        self.assertTrue(self.core.gate.claim("operator"))
        self.core.add_client("observer")
        ack = self.core.on_workbench("observer", {"action": "traj_record", "file": path.name, "teach": "drag"})
        self.assertFalse(ack["ok"])
        self.assertIn("控制权", ack["error"])
        self.assertEqual(self.core.arm_mode(), "Position")
        self.assertFalse(self.arm.poll().recording)

    def test_c23_preview_digest_conflict_blocks_record_and_replay(self):
        source = self.path("one", end=0)
        shown = hashlib.sha256(source.read_bytes()).hexdigest()
        source.write_bytes(source.read_bytes()+b"\n")
        conflict = self.command("traj_record", file=source.name, source_sha256=shown)
        self.assertFalse(conflict["ok"])
        self.assertIn("变化", conflict["error"])
        self.command("traj_execute", file=source.name, source_sha256=shown)
        self.core._prepare_th.join(2)
        self.pump(5)
        self.assertIn("变化", self.core.program.error)
        self.assertFalse(self.sent or self.grips)
        self.assertFalse(self.arm.poll().recording)
