from __future__ import annotations

from dataclasses import dataclass, field
import time

from robot_station.control_clock import now as control_now
from robot_station.connection import CONTROL_PROTOCOL
from robot_station.control_data import DEFAULT_GRIPPER_EFFORT
from robot_station.feedback import MotorSample
from robot_station.feedback_view import mask_feedback, motor_rows


@dataclass
class ArmSnap:
    online: bool = False
    backend: str = "mock"
    serial_port: str = ""
    sdk: dict = field(default_factory=dict)
    enabled: bool = False
    n: int = 6
    q_deg: list[float] = field(default_factory=lambda: [0.0] * 6)
    target_deg: list[float] = field(default_factory=lambda: [0.0] * 6)
    ok: list[bool] = field(default_factory=lambda: [False] * 6)
    gripper_open: bool | None = None
    gripper_authorized: bool = False
    gripper_target_deg: float | None = None
    gripper_target_open: bool | None = None
    gripper_action: dict = field(default_factory=dict)
    grip_confirmed: bool | None = None
    samples: dict[int, MotorSample] = field(default_factory=dict)
    writer_error: str = ""
    mode_results: dict = field(default_factory=dict)
    brake_confirmed: bool | None = None
    control_epoch: int = 0
    command_enabled: bool = False
    replay_result: dict = field(default_factory=dict)
    interruption: dict = field(default_factory=dict)
    joint_serial: int = 0
    joint_sent_at: float | None = None
    joint_path_active: bool = False
    joint_action: dict = field(default_factory=dict)
    motion_target: bool = False
    path_seconds: float = 0.0
    has_gripper: bool = True
    moving: bool = False
    ee_m: list[float] | None = None
    ee_rpy_deg: list[float] | None = None
    ctrl_mode: str = "Position"
    limits: list[list[float]] | None = None
    gripper_limits: list[float] | None = None
    gripper_deg: float | None = None
    gripper_effort: int = DEFAULT_GRIPPER_EFFORT
    gripper_effort_limit: int = DEFAULT_GRIPPER_EFFORT
    gripper_nm_per_raw: float | None = None
    feedback_deg: list[float] | None = None
    gripper_moving: bool | None = None
    gripper_tau_raw: int | None = None
    tau_raw: list[int | None] = field(default_factory=lambda: [None] * 6)
    dyn_ready: bool = False
    grav_active: bool = False
    float_ok: bool = False
    float_reason: str = ""
    ik_err: str = ""
    link_err: str = ""
    motors: list[dict] = field(default_factory=list)
    recording: bool = False
    rec_frames: int = 0
    rec_s: float = 0.0
    rec_teach: str = ""
    rec_error: str = ""
    rec_channel: str = ""
    rec_closing: bool = False
    replay_active: bool = False
    traj_file: str = ""
    model_sha256: str = ""
    end_frame: str = ""
    model_error: str = ""
    tool_xyz: list[float] | None = None
    tool_rpy: list[float] | None = None
    joint_chain: tuple | None = None
    urdf: str = ""
    urdf_files: list[str] = field(default_factory=list)


@dataclass
class CamSnap:
    online: list[bool] = field(default_factory=lambda: [False])
    fps: list[float] = field(default_factory=lambda: [0.0])
    roles: list[str] = field(default_factory=lambda: ["作业相机"])
    backend: str = "mock"
    device: str = ""
    reason: str = ""


@dataclass
class World:
    seq: int = 0
    t_mono: float = 0.0
    code_rev: str = ""
    safety: str = "IDLE"
    safety_reason: str = ""
    clients: int = 0
    executed_ticks: int = 0
    skipped_ticks: int = 0
    lock_misses: int = 0
    late_intervals: int = 0
    last_interval_ms: float | None = None
    max_interval_ms: float | None = None
    cmd_hz: float = 0.0
    last_rtt_ms: float | None = None
    echo_t0: float | None = None
    connection: dict = field(default_factory=dict)
    arm: ArmSnap = field(default_factory=ArmSnap)
    camera: CamSnap = field(default_factory=CamSnap)

    def as_dict(self) -> dict:
        a, cam = self.arm, self.camera
        current = control_now()
        observed = [m.observed_s for m in a.samples.values() if 0 < m.observed_s <= current]
        anchor = max(observed, default=self.t_mono if 0 < self.t_mono <= current else None)
        lag = current-anchor if anchor is not None else None
        wall = time.time()
        return {
            "seq": self.seq,
            # 高频姿态覆盖 seq 时保留完整状态的来源和时刻，不能给旧模式重新计时。
            "hud_seq": self.seq,
            "sample_time": wall - lag if lag is not None else None,
            "t_mono": self.t_mono,
            "code_rev": self.code_rev,
            "capabilities": {"control_protocol": CONTROL_PROTOCOL, "motor_disable": True,
                             "connection_profiles": 1, "cartesian_follow": True},
            "connection": dict(self.connection),
            "now": wall,
            "safety": self.safety,
            "safety_reason": self.safety_reason,
            "clients": self.clients,
            "control": {"ticks": self.executed_ticks, "skipped": self.skipped_ticks,
                        "lock_misses": self.lock_misses, "late_intervals": self.late_intervals,
                        "interval_ms": self.last_interval_ms, "max_interval_ms": self.max_interval_ms},
            "cmd_hz": round(self.cmd_hz, 1),
            "rtt_ms": None if self.last_rtt_ms is None else round(self.last_rtt_ms, 2),
            "echo_t0": self.echo_t0,
            "arm": mask_feedback({
                "online": a.online,
                "backend": a.backend,
                "serial_port": a.serial_port,
                "sdk": dict(a.sdk),
                "enabled": a.enabled,
                "command_enabled": a.command_enabled,
                "n": a.n,
                "q_deg": list(a.q_deg),
                "target_deg": list(a.target_deg),
                "ok": list(a.ok),
                "gripper_open": a.gripper_open,
                "gripper_target_deg": a.gripper_target_deg,
                "gripper_target_open": a.gripper_target_open,
                "gripper_action": dict(a.gripper_action),
                "gripper_authorized": a.gripper_authorized,
                "grip_confirmed": a.grip_confirmed,
                "writer_error": a.writer_error,
                "mode_results": a.mode_results,
                "brake_confirmed": a.brake_confirmed,
                "control_epoch": a.control_epoch,
                "replay_result": dict(a.replay_result),
                "interruption": dict(a.interruption),
                "joint_serial": a.joint_serial,
                "joint_sent_at": a.joint_sent_at,
                "path_seconds": a.path_seconds,
                "joint_path_active": a.joint_path_active,
                "joint_action": a.joint_action,
                "motion_target": a.motion_target,
                "has_gripper": a.has_gripper,
                "moving": a.moving,
                "ee_m": a.ee_m,
                "ee_rpy_deg": a.ee_rpy_deg,
                "ctrl_mode": a.ctrl_mode,
                "limits": a.limits,
                "gripper_limits": a.gripper_limits,
                "gripper_deg": a.gripper_deg,
                "gripper_effort": int(a.gripper_effort),
                "gripper_effort_limit": a.gripper_effort_limit if a.has_gripper else None,
                "gripper_nm_per_raw": a.gripper_nm_per_raw,
                "feedback_valid": a.feedback_deg is not None,
                "feedback_deg": a.feedback_deg,
                "gripper_moving": a.gripper_moving,
                "gripper_tau_raw": a.gripper_tau_raw,
                "tau_raw": list(a.tau_raw),
                "dyn_ready": bool(a.dyn_ready),
                "grav_active": bool(a.grav_active),
                "float_ok": bool(a.float_ok),
                "float_reason": a.float_reason or "",
                "ik_err": a.ik_err or "",
                "link_err": a.link_err or "",
                "motors": motor_rows(a, anchor),
                "recording": bool(a.recording),
                "rec_frames": int(a.rec_frames),
                "rec_s": round(float(a.rec_s), 2),
                "rec_teach": a.rec_teach or "",
                "rec_error": a.rec_error, "rec_channel": a.rec_channel, "rec_closing": a.rec_closing,
                "replay_active": bool(a.replay_active),
                "traj_file": a.traj_file or "",
                "model_sha256": a.model_sha256,
                "end_frame": a.end_frame,
                "tool_xyz": a.tool_xyz,
                "tool_rpy": a.tool_rpy, "joint_chain": a.joint_chain,
                "model_error": a.model_error,
                "urdf": a.urdf or "",
                "urdf_files": list(a.urdf_files),
            }, lag*1000 if lag is not None else None),
            "camera": {
                "online": list(cam.online),
                "fps": [round(x, 1) for x in cam.fps],
                "roles": list(cam.roles),
                "backend": cam.backend,
                "device": cam.device,
                "reason": cam.reason,
            },
        }
