"""设备适配器的公开接口，以及连接不可用时的惰性实现。"""
from __future__ import annotations

from dataclasses import dataclass

from robot_station.world import ArmSnap


@dataclass(frozen=True, slots=True)
class ArmActivity:
    """只读的软件状态。读取时不碰驱动，也不提供设备到位或使能证据。"""
    attached: bool = False
    mode: str = "Position"
    stopping: bool = False
    recording: bool = False
    manual_stream: bool = False


class ArmAdapter:
    backend = "mock"

    @property
    def activity(self) -> ArmActivity:
        return ArmActivity()

    def float_writer_active(self) -> bool:
        return False

    def start(self) -> None:
        return None

    def stop(self) -> None:
        return None

    def hold(self, *, abort_path: bool = False) -> None:
        raise NotImplementedError

    def apply_targets(self, q_deg: list[float], speed_deg_s: float, stream: bool = False) -> str | None:
        raise NotImplementedError

    def set_gripper_open(self, open_: bool) -> None:
        raise NotImplementedError

    def home(self, speed_deg_s: float) -> str | None:
        raise NotImplementedError

    def servo(self, dt: float) -> None:
        raise NotImplementedError

    def poll(self) -> ArmSnap:
        raise NotImplementedError

    def refuse_motion(self) -> str | None:
        """If non-None, MotionCore must not treat UI arm commands as success."""
        return None

    def set_ctrl_mode(self, mode: str) -> str | None:
        return "此后端不支持切换控制模式"

    def set_grav_urdf(self, name: str, *, expected_sha256=None) -> str | None:
        return "此后端不支持切换模型"

    def teach_pose(self, q_deg: list[float]) -> str | None:
        return "滑条拖动仅用于仿真臂"

    def apply_cartesian(
        self, dxyz: list[float], drpy_deg: list[float]
    ) -> str | None:
        return "此后端不支持笛卡尔键盘（配置 arm: sim）"

    def apply_cartesian_pose(
        self, xyz_m: list[float], rpy_deg: list[float], speed_deg_s: float
    ) -> str | None:
        return "此后端不支持笛卡尔滑条（配置 arm: sim）"

    def run_path(
        self, waypoints_deg: list[list[float]], speed_deg_s: float, durations_s: list[float] | None = None
    ) -> str | None:
        return "此后端不支持路点路径（配置 arm: sim）"

    def record_start(self, name: str | None = None, teach: str | None = None, *,
                     append_from: str | None = None, include_gripper=None, expected_sha256=None) -> str | None:
        return "此后端不支持连续录制"

    def delete_traj(self, path: str, *, expected_sha256=None) -> str | None:
        return "此后端不支持删除轨迹"

    def rename_traj(self, path: str, dest: str, *, expected_sha256=None) -> str | None:
        return "此后端不支持重命名轨迹"

    def record_stop(self) -> str | None:
        return None

    def replay_start(
        self, path: str, rate: float = 1.0, speed_deg_s: float = 40.0
    ) -> str | None:
        return "此后端不支持轨迹回放"

    def emergency_stop(self) -> None:
        self.hold()

    def resume_motion(self) -> None:
        return None

    def set_powered(self, on: bool) -> str | None:
        return None


class DisconnectedArm(ArmAdapter):
    """An inert placeholder preserves the requested target if construction fails."""
    def __init__(self, backend: str, n: int = 6) -> None:
        self.backend, self.n = backend, n

    def hold(self, *, abort_path: bool = False) -> None:
        pass

    def servo(self, dt: float) -> None:
        pass

    def poll(self) -> ArmSnap:
        return ArmSnap(backend=self.backend, n=self.n, online=False, enabled=False,
                       q_deg=[0.0]*self.n, target_deg=[0.0]*self.n, ok=[False]*self.n)

    def refuse_motion(self) -> str:
        return "设备未连接"
