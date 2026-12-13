"""站控设备选择。两个离线入口共享完整的模拟设备、运动插补及反馈。"""
from __future__ import annotations

from robot_station.adapters.arm_base import ArmAdapter, DisconnectedArm as DisconnectedArm
from robot_station.adapters.fafu_arm import FafuArm
from robot_station.adapters.fafu_sim import FakeFafuController
from robot_station.control_data import boolean, checked_degrees
from robot_station.control_session import guarded_command


class MockArm(FafuArm):
    """保留无需使能的本地演示入口。此构造函数只允许创建进程内模拟器。"""

    prepare_connection = None

    def __init__(self, n=6, default_speed=40.0, has_gripper=True):
        super().__init__(n=n, default_speed=default_speed, has_gripper=has_gripper,
                         allow_motion=True, controller_cls=FakeFafuController)
        self.backend = "mock"
        self.start()

    def start(self):
        if self._robot is not None:
            return
        super().start()
        if not self._brake_latched:
            error = self.set_powered(True)
            if error:
                raise RuntimeError(error)

    @guarded_command
    def teach_pose(self, q_deg):
        if self._ctrl_mode != "Position":
            return super().teach_pose(q_deg)
        error = self._authorize_motion()
        if error:
            return error
        q = checked_degrees(q_deg, self.limits)
        self._robot.teleport(self._q_rad(q), is_radians=True)
        self._adopt_measured_cmd()
        self._home_path = []
        return None


def build_arm(
    kind: str,
    n: int,
    speed: float,
    has_gripper: bool,
    *,
    sdk: str = "",
    cfg_path: str = "",
    port: str = "",
    allow_motion: bool = False,
    gripper_id: int = 7,
) -> ArmAdapter:
    """Build an arm adapter.

    ``mock`` — 仅进程内演示，启动时已使能仿真。
    ``sim`` — FafuArm + 可运动 FakeFafuController，方法名与真机相同，不开串口。
    ``fafu`` — 官方 SDK；连接失败保持真机目标且离线，不切换到仿真。
    ``auto`` — 尽量连真臂；失败保持 ``backend=fafu`` 且 offline，不换成假臂
    （避免界面显示假关节却像已连上）。

    ``allow_motion`` on ``fafu``/``auto`` is honoured only when live serial is
    allowed. Without ``STATION_ALLOW_LIVE_ARM=1`` it is forced false (read-only
    if the kind is not remapped earlier). ``arm: sim`` always allows motion.
    """
    boolean(allow_motion, "allow_motion")
    if not isinstance(kind, str) or not kind.strip():
        raise ValueError("请选择明确的机械臂类型")
    name = kind.strip().lower()
    if name == "mock":
        return MockArm(n=n, default_speed=speed, has_gripper=has_gripper)
    if name == "sim":

        return FafuArm(
            n=n,
            default_speed=speed,
            has_gripper=has_gripper,
            sdk=sdk,
            cfg_path=cfg_path,
            port=port,
            allow_motion=True,
            gripper_id=gripper_id,
            required=True,
            controller_cls=FakeFafuController,
        )
    if name in ("fafu", "auto"):
        from robot_station.serial_guard import live_serial_allowed

        motion = allow_motion
        if motion and not live_serial_allowed():
            import logging

            logging.getLogger("station.arm").warning(
                "arm_allow_motion 已忽略：未设置 STATION_ALLOW_LIVE_ARM=1"
            )
            motion = False
        return FafuArm(
            n=n,
            default_speed=speed,
            has_gripper=has_gripper,
            sdk=sdk,
            cfg_path=cfg_path,
            port=port,
            allow_motion=motion,
            gripper_id=gripper_id,
            required=False,
        )
    raise ValueError(f"未知 arm={kind!r}，支持 mock / sim / fafu / auto。")
