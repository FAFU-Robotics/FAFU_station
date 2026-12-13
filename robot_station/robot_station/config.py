from __future__ import annotations

from dataclasses import dataclass, fields, replace
import hashlib
import json
import os
from pathlib import Path
from typing import Any

import yaml

from robot_station.connection import loopback, serial_endpoint
from robot_station.control_data import boolean, integer, number

ROOT = Path(__file__).resolve().parents[1]
EXAMPLE = ROOT / "configs" / "station.example.yaml"
DEFAULT_PATH = ROOT / "configs" / "station.yaml"


_FLAGS = ("arm_allow_motion", "arm_watch", "camera_watch", "arm_connect_on_start",
          "arm_has_gripper", "open_browser")


class _StationLoader(yaml.SafeLoader):
    """禁止重复键或合并键覆盖联锁和设备选择。"""

    def construct_mapping(self, node, deep=False):
        seen = set()
        for key_node, _ in node.value:
            key = self.construct_object(key_node, deep=deep)
            if not isinstance(key, str) or key in seen:
                raise ValueError(f"配置第 {key_node.start_mark.line + 1} 行字段名无效或重复")
            seen.add(key)
        return super().construct_mapping(node, deep)


def _as_bool(value: Any) -> bool:
    """仅在读取配置时接受明确写出的开关值。其余接口均要求布尔类型。"""
    if type(value) is bool:
        return value
    if type(value) is int and value in (0, 1):
        return bool(value)
    if isinstance(value, str):
        flag = value.strip().lower()
        if flag in ("1", "true", "yes", "on"):
            return True
        if flag in ("0", "false", "no", "off"):
            return False
    raise ValueError("需要明确的开启或关闭值")


@dataclass
class StationConfig:
    robot_id: str = "FAFU-STATION-001"
    listen_host: str = "127.0.0.1"
    http_port: int = 9400
    control_hz: int = 100
    telemetry_hz: int = 100
    video_hz: int = 30
    watchdog_s: float = 0.20
    arm: str = "mock"  # mock | sim | fafu | auto
    camera: str = "mock"  # mock | auto（交付 yaml 用 auto：自动认 RealSense，跳过内置摄像头）
    motion_host: str = "127.0.0.1"
    motion_port: int = 9470
    open_browser: bool = True
    camera_count: int = 1
    camera_width: int = 320
    camera_height: int = 180
    arm_joints: int = 6
    arm_speed_deg_s: float = 40.0
    arm_has_gripper: bool = True
    arm_sdk: str = ""
    arm_cfg: str = ""
    arm_port: str = ""
    arm_allow_motion: bool = False
    arm_gripper_id: int = 7
    arm_connect_on_start: bool = False  # Serial devices require an explicit Connect by default.
    # USB 热插拔监视：仅记录机械臂设备变化，不自动连接或更换目标。默认关闭，
    # 便携启动器显式打开（见 usb_watch.py）。
    arm_watch: bool = False
    camera_watch: bool = False

    def __post_init__(self) -> None:
        self.validate()

    def checked_copy(self) -> "StationConfig":
        # 构造时重新校验，不继续使用调用方仍可修改的同一对象。
        return replace(self)

    def for_launch(self, *, host=None, port=None, arm=None, camera=None,
                   allow_motion=False, arm_watch=False, camera_watch=False) -> "StationConfig":
        """窗口、网页和运动子进程使用相同的配置合并和二次校验。"""
        def watch_flag(name: str) -> bool:
            return os.environ.get(name, "").strip().lower() in ("1", "true", "yes", "on")

        return replace(
            self,
            listen_host=self.listen_host if host is None else host,
            http_port=self.http_port if port is None else port,
            arm=self.arm if arm is None else arm,
            camera=self.camera if camera is None else camera,
            arm_allow_motion=boolean(allow_motion, "allow_motion") or self.arm_allow_motion,
            arm_watch=boolean(arm_watch, "arm_watch") or self.arm_watch or watch_flag("STATION_ARM_WATCH"),
            camera_watch=(boolean(camera_watch, "camera_watch") or self.camera_watch
                          or watch_flag("STATION_CAMERA_WATCH")),
        )

    def validate(self) -> None:
        for key in _FLAGS:
            boolean(getattr(self, key), key)
        for key in ("robot_id", "listen_host", "motion_host", "arm", "camera", "arm_sdk", "arm_cfg", "arm_port"):
            value = getattr(self, key)
            if not isinstance(value, str) or any(ord(c) < 32 for c in value):
                raise ValueError(f"{key} 需要有效字符串")
            value.encode("utf-8")
            setattr(self, key, value.strip())
        if not self.robot_id:
            raise ValueError("robot_id 不能为空")
        self.arm, self.camera = self.arm.lower(), self.camera.lower()
        if self.arm not in ("mock", "sim", "fafu", "auto"):
            raise ValueError("arm 需要 mock、sim、fafu 或 auto")
        if self.camera not in ("mock", "auto", "live", "usb", "realsense"):
            raise ValueError("camera 类型无效")
        if not loopback(self.listen_host) or not loopback(self.motion_host):
            raise ValueError("网页和运动服务只允许本机回环地址")
        if self.arm_port and self.arm_port.lower() not in ("auto", "cfg/auto"):
            self.arm_port = serial_endpoint(self.arm_port)
        for key in ("http_port", "motion_port"):
            setattr(self, key, integer(getattr(self, key), key, lo=1, hi=65535))
        if self.http_port == self.motion_port:
            raise ValueError("网页和运动服务需要不同端口")
        for key in ("control_hz", "telemetry_hz", "video_hz", "camera_width", "camera_height"):
            setattr(self, key, integer(getattr(self, key), key, lo=1, hi=2**31-1))
        self.camera_count = integer(self.camera_count, "相机路数", lo=1, hi=1)
        self.arm_joints = integer(self.arm_joints, "关节数", lo=6, hi=6)
        self.arm_gripper_id = integer(self.arm_gripper_id, "夹爪 ID", lo=7, hi=7)
        self.arm_speed_deg_s = number(self.arm_speed_deg_s, "默认速度 °/s", lo=5, hi=80)
        self.watchdog_s = number(self.watchdog_s, "看门狗时间", lo=0.001)

    @property
    def local_url(self) -> str:
        host = f"[{self.listen_host}]" if ":" in self.listen_host else self.listen_host
        return f"http://{host}:{self.http_port}"

    def motion_hash(self) -> str:
        """只比较影响运动进程的配置。网页端口与视图配置可独立覆盖。"""
        from robot_station.serial_guard import live_serial_allowed

        self.validate()
        settings = {f.name: getattr(self, f.name) for f in fields(self)
                    if f.name.startswith(("arm", "motion_")) or f.name in
                    ("robot_id", "control_hz", "watchdog_s", "camera_watch")}
        settings["live_serial_allowed"] = live_serial_allowed()
        return hashlib.sha256(json.dumps(settings, sort_keys=True, allow_nan=False).encode()).hexdigest()

    @classmethod
    def from_mapping(cls, raw: dict[str, Any]) -> "StationConfig":
        if not isinstance(raw, dict):
            raise ValueError("配置需要键值表")
        extra = raw.keys() - {f.name for f in fields(cls)}
        if extra:
            raise ValueError(f"配置存在无法识别的字段 {ascii(next(iter(extra)))[:64]}")
        data = dict(raw)
        for key in _FLAGS:
            if key in data:
                try:
                    data[key] = _as_bool(data[key])
                except ValueError as exc:
                    raise ValueError(f"{key} {exc}") from exc
        return cls(**data)


def load_config(path: Path | None = None) -> StationConfig:
    target = Path(path) if path is not None else DEFAULT_PATH
    if path is None and not target.exists():
        if not EXAMPLE.is_file():
            return StationConfig()
        target = EXAMPLE
    if not target.is_file():
        raise FileNotFoundError(f"找不到指定的站控配置 {target}")
    try:
        with target.open(encoding="utf-8") as fh:
            raw = yaml.load(fh, Loader=_StationLoader)
        return StationConfig.from_mapping(raw)
    except (ValueError, yaml.YAMLError, RecursionError) as exc:
        raise ValueError(f"站控配置无效 {target} {exc}") from exc
