"""运行版本与启动计划。替换只请求空闲旧实例自行退出。"""

from __future__ import annotations

import hashlib
import os
from dataclasses import dataclass
from pathlib import Path

from robot_station import portable
from robot_station.config import StationConfig
from robot_station.sdk_loader import resolve_sdk_root, sdk_files
from robot_station.lock import MOTION_LOCK, lock_held, port_open

# 版本覆盖新增模块和网页控制代码，避免每次拆文件还要手工维护第二份清单。
def _station_files(base: Path):
    yield "run_station.py"
    yield "station_desktop.py"
    for root, directories, files in os.walk(base / "robot_station", followlinks=False):
        directories[:] = sorted(d for d in directories if d != "__pycache__" and not d.startswith("."))
        for name in sorted(files):
            if name.endswith((".py", ".js", ".html", ".css", ".urdf")):
                yield (Path(root) / name).relative_to(base).as_posix()


_BOOT_REV: str | None = None


def station_code_rev(root: Path | None = None, *, sdk_root="", cfg_path="") -> str:
    """Short content hash of the live-arm control path on disk now."""
    base = Path(root).resolve() if root is not None else Path(__file__).resolve().parent.parent
    digest = hashlib.sha256()
    for rel in _station_files(base):
        path = base / rel
        digest.update(rel.encode("utf-8"))
        digest.update(b"\0")
        try:
            digest.update(path.read_bytes())
        except OSError:
            digest.update(b"missing")
        digest.update(b"\0")
    # 使用与连接、诊断和启动器相同的路径选择，指纹绑定解释器、配置和扩展。
    try:
        sdk = resolve_sdk_root(sdk_root, app=base)
        cfg = Path(cfg_path).expanduser().resolve() if cfg_path else sdk / "fafu_robot_python" / "robot.cfg"
        # 同一 AppImage 的两次挂载点不同。仅安装内的标准 SDK 允许按包内相对路径比对。
        bundled = portable.is_portable() and sdk == base / "vendor" / "fafu_arm_sdk"
        for path in (*sdk_files(sdk), cfg):
            key = path.relative_to(base).as_posix() if bundled and path.is_relative_to(sdk) else str(path)
            digest.update(key.encode("utf-8"))
            digest.update(b"\0")
            digest.update(path.read_bytes() if path.is_file() else b"missing-sdk")
            digest.update(b"\0")
    except (OSError, ValueError) as exc:
        digest.update(str(exc).encode("utf-8"))
    return digest.hexdigest()[:12]


def freeze_boot_code_rev(root: Path | None = None, *, sdk_root="", cfg_path="") -> str:
    """Pin the motion-process hash at startup. Do not recompute from later edits."""
    global _BOOT_REV
    _BOOT_REV = station_code_rev(root, sdk_root=sdk_root, cfg_path=cfg_path)
    return _BOOT_REV


def boot_code_rev() -> str:
    if _BOOT_REV is None:
        return freeze_boot_code_rev()
    return _BOOT_REV


@dataclass(frozen=True)
class RuntimeStatus:
    http_up: bool
    motion_up: bool
    lock_held: bool


@dataclass(frozen=True)
class StartupPlan:
    action: str
    reason: str


def inspect_runtime(cfg: StationConfig) -> RuntimeStatus:
    return RuntimeStatus(
        http_up=port_open(cfg.http_port, cfg.listen_host, http=True),
        motion_up=port_open(cfg.motion_port, cfg.motion_host or "127.0.0.1"),
        lock_held=lock_held(MOTION_LOCK),
    )


def plan_startup(
    status: RuntimeStatus,
    *,
    replace: bool = False,
    web_only: bool = False,
    motion_only: bool = False,
    in_process: bool = False,
) -> StartupPlan:
    if motion_only:
        if status.lock_held and not replace:
            return StartupPlan(
                "refuse",
                "运动锁被占用：站控已经在跑或正在启动。确认没人用再加 --replace。",
            )
        if status.motion_up and not replace:
            return StartupPlan("refuse", "运动端口已被占用。确认没人用再加 --replace。")
        if replace and (status.lock_held or status.motion_up):
            return StartupPlan("replace_then_start", "请求空闲运动进程退出后再启动")
        return StartupPlan("start", "拉起运动进程")

    if web_only:
        if not status.motion_up:
            return StartupPlan("refuse", "网页单独启动需要已运行的运动进程。请先 python run_station.py")
        if replace and status.http_up:
            return StartupPlan(
                "replace_web_then_start",
                "请求空闲网页进程退出后再补网页，不杀运动",
            )
        if status.http_up:
            return StartupPlan("attach", "网页已在运行，复用，不杀进程")
        return StartupPlan("web_only", "只跑网页，接到已有运动进程")

    if in_process:
        if not replace and (status.lock_held or status.motion_up or status.http_up):
            return StartupPlan("refuse", "站控或运动锁已被占用，请先核实当前实例。")
        if replace and (status.http_up or status.motion_up or status.lock_held):
            return StartupPlan("replace_then_start", "请求空闲站控退出后再单进程启动")
        return StartupPlan("start", "单进程启动")

    if replace:
        if status.http_up or status.motion_up or status.lock_held:
            return StartupPlan("replace_then_start", "请求空闲站控退出，核实释放后再启动")
        return StartupPlan("start", "正常启动")

    if status.http_up and status.motion_up:
        return StartupPlan("attach", "站控已在运行，复用，不杀进程")

    if status.motion_up and not status.http_up:
        return StartupPlan("web_only", "运动进程还在，只补网页")

    if status.http_up and not status.motion_up:
        return StartupPlan(
            "refuse",
            "网页端口已被占用但运动进程不在。不要硬抢。确认没人用后：python run_station.py --replace",
        )

    if status.lock_held:
        return StartupPlan(
            "refuse",
            "运动锁被占用但端口还没起来，可能上一份正在启动。等几秒；若确认没人用再加 --replace。",
        )

    return StartupPlan("start", "正常启动")


def should_open_browser(cfg: StationConfig, status: RuntimeStatus | None = None) -> bool:
    return bool(getattr(cfg, "open_browser", True))
