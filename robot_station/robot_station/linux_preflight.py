"""Linux launch checks: portable Qt / source GTK WebKit, serial ports, udev, ModemManager.

Windows keeps preflight in ``packaging/windows/PortableLauncher.cs``.
This module is the AppImage / ``启动真机.sh`` equivalent. It never opens
the arm serial port and never starts a camera pipeline.
"""
from __future__ import annotations

import argparse
import importlib.util
import json
import re
import os
import shutil
import subprocess
import sys
from dataclasses import asdict, dataclass, field
from pathlib import Path

TITLE = "FAFU_station · 重构预览版"
UDEV_NAME = "99-fafu-debug-board.rules"
UDEV_DEST = Path("/etc/udev/rules.d") / UDEV_NAME


@dataclass
class LinuxPreflight:
    webview_ok: bool = False
    webview_detail: str = ""
    motor_ok: bool = False
    motor_detail: str = ""
    serial_ports: list[str] = field(default_factory=list)
    serial_writable: bool = False
    udev_installed: bool = False
    modemmanager: bool = False
    warnings: list[str] = field(default_factory=list)
    blockers: list[str] = field(default_factory=list)
    fixes: list[str] = field(default_factory=list)

    def as_dict(self) -> dict:
        return asdict(self)


FUSE_HINT = (
    "若双击 AppImage 没有窗口：先 chmod +x，再试 sudo apt install libfuse2；"
    "仍不行则：./FAFU_station-refactor-x86_64.AppImage --appimage-extract-and-run"
)


def preflight_report_path() -> Path:
    xdg = (os.environ.get("XDG_CACHE_HOME") or "").strip()
    if xdg:
        return Path(xdg) / "FAFU_station-refactor-preflight.json"
    return Path.home() / ".cache" / "FAFU_station-refactor-preflight.json"


def write_preflight_report(result: LinuxPreflight, path: Path | None = None) -> Path:
    dest = path or preflight_report_path()
    dest.parent.mkdir(parents=True, exist_ok=True)
    dest.write_text(json.dumps(result.as_dict(), ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    return dest


def serial_candidates() -> list[Path]:
    """Debug-board-like tty nodes. Does not open them."""
    found: list[Path] = []
    seen: set[str] = set()
    root = Path("/dev")
    names: list[str] = []
    if root.is_dir():
        names.extend(sorted(p.name for p in root.glob("ttyUSB*")))
        names.extend(sorted(p.name for p in root.glob("ttyACM*")))
    names.append("fafu_debug_board")
    for name in names:
        path = root / name
        try:
            if not path.exists():
                continue
        except OSError:
            continue
        try:
            key = str(path.resolve(strict=True))
        except (OSError, RuntimeError):
            continue
        if key in seen:
            continue
        seen.add(key)
        found.append(path)
    return found


def _port_writable(path: Path) -> bool:
    try:
        return os.access(path, os.R_OK | os.W_OK)
    except OSError:
        return False


def udev_rules_path() -> Path | None:
    """Bundled udev rules shipped with the AppImage or source tree."""
    candidates: list[Path] = []
    try:
        from robot_station.portable import app_root, install_root

        app = app_root()
        inst = install_root()
        candidates.append(
            app / "vendor" / "fafu_arm_sdk" / "fafu_robot_cpp" / "linux" / UDEV_NAME
        )
        if inst is not None:
            candidates.append(inst / "usr" / "share" / "fafu" / UDEV_NAME)
            candidates.append(inst / "app" / "vendor" / "fafu_arm_sdk" / "fafu_robot_cpp" / "linux" / UDEV_NAME)
    except Exception:
        pass
    here = Path(__file__).resolve()
    repo = here.parents[1]
    candidates.append(repo / "packaging" / "linux" / UDEV_NAME)
    sdk_env = (os.environ.get("FAFU_ARM_SDK") or "").strip()
    if sdk_env:
        candidates.append(Path(sdk_env) / "fafu_robot_cpp" / "linux" / UDEV_NAME)
    for cand in candidates:
        try:
            if cand.is_file():
                return cand
        except OSError:
            continue
    return None


def udev_installed() -> bool:
    """只报告是否存在配置，不推断板卡身份或串口权限。"""
    return UDEV_DEST.is_file()


def _legacy_rules() -> bool:
    try:
        active = (line.split("#", 1)[0] for line in UDEV_DEST.read_text(encoding="utf-8").splitlines())
        return any(re.search(r'MODE\s*[:+]?=\s*"0?666"', line) or
                   ("fafu_debug_board" in line and "serial}" not in line) for line in active)
    except (OSError, UnicodeError):
        return True


def _udev_helper():
    # 与 SDK 命令行共用同一个生成器，预检不加载串口驱动或真实控制器。
    from .sdk_loader import resolve_sdk_root
    base = resolve_sdk_root() / "fafu_robot_python"
    path = base / "fafu_udev.py"
    if not path.is_file() or path.is_symlink() or path.resolve().parent != base.resolve():
        raise FileNotFoundError("未找到配套的 fafu_udev.py，请核对 SDK 版本")
    spec = importlib.util.spec_from_file_location("_station_udev", path)
    if spec is None or spec.loader is None:
        raise ImportError("无法加载调试板规则生成器")
    helper = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(helper)
    return helper


def modemmanager_active() -> bool:
    systemctl = shutil.which("systemctl")
    if not systemctl:
        return False
    try:
        proc = subprocess.run(
            [systemctl, "is-active", "--quiet", "ModemManager"],
            timeout=2,
            check=False,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        )
        return proc.returncode == 0
    except (OSError, subprocess.TimeoutExpired):
        return False


def probe_webview() -> tuple[bool, str]:
    try:
        import webview  # noqa: F401
        from .portable import is_portable

        if is_portable():
            from .linux_window import check_engine

            return True, check_engine()
    except Exception as exc:
        return False, f"无法加载独立窗口：{exc}"
    display = (os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY") or "").strip()
    try:
        import gi  # type: ignore
    except Exception as exc:
        if not display:
            return True, f"已 import webview（无 DISPLAY，未探测 GTK：{exc}）"
        return False, f"无法加载 PyGObject：{exc}"
    errors: list[str] = []
    for webkit in ("4.0", "4.1"):
        try:
            gi.require_version("Gtk", "3.0")
            gi.require_version("WebKit2", webkit)
            from gi.repository import Gtk, WebKit2  # type: ignore  # noqa: F401

            return True, f"GTK3 + WebKit2 {webkit} 可用"
        except Exception as exc:
            errors.append(f"WebKit2 {webkit}: {exc}")
    if not display:
        return True, "已 import webview（无 DISPLAY，GTK 探测失败，源码/SSH 模式可继续测 9470）"
    return False, "；".join(errors) or "WebKitGTK 不可用"


def _truthy_env(name: str) -> bool:
    return (os.environ.get(name) or "").strip().lower() in {"1", "true", "yes", "on"}


def probe_fafu_motor() -> tuple[bool, str]:
    """Load fafu_motor without opening the serial port."""
    try:
        from robot_station.adapters.fafu_arm import import_fafu_sdk

        pm, _ctrl = import_fafu_sdk()
    except Exception as exc:
        return False, str(exc)
    boards: list[str] = []
    try:
        for item in list(pm.find_likely_debug_boards()):
            port = str(getattr(item, "port", item) or "").strip()
            if port:
                boards.append(port)
    except Exception as exc:
        return True, f"已加载 fafu_motor（枚举调试板失败：{exc}）"
    if boards:
        return True, f"已加载 fafu_motor；调试板 {', '.join(boards)}"
    return True, "已加载 fafu_motor；未枚举到调试板（可先用仿真臂）"


def inspect() -> LinuxPreflight:
    result = LinuxPreflight()
    result.webview_ok, result.webview_detail = probe_webview()
    display = (os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY") or "").strip()
    if not result.webview_ok:
        from .portable import is_portable

        result.blockers.append(f"独立窗口检查失败 {result.webview_detail}。{FUSE_HINT}")
        if is_portable():
            result.fixes.append("请重新核验 AppImage 内的 Qt WebEngine 和系统桌面库。")
        else:
            result.fixes.append("请安装与系统匹配的 WebKitGTK / PyGObject 或使用完整 AppImage。")
        result.fixes.append(FUSE_HINT)
    elif not display:
        result.warnings.append(
            "当前没有图形 DISPLAY。源码/SSH 仍可测运动进程；独立窗口需桌面会话或官方 AppImage。"
        )
    if os.name != "nt":
        result.warnings.append(FUSE_HINT)
        result.fixes.append("sudo apt install libfuse2")
        result.fixes.append("./FAFU_station-refactor-x86_64.AppImage --appimage-extract-and-run")
    ports = serial_candidates()
    result.serial_ports = [str(p) for p in ports]
    result.serial_writable = any(_port_writable(p) for p in ports)
    result.udev_installed = udev_installed()
    result.modemmanager = modemmanager_active()
    if not ports:
        result.warnings.append(
            "未检测到串口（/dev/ttyUSB*、/dev/ttyACM*、/dev/fafu_debug_board）。"
            "软件仍会打开，可先用仿真臂。"
        )
        result.fixes.append("核对 USB 驱动与设备路径，udev 规则不能代替驱动。")
    elif not result.serial_writable:
        result.warnings.append("当前用户没有串口读写权限，请管理员核对设备、用户组和访问权限。")
        result.fixes.append("确认有权加入 dialout 组后由管理员分配，重新登录生效。仍可选择仿真臂。")
    if result.modemmanager:
        result.warnings.append(
            "ModemManager 正在运行。如果无法连接，请由维护人员核对调试板串口占用。"
        )
        result.fixes.append("核对串口占用，避免中断其他使用 ModemManager 的设备。")
    if result.udev_installed and _legacy_rules():
        result.warnings.append("检测到旧版宽泛的调试板规则或无法读取规则，请管理员核对，避免串口别名冲突。")
    elif not result.udev_installed and ports and not result.serial_writable:
        result.fixes.append("可选的 udev 别名只适用于已核对唯一序列号的调试板，仍需 dialout 组权限。")
    should_probe = _truthy_env("STATION_PORTABLE") or bool((os.environ.get("FAFU_ARM_SDK") or "").strip())
    if should_probe:
        result.motor_ok, result.motor_detail = probe_fafu_motor()
        if not result.motor_ok:
            msg = "无法加载官方 fafu_motor（Linux 需要捆绑的 .so）。 " + result.motor_detail
            if _truthy_env("STATION_PORTABLE"):
                result.blockers.append(msg)
                result.fixes.append("请使用官方 AppImage；源码模式请用 Python 3.10 编译 fafu_motor.so")
            else:
                result.warnings.append(msg + " 源码模式仍可开窗，先用仿真臂。")
                result.fixes.append("bash fafu_arm_sdk/fafu_robot_cpp/linux/build.sh --module-only")
    return result


def _zenity(args: list[str], timeout: float = 180) -> int:
    exe = shutil.which("zenity")
    if not exe:
        return 127
    try:
        return int(
            subprocess.run(
                [exe, *args],
                timeout=timeout,
                check=False,
            ).returncode
        )
    except (OSError, subprocess.TimeoutExpired):
        return 1


def _dialog_error(text: str) -> None:
    if _zenity(["--error", f"--title={TITLE}", "--width=480", f"--text={text}"]) == 127:
        print(text, file=sys.stderr)


def _dialog_info(text: str) -> None:
    if _zenity(["--info", f"--title={TITLE}", "--width=480", f"--text={text}"]) == 127:
        print(text, file=sys.stderr)


def _dialog_question(text: str) -> bool:
    code = _zenity(
        ["--question", f"--title={TITLE}", "--width=480", "--ok-label=安装", "--cancel-label=跳过", f"--text={text}"]
    )
    if code == 127:
        print(text, file=sys.stderr)
        return False
    return code == 0


def install_udev_rules(port: str) -> str | None:
    """由用户核对端口、序列号和权限，再请求安装设备专用规则。"""
    try:
        helper = _udev_helper()
        preview = helper.device_rule(port)
        if not _dialog_question(
            f"请核对调试板 {port} 与序列号。\n{preview}\n"
            "安装可选别名 /dev/fafu_debug_board 需要管理员授权。"
            "仅设备所有者和 dialout 组可读写。此操作不会加入用户组。\n是否安装？"
        ):
            return "已取消安装"
        helper.install(port, preview, graphical=True)
    except (ImportError, AttributeError, OSError, ValueError, RuntimeError, subprocess.TimeoutExpired) as exc:
        return str(exc)
    return None


def run_interactive() -> int:
    """Show zenity dialogs. Return 0 to continue launching, 1 to abort."""
    result = inspect()
    if result.blockers:
        _dialog_error("\n\n".join(result.blockers) + f"\n\n{result.webview_detail}")
        return 1
    if not result.serial_ports:
        _dialog_info("未检测到串口，可在连接页选择本机仿真。")
    elif not result.serial_writable:
        ports = [p for p in result.serial_ports if re.fullmatch(r"/dev/tty(?:ACM|USB)[0-9]+", p)]
        if len(ports) == 1 and not result.udev_installed:
            err = install_udev_rules(ports[0])
            if err is None:
                _dialog_info("规则已写入。请管理员核对用户组，在设备停用后重新插拔并核对别名和读写权限。")
            elif err != "已取消安装":
                _dialog_info(f"{err}\n请管理员核对串口权限，仍可使用仿真臂。")
        else:
            _dialog_info("请管理员核对具体设备、dialout 组和串口权限。仍可使用仿真臂。")
    if result.modemmanager:
        _dialog_info("检测到 ModemManager。若无法连接，请由维护人员核对调试板串口占用。")
    return 0


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="FAFU Linux 启动预检")
    parser.add_argument("--inspect", action="store_true", help="打印 JSON，不弹窗")
    parser.add_argument("--interactive", action="store_true", help="zenity 预检（AppRun 用）")
    parser.add_argument("--install-udev", action="store_true", help="请求 pkexec 安装 udev 规则")
    parser.add_argument("--device", help="已核对的调试板端口，例如 /dev/ttyACM0")
    args = parser.parse_args(argv)
    if args.install_udev:
        if not args.device:
            print("请用 --device 指定并核对唯一设备", file=sys.stderr)
            return 1
        err = install_udev_rules(args.device)
        if err:
            print(err, file=sys.stderr)
            return 1
        print("规则已写入，请管理员核对加载状态和账号权限", UDEV_DEST)
        return 0
    if args.inspect or not args.interactive:
        result = inspect()
        dest = write_preflight_report(result)
        print(json.dumps(result.as_dict(), ensure_ascii=False, indent=2))
        print("report", dest, file=sys.stderr)
        return 0
    result = inspect()
    write_preflight_report(result)
    return run_interactive()


if __name__ == "__main__":
    raise SystemExit(main())
