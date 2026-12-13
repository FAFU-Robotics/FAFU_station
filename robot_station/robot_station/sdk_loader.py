"""统一 SDK 选择、版本核验和只读自检。此模块不枚举串口、不构造控制器。"""
from __future__ import annotations

import hashlib
import importlib
import importlib.machinery
import json
import os
import sys
import sysconfig
import threading
from pathlib import Path
from typing import Any

from robot_station import portable
from robot_station.feedback import FIELDS, MAX_AGE_MS
from robot_station.sdk_contract import HELPERS, NATIVE_APIS, PYTHON_APIS, matches_module

_LOAD_LOCK = threading.RLock()
_TRANSPORT = "serial_cmake.dll" if os.name == "nt" else "libserial_cmake.so"
_EXPECTED = {name: 1 << i for i, name in enumerate(FIELDS)}


def resolve_sdk_root(explicit: str | Path | None = None, *, app: Path | None = None) -> Path:
    """显式路径有误时直接报错。便携版只能使用安装目录内的 SDK。"""
    raw = str(explicit or os.environ.get("FAFU_ARM_SDK") or "").strip()
    if raw:
        path = Path(raw).expanduser().resolve()
        if portable.sdk_path_allowed(path):
            if not (path / "fafu_robot_python").is_dir():
                raise FileNotFoundError(f"SDK Python 目录不存在 {path / 'fafu_robot_python'}")
            return path
        if explicit:
            raise ValueError("便携版的 arm_sdk 必须位于安装目录内")
    root = portable.app_root(app)
    if portable.is_portable():
        candidates = [p / "vendor" / "fafu_arm_sdk" for p in portable.sdk_search_roots()]
    else:
        # 源码树先使用同一检出的子模块，不以个人目录里未知版本的 SDK 代替。
        candidates = [root.parent / "fafu_arm_sdk", root / "vendor" / "fafu_arm_sdk"]
    for path in candidates:
        if (path / "fafu_robot_python").is_dir() and portable.sdk_path_allowed(path):
            return path.resolve()
    raise FileNotFoundError("找不到已检出的 fafu_arm_sdk。请核对 SDK 子模块或设置 arm_sdk / FAFU_ARM_SDK")


def native_filename() -> str:
    suffix = sysconfig.get_config_var("EXT_SUFFIX")
    if not suffix:
        raise RuntimeError("无法确定当前 Python 的原生扩展后缀")
    return "fafu_motor" + suffix


def sdk_files(root: Path) -> tuple[Path, ...]:
    directory = root / "fafu_robot_python"
    return tuple(directory / name for name in (native_filename(), _TRANSPORT, *(n + ".py" for n in HELPERS)))


def _loaded_transport() -> Path:
    # 仅在 _verify_modules 核对目录且临时搜索路径已生效时调用。
    from fafu_runtime import loaded_transport
    return loaded_transport()


def file_hash(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _origin(module: Any) -> Path | None:
    name = getattr(module, "__file__", None)
    return Path(name).resolve() if name else None


def _verify_modules(directory: Path, expected: dict[str, Path]) -> None:
    for name, path in expected.items():
        # 限定搜索目录。错误的 .py 替身、无 ABI 名称的扩展、旧缓存均不能借机通过。
        spec = importlib.machinery.PathFinder.find_spec(name, [str(directory)])
        loader = (importlib.machinery.ExtensionFileLoader if name == "fafu_motor"
                  else importlib.machinery.SourceFileLoader)
        if not (spec and spec.origin and isinstance(spec.loader, loader)
                and Path(spec.origin).resolve() == path and path.is_file()):
            raise RuntimeError(f"需要与当前 Python {sys.version.split()[0]} 匹配的 {path}，请检查或重编 SDK")
        if name in sys.modules and _origin(sys.modules[name]) != path:
            raise RuntimeError(f"SDK 路径不匹配 {name} 已从 {_origin(sys.modules[name])} 载入，请重启进程")


def load_sdk(root: Path | str | None = None) -> tuple[Any, Any]:
    directory = (resolve_sdk_root(root) / "fafu_robot_python").resolve()
    if not portable.sdk_path_allowed(directory):
        raise ValueError("SDK Python 目录超出安装范围")
    expected = {"fafu_motor": directory / native_filename(),
                **{name: directory / (name + ".py") for name in HELPERS}}
    with _LOAD_LOCK:
        _verify_modules(directory, expected)
        transport = directory / _TRANSPORT
        if not transport.is_file() or transport.resolve().parent != directory:
            raise RuntimeError(f"SDK 缺少安装目录内的串口库 {transport}")
        sources = {**expected, "serial": transport}
        fingerprint = {name: file_hash(path) for name, path in sources.items()}
        lookup = str(directory)
        sys.path.insert(0, lookup)
        try:
            pm = importlib.import_module("fafu_motor")
            actual = _loaded_transport()
            if actual != transport:
                raise RuntimeError(f"实际串口库来自 {actual}，预期 {transport}。请检查安装目录并重启")
            fields = importlib.import_module("fafu_feedback")
            sdk = importlib.import_module("fafu_robot_controller")
        except (ImportError, OSError) as exc:
            raise RuntimeError(f"无法载入 {expected['fafu_motor']} 及其依赖，{exc}") from exc
        finally:
            # 仅移除本次插入项。不能把 SDK 目录永久加入站控的模块搜索路径。
            for index, item in enumerate(sys.path):
                if item is lookup:
                    del sys.path[index]
                    break
        _verify_modules(directory, expected)
        if (not matches_module(pm, NATIVE_APIS) or not matches_module(sdk, PYTHON_APIS)
                or not hasattr(getattr(sdk, "FafuRobotController", None), "gripper_authorized")
                or not callable(getattr(sdk.FafuRobotController, "cached_control_feedback", None))
                or not callable(getattr(sdk.FafuRobotController, "setup_station_model", None))
                or not callable(getattr(sdk.FafuRobotController, "model_update", None))
                or not hasattr(sdk.FafuRobotController, "joint_limits_rad")
                or not callable(getattr(sdk.FafuRobotController, "validate_servo_options", None))
                or not callable(getattr(sdk.FafuRobotController, "command_torque_raw", None))
                or not callable(getattr(sdk.FafuRobotController, "checked_gripper_effort", None))
                or getattr(pm, "STATE_FIELDS", None) != _EXPECTED
                or getattr(fields, "FIELD_MASK", None) != _EXPECTED
                or getattr(fields, "FEEDBACK_MAX_AGE_MS", None) != MAX_AGE_MS
                or not callable(getattr(sdk, "require_feedback_api", None))):
            raise RuntimeError(f"SDK 反馈、控制或配置接口不匹配，请更新并重编 {pm.__file__}")
        sdk.require_feedback_api()
        if (getattr(pm, "_station_fingerprint", fingerprint) != fingerprint or
                any(file_hash(path) != fingerprint[name] for name, path in sources.items())):
            raise RuntimeError("SDK 文件在进程运行期间已更改，请重启后重试")
        pm._station_fingerprint = fingerprint
        pm._station_transport = str(actual)
        pm._station_sdk_api = sdk.SDK_API
        return pm, sdk


def sdk_identity(pm: Any) -> dict:
    hashes = getattr(pm, "_station_fingerprint", None)
    if not isinstance(hashes, dict):
        return {}
    return {"path": str(_origin(pm)), "transport": pm._station_transport, "abi": sys.implementation.cache_tag,
            "python": sys.version.split()[0], "sdk_api": pm._station_sdk_api, "feedback_api": pm.FEEDBACK_API,
            "config_api": pm.CONFIG_API, "control_api": pm.CONTROL_API, "sha256": hashes["fafu_motor"],
            "sources": dict(hashes)}


def preflight(root: Path | str | None = None, cfg: Path | str | None = None) -> dict:
    sdk = resolve_sdk_root(root)
    pm, _ = load_sdk(sdk)
    config = Path(cfg).expanduser().resolve() if cfg else sdk / "fafu_robot_python" / "robot.cfg"
    loaded = pm.RobotConfig.load(str(config))
    return {**sdk_identity(pm), "config": str(config), "config_sha256": file_hash(config),
            "motor_ids": list(loaded.motor_ids)}


if __name__ == "__main__":
    print(json.dumps(preflight(), ensure_ascii=False))
