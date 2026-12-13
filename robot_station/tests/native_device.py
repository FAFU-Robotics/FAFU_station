"""开发测试专用的原生内存串口，不能装入客户包。"""
from __future__ import annotations

import importlib.util
import sys
import sysconfig
import unittest
from unittest.mock import patch

from robot_station.adapters.fafu_arm import FafuArm, default_cfg_path
from robot_station.sdk_loader import file_hash, resolve_sdk_root


def _stream_path(sdk, platform, suffix):
    abi = f"cp{sys.version_info.major}{sys.version_info.minor}"
    cpp = sdk / "fafu_robot_cpp"
    roots = [cpp / f"build-{abi}" / "bin"]
    if platform.startswith("linux"):
        roots.insert(0, cpp / "build_linux" / "bin")
    name = "fafu_test_stream" + suffix
    for root in roots:
        for folder in (root / "Release", root):
            path = folder / name
            if path.is_file():
                return path
    raise unittest.SkipTest(f"未构建内存设备 {roots[0]}，使用 -OfflineTests 或 --offline-tests")


def load_test_stream():
    root = resolve_sdk_root()
    suffix = sysconfig.get_config_var("EXT_SUFFIX")
    path = _stream_path(root, sys.platform, suffix)
    paired = path.with_name("fafu_motor" + suffix)
    installed = root / "fafu_robot_python" / paired.name
    check_pair(paired, installed)
    return _import_device(path)


def check_pair(paired, installed):
    if not paired.is_file() or not installed.is_file() or file_hash(paired) != file_hash(installed):
        raise RuntimeError(f"内存设备和已加载的扩展不属于同一构建，请重新执行离线构建 {paired.parent}")


def _import_device(path):
    spec = importlib.util.spec_from_file_location("fafu_test_stream", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def new_arm(pm, controller, fixture):
    driver = fixture.driver
    if type(driver) is not pm.HightorqueSerial:
        raise AssertionError("驱动类型与已核对的扩展不符")

    def factory(**kwargs):
        kwargs.pop("allow_motion")
        if kwargs["auto_enable"] is not False:
            raise AssertionError("连接时不得自动使能")
        with patch.object(pm, "HightorqueSerial", return_value=driver), \
                patch.object(pm, "find_likely_debug_boards", side_effect=AssertionError("禁止枚举设备")), \
                patch.object(controller, "_pick_serial_port", return_value="memory-only"):
            return controller(**kwargs)

    return FafuArm(controller_cls=factory, required=True, allow_motion=True,
                   cfg_path=str(default_cfg_path()))
