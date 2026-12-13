"""站控要求的 SDK 接口。运行时加载和跨平台打包共用，不导入任何设备库。"""
from __future__ import annotations

FEEDBACK_API = 3
NATIVE_APIS = {"FEEDBACK_API": FEEDBACK_API, "CONFIG_API": 3, "CONTROL_API": 6}
PYTHON_APIS = {**NATIVE_APIS, "SDK_API": 4}
HELPERS = ("fafu_runtime", "fafu_feedback", "fafu_model", "fafu_robot_controller",
           "_toppra_bridge", "_toppra_interp", "_toppra_worker")


def matches_version(actual, expected: int) -> bool:
    # True、1 和 1.0 在 Python 中默认判等，加载时也要严格检查类型。
    return type(actual) is int and actual == expected


def matches_module(module, versions: dict[str, int]) -> bool:
    return all(matches_version(getattr(module, name, None), expected)
               for name, expected in versions.items())
