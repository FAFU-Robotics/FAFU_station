"""只导入模块和解析配置。全部用例禁止串口枚举、连接和电机命令。"""
from __future__ import annotations

import os
import shutil
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

from robot_station import sdk_loader
from robot_station.runtime import station_code_rev


class SdkIsolationTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory(prefix="SDK 中文 空格 ")
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.py = self.root / "fafu_robot_python"
        self.py.mkdir()

    def test_explicit_missing_root_never_falls_back_to_env(self):
        with patch.dict(os.environ, {"FAFU_ARM_SDK": str(self.root)}):
            with self.assertRaises(FileNotFoundError):
                sdk_loader.resolve_sdk_root(self.root / "不存在")

    def test_python_standin_rejected_without_execution(self):
        (self.py / "fafu_motor.py").write_text("raise AssertionError('loaded')", encoding="utf-8")
        with self.assertRaisesRegex(RuntimeError, "重编"):
            sdk_loader.load_sdk(self.root)

    def test_boot_rev_binds_explicit_config_extension_and_directory(self):
        config = self.root / "同名.cfg"
        original = station_code_rev(self.root, sdk_root=self.root, cfg_path=config)
        config.write_text("test", encoding="utf-8")
        configured = station_code_rev(self.root, sdk_root=self.root, cfg_path=config)
        (self.py / sdk_loader.native_filename()).write_bytes(b"test")
        updated = station_code_rev(self.root, sdk_root=self.root, cfg_path=config)
        self.assertEqual(len({original, configured, updated}), 3)

    def test_same_portable_build_in_different_mounts_has_same_boot_identity(self):
        entries = []
        for mount in ("first-mount", "second-mount"):
            app = self.root / mount / "app"
            sdk = app / "vendor" / "fafu_arm_sdk"
            folder = sdk / "fafu_robot_python"
            folder.mkdir(parents=True)
            (folder / "robot.cfg").write_bytes(b"m7")
            (folder / sdk_loader.native_filename()).write_bytes(b"private-sdk")
            entries.append((app, sdk))
        def versions():
            return [station_code_rev(app, sdk_root=sdk) for app, sdk in entries]

        # 源码开发目录仍要区分两次检出。只对受限便携目录内的 SDK 做相对化。
        with patch("robot_station.portable.is_portable", return_value=False):
            self.assertEqual(len(set(versions())), 2)
        with patch("robot_station.portable.is_portable", return_value=True), \
                patch("robot_station.portable.sdk_path_allowed", return_value=True):
            self.assertEqual(len(set(versions())), 1)
            (folder/"robot.cfg").write_bytes(b"changed")
            self.assertEqual(len(set(versions())), 2)

    def test_boot_identity_covers_new_control_modules_and_browser_code(self):
        package = self.root / "robot_station"
        versions = [station_code_rev(self.root)]
        for rel in ("adapters/extra.py", "adapters/fafu_tracik.py", "web/static/js/control-state.js",
                    "web/static/index.html"):
            path = package / rel
            path.parent.mkdir(exist_ok=True, parents=True)
            path.write_text("a", encoding="utf-8")
            versions.append(station_code_rev(self.root))
            path.write_text("b", encoding="utf-8")
            versions.append(station_code_rev(self.root))
        self.assertEqual(len(set(versions)), len(versions))

    def test_wrong_cached_path_is_rejected_before_other_imports(self):
        (self.py / sdk_loader.native_filename()).touch()
        old = SimpleNamespace(__file__=str(self.root / "stale.pyd"))
        with patch.dict(sys.modules, {"fafu_motor": old}):
            with self.assertRaisesRegex(RuntimeError, "路径不匹配"):
                sdk_loader.load_sdk(self.root)

    def native_dir(self):
        original = sdk_loader.resolve_sdk_root()
        if not sdk_loader.sdk_files(original)[0].exists():
            self.skipTest("无当前 ABI 的扩展")
        return original

    def test_preflight_str_path_version_hash_and_no_serial(self):
        path = self.native_dir()
        before = list(sys.path)
        pm, _ = sdk_loader.load_sdk(str(path))
        with patch.object(pm, "find_likely_debug_boards", side_effect=AssertionError("枚举")), \
             patch.object(pm, "HightorqueSerial", side_effect=AssertionError("连接")):
            info = sdk_loader.preflight(path)
        self.assertEqual(sys.path, before)
        self.assertEqual(info["motor_ids"], list(range(1, 8)))
        self.assertEqual(info["sha256"], sdk_loader.file_hash(Path(pm.__file__)))
        self.assertEqual(info["abi"], sys.implementation.cache_tag)
        self.assertEqual((info["feedback_api"], info["config_api"], info["control_api"]), (3, 3, 6))
        self.assertEqual(info["sdk_api"], 4)
        self.assertIn("fafu_model", info["sources"])
        self.assertEqual(Path(info["path"]).parent, path / "fafu_robot_python")
        self.assertEqual(Path(info["transport"]).parent, path / "fafu_robot_python")
        self.assertEqual(info["sources"]["serial"], sdk_loader.file_hash(Path(info["transport"])))
        self.assertIn("_toppra_worker", info["sources"])
        self.assertIn("_toppra_interp", info["sources"])

    def test_wrong_loaded_transport_is_not_an_installed_sdk(self):
        path = self.native_dir()
        sdk_loader.load_sdk(path)
        with patch.object(sdk_loader, "_loaded_transport", return_value=self.root / "old.dll", create=True):
            with self.assertRaisesRegex(RuntimeError, "串口库"):
                sdk_loader.load_sdk(path)

    def test_stale_planner_module_is_rejected(self):
        path = self.native_dir()
        sdk_loader.load_sdk(path)
        for module in ("_toppra_bridge", "_toppra_interp", "fafu_runtime", "fafu_model"):
            stale = SimpleNamespace(__file__=str(self.root / f"{module}.py"))
            with patch.dict(sys.modules, {module: stale}):
                with self.assertRaisesRegex(RuntimeError, "路径不匹配"):
                    sdk_loader.load_sdk(path)

    def test_interface_versions_must_be_exact_integers(self):
        path = self.native_dir()
        pm, sdk = sdk_loader.load_sdk(path)
        for module in (pm, sdk):
            for key in ("FEEDBACK_API", "CONFIG_API", "CONTROL_API", "SDK_API"):
                if key == "SDK_API" and module is pm:
                    continue
                with self.subTest(module=module.__name__, key=key):
                    with patch.object(module, key, float(getattr(module, key))), self.assertRaises(RuntimeError):
                        sdk_loader.load_sdk(path)

    def test_sdk_needs_grip_authorization_from_one_batch(self):
        path = self.native_dir()
        _, sdk = sdk_loader.load_sdk(path)
        with patch.object(sdk, "SDK_API", 3), self.assertRaises(RuntimeError):
            sdk_loader.load_sdk(path)
        with patch.object(sdk.FafuRobotController, "cached_control_feedback", None), self.assertRaises(RuntimeError):
            sdk_loader.load_sdk(path)

    def test_stale_binary_or_stale_cache_refused(self):
        path = self.native_dir()
        pm, _ = sdk_loader.load_sdk(path)
        for attribute, value in (("FEEDBACK_API", 2), ("CONFIG_API", 2), ("CONTROL_API", 2),
                                 ("STATE_FIELDS", {}),
                                 ("_station_fingerprint", {"fafu_motor": "old"})):
            with self.subTest(attribute=attribute), patch.object(pm, attribute, value):
                with self.assertRaises(RuntimeError):
                    sdk_loader.load_sdk(path)

    def test_separate_sdk_handles_unicode_and_detects_source_changes(self):
        root = self.native_dir()
        for origin in (*sdk_loader.sdk_files(root), root / "fafu_robot_python" / "robot.cfg"):
            if origin.is_file():
                shutil.copyfile(origin, self.py / origin.name)
        code = """
from robot_station.sdk_loader import load_sdk, preflight, resolve_sdk_root
from pathlib import Path
info=preflight()
root=resolve_sdk_root()
assert Path(info["path"]).parent.parent == root
with (root / "fafu_robot_python/fafu_feedback.py").open("a", encoding="utf8") as stream:
    stream.write("# changed")
try:
    load_sdk(root)
except RuntimeError as exc:
    assert "更改" in str(exc)
else:
    raise AssertionError("混合运行时未检出")
"""
        result = subprocess.run([sys.executable, "-B", "-X", "utf8", "-c", code],
                                env=dict(os.environ, FAFU_ARM_SDK=str(self.root), STATION_ALLOW_LIVE_ARM="0"),
                                cwd=Path(__file__).resolve().parents[1], timeout=30,
                                capture_output=True, encoding="utf-8")
        self.assertEqual(result.returncode, 0, result.stderr)


if __name__ == "__main__":
    unittest.main()
