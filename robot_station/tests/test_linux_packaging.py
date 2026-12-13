from __future__ import annotations

import os
import unittest
from pathlib import Path
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
PACK = ROOT / "packaging" / "linux"
WORKFLOW = ROOT.parent / ".github" / "workflows" / "packaging-smoke.yml"


class LinuxPackagingFilesTests(unittest.TestCase):
    def test_missing_source_module_points_to_linux_build_script(self):
        from robot_station import linux_preflight as checks

        with (patch.dict(os.environ, {"STATION_PORTABLE": "0", "FAFU_ARM_SDK": "source"}),
              patch.object(checks, "serial_candidates", return_value=[]),
              patch.object(checks, "modemmanager_active", return_value=False),
              patch.object(checks, "udev_installed", return_value=False),
              patch.object(checks, "probe_webview", return_value=(True, "ok")),
              patch.object(checks, "probe_fafu_motor", return_value=(False, "missing ABI"))):
            result = checks.inspect()
        self.assertFalse(result.motor_ok)
        self.assertFalse(result.blockers)
        self.assertTrue(any("missing ABI" in text for text in result.warnings))
        script = "fafu_arm_sdk/fafu_robot_cpp/linux/build.sh"
        self.assertTrue((ROOT.parent / script).is_file())
        self.assertIn(f"bash {script} --module-only", result.fixes)

    def test_portable_window_requires_private_renderer_and_locales(self):
        import tempfile
        from robot_station import linux_window

        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            for name in linux_window.REQUIRED:
                file = root / name
                file.parent.mkdir(exist_ok=True, parents=True)
                file.write_bytes(b"fixture")
            renderer = root / "libexec/QtWebEngineProcess"
            if os.name == "posix":
                renderer.chmod(0o600)
                with self.assertRaisesRegex(RuntimeError, renderer.name):
                    linux_window.require_assets(root)
                renderer.chmod(0o700)
            linux_window.require_assets(root)
            for name in ("libexec/QtWebEngineProcess", "resources/icudtl.dat",
                         "translations/qtwebengine_locales/zh-CN.pak", "plugins/platforms/libqxcb.so"):
                with self.subTest(name=name):
                    path = root / name
                    old = path.read_bytes()
                    path.write_bytes(b"")
                    with self.assertRaisesRegex(RuntimeError, path.name):
                        linux_window.require_assets(root)
                    path.write_bytes(old)

    def test_portable_preflight_does_not_substitute_system_gtk(self):
        from robot_station import linux_preflight, linux_window
        with (patch("robot_station.portable.is_portable", return_value=True),
              patch.object(linux_window, "check_engine", side_effect=RuntimeError("QtWebEngineProcess")),
              patch.dict("sys.modules", {"webview": object()}),
              patch.dict(os.environ, {"DISPLAY": "", "WAYLAND_DISPLAY": ""})):
            ok, reason = linux_preflight.probe_webview()
            self.assertFalse(ok)
            self.assertIn("QtWebEngineProcess", reason)

    def test_offline_window_probe_stays_before_device_permission(self):
        script = (PACK / "AppRun").read_text(encoding="utf-8")
        block = script[script.index("--check-window"):script.index("robot_station.sdk_loader")]
        self.assertIn("robot_station.linux_window", block)
        self.assertIn("QT_QPA_PLATFORM=offscreen", block)
        self.assertLess(script.index("STATION_ALLOW_LIVE_ARM=0"), script.index("--check-window"))
        self.assertGreater(script.index("STATION_ALLOW_LIVE_ARM=1"), script.index("--check-window"))
        for name in ("--no-sandbox", "QTWEBENGINE_DISABLE_SANDBOX=1"):
            self.assertNotIn(name, script)

    def test_packaging_kit_exists(self) -> None:
        self.assertTrue((PACK / "build_appimage.sh").is_file())
        self.assertTrue((PACK / "AppRun").is_file())
        self.assertTrue((PACK / "verify_appimage.sh").is_file())
        self.assertTrue((PACK / "ACCEPTANCE.md").is_file())
        self.assertTrue((PACK / "README.md").is_file())
        self.assertTrue((PACK / "Dockerfile").is_file())
        self.assertTrue((PACK / "docker-entrypoint.sh").is_file())
        self.assertTrue((PACK / "FAFU_station-refactor.desktop").is_file())
        self.assertTrue((PACK / "qt_system_libs.py").is_file())
        self.assertTrue((PACK / "manifest.py").is_file())
        self.assertTrue((PACK / "handtest_open_window.sh").is_file())
        self.assertTrue((PACK / "99-fafu-debug-board.rules").is_file())
        self.assertTrue((PACK / "annotate_gha_log.py").is_file())
        self.assertTrue((ROOT / "robot_station" / "linux_preflight.py").is_file())
        self.assertFalse(
            (ROOT / "robot_station" / "preflight.py").is_file(),
            "Windows preflight stays in PortableLauncher.cs; Linux uses linux_preflight.py",
        )

    def test_apprun_sets_portable_env(self) -> None:
        apprun = (PACK / "AppRun").read_text(encoding="utf-8")
        for needle in (
            "STATION_PORTABLE=1",
            "STATION_INSTALL_ROOT",
            "STATION_ALLOW_LIVE_ARM=1",
            "STATION_ARM_WATCH=1",
            "STATION_CAMERA_WATCH=1",
            "PYTHONNOUSERSITE",
            "QT_API=pyside6",
            "QTWEBENGINEPROCESS_PATH",
            "--sim-only",
            "linux_preflight",
            "-m robot_station.linux_window --desktop",
            "--stop-idle",
            "FAFU_ARM_SDK",
            "STATION_URDF_DIR",
            "LD_LIBRARY_PATH",
        ):
            self.assertIn(needle, apprun)
        self.assertNotIn("setx", apprun.lower())
        self.assertNotIn("pyinstaller", apprun.lower())

    def test_build_refuses_customer_image_without_sdk(self) -> None:
        script = (PACK / "build_appimage.sh").read_text(encoding="utf-8")
        self.assertIn("PUT_SDK_HERE", script)
        self.assertIn("allow-no-sdk", script)
        self.assertIn("fafu_motor.cpython-310", script)
        self.assertIn("not wrapping a customer AppImage", script)
        self.assertNotIn("pyinstaller", script.lower())
        self.assertIn("appimagetool", script)
        self.assertIn("appimagetool/releases/download/1.9.1/", script)
        self.assertIn("qt_system_libs.py", script)
        self.assertIn("APPIMAGE_EXTRACT_AND_RUN=1", script)
        self.assertNotIn("releases/download/continuous/", script)
        self.assertIn("--runtime-file", script)
        self.assertIn("--appimage-offset", script)
        self.assertIn("check_digest", script)
        self.assertIn("--require-hashes", script)
        self.assertIn("manifest.py", script)
        self.assertIn("PySide6==", (PACK / "requirements-window.txt").read_text(encoding="utf-8"))
        self.assertIn("curl -fL", script)
        self.assertIn("fetch_url", script)
        self.assertIn("pybind11>=2.12,<3", script)
        docker = (PACK / "Dockerfile").read_text(encoding="utf-8")
        self.assertIn("APPIMAGE_EXTRACT_AND_RUN=1", docker)
        entry = (PACK / "docker-entrypoint.sh").read_text(encoding="utf-8")
        self.assertIn("APPIMAGE_EXTRACT_AND_RUN=1", entry)
        self.assertIn("FAFU_ARM_SDK", entry)
        self.assertIn("/src/fafu_arm_sdk", entry)
        self.assertIn("appimage-build.log", entry)

    def test_build_appimage_bat_fails_without_docker(self) -> None:
        bat = (PACK / "build_appimage.bat").read_text(encoding="utf-8")
        self.assertIn("where docker", bat)
        self.assertIn("GitHub Actions", bat)
        self.assertIn("Ubuntu 22.04", bat)
        self.assertIn("docker build", bat)
        self.assertIn("exit /b 1", bat)
        self.assertIn("packaging-smoke.yml", bat)

    def test_verify_requires_fafu_motor_and_manifest(self) -> None:
        verify = (PACK / "verify_appimage.sh").read_text(encoding="utf-8")
        staging = (PACK.parent / "stage_assets.py").read_text(encoding="utf-8")
        self.assertIn("from robot_station.sdk_loader import preflight", staging)
        self.assertIn('preflight(app / "vendor/fafu_arm_sdk")', staging)
        self.assertIn("stage_assets.py", verify)
        self.assertIn("BUILD_MANIFEST.json", verify)
        self.assertIn("manifest.py", verify)
        self.assertIn("--appimage-extract", verify)
        self.assertIn("--check-qt", verify)
        self.assertIn("--check-window", verify)
        self.assertIn("QtWebEngineProcess", verify)
        self.assertIn("libqxcb.so", verify)
        self.assertNotIn("--no-sandbox", verify)

    def test_manifest_verifies_renderer_apprun_and_native_image(self):
        import json
        import runpy
        import tempfile

        checks = runpy.run_path(str(PACK / "manifest.py"))
        with tempfile.TemporaryDirectory() as tmp:
            local = Path(tmp)
            appdir = local / "test.AppDir"
            sdk = appdir / "app/vendor/fafu_arm_sdk/fafu_robot_python"
            image = local / "test.AppImage"
            manifest = local / "BUILD_MANIFEST.json"
            renderer = appdir / "runtime/python310/lib/python3.10/site-packages/PySide6/Qt/libexec/QtWebEngineProcess"
            native = sdk / "fafu_motor.cpython-310-x86_64-linux-gnu.so"
            for item in (native, sdk / "fafu_robot_controller.py", sdk / "robot.cfg", sdk / "libserial_cmake.so",
                         appdir / "AppRun", appdir / "app/BUILD_ASSETS.json", appdir / "app/VERSION",
                         image, renderer):
                item.parent.mkdir(parents=True, exist_ok=True)
                item.write_bytes(b"demo")
            assets = appdir / "app/BUILD_ASSETS.json"
            assets.write_text(json.dumps({"sdk_identity": {"abi": "cpython-310", "sdk_api": 4}}), encoding="utf-8")
            data = checks["describe"](image, appdir)
            self.assertEqual(data["sdk"]["sdk_api"], 4)
            self.assertEqual(data["magic"], "FAFUAPP1")
            self.assertIs(data["webkit_present"], False)
            manifest.write_text(json.dumps(data), encoding="utf-8")
            checks["verify"](image, appdir)
            for item in (native, sdk / "robot.cfg", sdk / "libserial_cmake.so",
                         appdir/"AppRun", appdir/"app/BUILD_ASSETS.json", image, renderer):
                original = item.read_bytes()
                item.write_bytes(original + b" ")
                with self.assertRaisesRegex(ValueError, "manifest mismatch"):
                    checks["verify"](image, appdir)
                item.write_bytes(original)
            for key, value in (("sdk_present", 1), ("window_engine", "gtk"), ("image_bytes", "4"),
                               ("sdk", {"abi": "cpython-310", "sdk_api": 4.0})):
                manifest.write_text(json.dumps({**data, key: value}), encoding="utf-8")
                with self.assertRaisesRegex(ValueError, key):
                    checks["verify"](image, appdir)

    def test_image_build_and_release_use_the_same_desktop_dependencies(self):
        import yaml

        manifests = ("build-packages.txt", "runtime-packages.txt")
        packages = set()
        for name in manifests:
            for line in (PACK / name).read_text(encoding="ascii").splitlines():
                self.assertRegex(line, r"^[a-z][a-z0-9.+-]*$")
                self.assertNotIn(line, packages)
                packages.add(line)
        self.assertTrue({"build-essential", "cmake", "libssl-dev", "libxcb-cursor0", "patchelf"} <= packages)
        for workflow, job in [(WORKFLOW, "linux-appimage"), (WORKFLOW.with_name("release.yml"), "build-linux")]:
            tasks = yaml.safe_load(workflow.read_text(encoding="utf-8"))["jobs"][job]["steps"]
            install = next(item["run"] for item in tasks if item.get("name") == "Install pack dependencies")
            for name in manifests:
                self.assertIn(name, install)
            self.assertNotIn("webkit", install)
        docker = (PACK / "Dockerfile").read_text(encoding="utf-8")
        for name in manifests:
            self.assertIn(name, docker)

    def test_ci_builds_real_appimage(self) -> None:
        self.assertTrue(WORKFLOW.is_file())
        text = WORKFLOW.read_text(encoding="utf-8")
        self.assertIn("linux-appimage:", text)
        self.assertIn("ubuntu-22.04", text)
        self.assertIn("build_appimage.sh", text)
        self.assertIn("FAFU_ARM_SDK", text)
        self.assertIn("refusing customer AppImage", text)
        self.assertIn("upload-artifact", text)
        self.assertIn("BUILD_MANIFEST.json", text)
        self.assertIn("retention-days: 7", text)
        self.assertIn("workflow_dispatch", text)
        self.assertNotIn("Full AppImage build needs fafu_arm_sdk and is not run", text)

    def test_verify_checks_so_and_imports(self) -> None:
        verify = (PACK / "verify_appimage.sh").read_text(encoding="utf-8")
        self.assertIn("fafu_motor.cpython-310", verify)
        self.assertIn("PUT_SDK_HERE", verify)
        self.assertIn("import websockets, yaml, numpy, webview", verify)
        self.assertIn("QtWebEngineProcess", verify)
        self.assertIn("STATION_PORTABLE", verify)

    def test_desktop_and_udev(self) -> None:
        desktop = (PACK / "FAFU_station-refactor.desktop").read_text(encoding="utf-8")
        self.assertIn("Exec=AppRun", desktop)
        self.assertIn("Icon=FAFU_station-refactor", desktop)
        rules = (PACK / "99-fafu-debug-board.rules").read_text(encoding="utf-8")
        self.assertIn("fafu_debug_board", rules)
        self.assertIn("1a86", rules)
        self.assertIn("10c4", rules)

    def test_linux_customer_readme(self) -> None:
        readme = ROOT / "docs" / "客户使用说明-linux.md"
        self.assertTrue(readme.is_file())
        text = readme.read_text(encoding="utf-8")
        self.assertIn("station-customer-readme-linux", text)
        self.assertIn("AppImage", text)
        self.assertIn("recordings", text)
        build = (PACK / "build_appimage.sh").read_text(encoding="utf-8")
        self.assertIn("station-customer-readme-linux", build)
        docker = (PACK / "Dockerfile").read_text(encoding="utf-8")
        self.assertIn("ubuntu:22.04", docker)
        self.assertIn("runtime-packages.txt", docker)
        self.assertIn("libxcb-cursor0", (PACK / "runtime-packages.txt").read_text(encoding="utf-8"))
        self.assertIn("patchelf", (PACK / "build-packages.txt").read_text(encoding="ascii"))
        entry = (PACK / "docker-entrypoint.sh").read_text(encoding="utf-8")
        self.assertIn("build_appimage.sh", entry)
        self.assertIn("FAFU_ARM_SDK", entry)
        spec = (ROOT / "docs" / "SPEC.md").read_text(encoding="utf-8")
        self.assertIn("FAFU_station-refactor-x86_64.AppImage", spec)
        self.assertIn("linux_preflight", spec)
        self.assertIn("SCHED_FIFO", spec)
        self.assertIn("linux-appimage", spec)
        preflight = (ROOT / "robot_station" / "linux_preflight.py").read_text(encoding="utf-8")
        self.assertIn("probe_fafu_motor", preflight)
        self.assertIn("STATION_PORTABLE", preflight)
        arm = (ROOT / "robot_station" / "adapters" / "fafu_arm.py").read_text(encoding="utf-8")
        self.assertIn("resolve_live_serial_port", arm)
        overlay = (ROOT / "robot_station" / "vendor_fafu" / "fafu_robot_controller.py").read_text(
            encoding="utf-8"
        )
        self.assertIn("resolve_live_serial_port", overlay)
        pack_readme = (PACK / "README.md").read_text(encoding="utf-8")
        self.assertIn("GitHub Actions", pack_readme)
        self.assertIn("workflow_dispatch", pack_readme)
        self.assertIn("Jetson", pack_readme)
        accept = (PACK / "ACCEPTANCE.md").read_text(encoding="utf-8")
        self.assertIn("GHA 绿 ≠ 客户验收过", accept)
        self.assertIn("Jetson", accept)
        self.assertIn("handtest_open_window.sh", accept)
        self.assertIn("Live", accept)
        self.assertIn("仿真臂", accept)
        hand = (PACK / "handtest_open_window.sh").read_text(encoding="utf-8")
        self.assertIn("WSL is not ACCEPTANCE B", hand)
        self.assertIn("--check-window", hand)
        self.assertIn("--sim-only", hand)
        self.assertIn("control page rendered qtwebengine", hand)
        self.assertNotIn('> "$LOG"', hand)
        self.assertIn("无法打开独立控制窗口", hand)
        self.assertIn("仿真臂", hand)
        self.assertIn("FAFUAPP1", hand)
        usage = (ROOT / "docs" / "使用说明.md").read_text(encoding="utf-8")
        self.assertIn("linux-appimage", usage)
        self.assertIn("Jetson", usage)
        self.assertIn("/dev/fafu_debug_board", usage)
        live_sh = (ROOT / "启动真机.sh").read_text(encoding="utf-8")
        self.assertIn("STATION_ALLOW_LIVE_ARM=1", live_sh)
        alias = ROOT / "start_live_arm.sh"
        self.assertTrue(alias.is_file())
        self.assertIn("启动真机.sh", alias.read_text(encoding="utf-8"))
        example = (ROOT / "configs" / "station.example.yaml").read_text(encoding="utf-8")
        self.assertIn("启动真机.sh", example)


class LinuxRtDegradeTests(unittest.TestCase):
    def test_linux_rt_begin_false_on_windows(self) -> None:
        from robot_station.motion import _linux_rt_begin

        if os.name == "nt":
            self.assertFalse(_linux_rt_begin())

    def test_linux_rt_begin_permission_error_is_false(self) -> None:
        from robot_station import motion

        class FakeOs:
            name = "posix"
            SCHED_FIFO = 1

            @staticmethod
            def sched_param(prio: int) -> int:
                return prio

            @staticmethod
            def sched_setscheduler(_pid: int, _policy: int, _param: object) -> None:
                raise PermissionError("no cap_sys_nice")

        with patch.object(motion, "os", FakeOs()):
            self.assertFalse(motion._linux_rt_begin())

    def test_linux_rt_begin_missing_fifo_is_false(self) -> None:
        from robot_station import motion

        class FakeOs:
            name = "posix"

        with patch.object(motion, "os", FakeOs()):
            self.assertFalse(motion._linux_rt_begin())

    def test_motion_start_succeeds_when_rt_unavailable(self) -> None:
        from robot_station.config import StationConfig
        from robot_station.motion import MotionCore

        with patch("robot_station.motion._linux_rt_begin", return_value=False):
            core = MotionCore(StationConfig(arm="sim", open_browser=False))
            try:
                core.start()
                self.assertFalse(core._rt_armed)
            finally:
                core.stop()


if __name__ == "__main__":
    unittest.main()
