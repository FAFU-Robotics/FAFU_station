"""仅使用临时目录核对打包内容，不安装和启动客户程序。"""
import hashlib
import json
import runpy
import zipfile
import tempfile
import unittest
import warnings
from pathlib import Path
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
assets = runpy.run_path(str(ROOT / "packaging/stage_assets.py"))


class PackageAssetsTests(unittest.TestCase):
    def test_all_station_modules_are_explicitly_packaged(self):
        expected = {p.relative_to(ROOT).as_posix() for p in (ROOT / "robot_station").rglob("*.py")
                    if "__pycache__" not in p.parts}
        actual = {path for path in assets["RESOURCES"] if path.endswith(".py")}
        self.assertSetEqual(expected, actual)

    def setUp(self):
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        self.root = Path(temporary.name)
        self.app = self.root / "output/app"
        self.source = self.root / "station"
        self.sdk = self.root / "sdk"
        self.sdk_py = self.sdk / "fafu_robot_python"
        self.staged = self.app / assets["SDK_DIR"]
        for name in assets["DOCUMENTS"]:
            self.write(self.source / "docs" / name, (ROOT / "docs" / name).read_bytes())
        for name in (*assets["MODELS"], "private_load.urdf", ".selected"):
            self.write(self.source / "urdf" / name)
        for name in ("station.example.yaml", "station.yaml", "personal-backup.yml"):
            self.write(self.source / "configs" / name)
        for name in (*assets["SDK_FILES"], *assets["NATIVE"]["windows"], *assets["NATIVE"]["linux"],
                     "fafu_motor.cp38-win_amd64.pyd", "fafu_motor.cp312-win_amd64.pyd",
                     "tests/smoke_test.py", "fafu_test_stream.pyd", "recordings/operator.jsonl"):
            self.write(self.sdk_py / name)
        # 同一个源码树可能同时有旧回放缓存、操作员配置和现场测试文件。
        for name in (*assets["APP_FILES"], *assets["RESOURCES"]):
            self.write(self.source / name)
        for name in ("station_client.conf", "local.ini", "robot_station/backup.yaml",
                     "robot_station/__pycache__/old.pyc", "robot_station/replay/__pycache__/old.pyc",
                     "robot_station/web/static/debug.log", "robot_station/notes.txt",
                     "robot_station/web/static/operator.json", "robot_station/web/local.dll",
                     "robot_station/web/static/js/temp.js.bak", "robot_station/recordings/local.py"):
            self.write(self.source / name, b"private")

    @staticmethod
    def write(path, data=b"fixture"):
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes(data)

    def stage(self, platform, *, sdk=True):
        assets["stage"](self.source, self.app, platform, self.sdk if sdk else None)

    def test_shared_station_staging_omits_private_files_and_uses_loopback_defaults(self):
        for platform in ("windows", "linux"):
            with self.subTest(platform=platform):
                app = self.app.parent / platform
                assets["stage"](self.source, app, platform, self.sdk)
                self.assertEqual((app/"robot_station/web/static/js/control-state.js").read_bytes(), b"fixture")
                self.assertEqual((app/"station_client.conf").read_text(encoding="ascii").splitlines(),
                                 ["HOST=127.0.0.1", "PORT=9400", "PATH=/"])
                self.assertFalse(any(p.read_bytes() == b"private" for p in app.rglob("*") if p.is_file()))

    def test_stage_requires_every_station_resource_and_rejects_missing_source(self):
        for i, name in enumerate(("robot_station/feedback.py", "robot_station/web/static/js/app.js",
                                  "robot_station/web/static/fonts/NotoSansSC-UI.woff2",
                                  "robot_station/web/static/meshes/link4.bin")):
            with self.subTest(name=name):
                path = self.source / name
                if path.exists():
                    path.unlink()
                with self.assertRaisesRegex(ValueError, Path(name).name):
                    assets["stage"](self.source, self.app.parent / f"partial-{i}", "linux", self.sdk)
                self.write(path)

    def test_unreviewed_code_is_not_shipped(self):
        for name in ("robot_station/local_diagnostics.py", "robot_station/web/static/js/old-control.js"):
            self.write(self.source / name, b"private")
        self.stage("windows")
        self.assertFalse(any(p.read_bytes() == b"private" for p in self.app.rglob("*") if p.is_file()))
        self.write(self.app / "robot_station/local_diagnostics.py")
        with self.assertRaisesRegex(ValueError, "额外文件"):
            assets["verify"](self.app, "windows", create=True)

    def test_first_inventory_already_rejects_unintended_personal_files(self):
        self.stage("windows")
        for rel in ("configs/operator.yaml", "docs/operator-notes.md", "robot_station/test-backup.zip",
                    "robot_station/web/static/secret.json", "robot_station/old.pyc", "input.local"):
            with self.subTest(rel=rel):
                target = self.app / rel
                self.write(target)
                with self.assertRaises(ValueError):
                    assets["verify"](self.app, "windows", create=True)
                target.unlink()

    def test_wrapping_needs_a_clean_root_and_a_regular_runtime(self):
        self.stage("windows")
        assets["verify"](self.app, "windows", create=True)
        root = self.app.parent
        self.write(root/"runtime/python310/python.exe")
        for name in assets["WINDOWS_LAUNCHERS"]:
            self.write(root / name)
        assets["verify"](self.app, "windows", wrapping=True)
        for name in ("workspace/readme.txt", "notes.txt", "runtime/python310/logs/old.jsonl",
                     "runtime/python310/recordings/operator.cfg", "FAFU_station-refactor-old.exe"):
            with self.subTest(name=name):
                path = root / name
                self.write(path)
                with self.assertRaises(ValueError):
                    assets["verify"](self.app, "windows", wrapping=True)
                path.unlink()
                while path.parent not in (root, root/"runtime/python310"):
                    path.parent.rmdir()
                    path = path.parent
                assets["verify"](self.app, "windows", wrapping=True)

    def make_windows_image(self, *, sdk=True, changed=None, extra=None, omitted=None):
        self.stage("windows", sdk=sdk)
        if not sdk:
            self.write(self.app / "vendor/PUT_SDK_HERE.txt")
        self.write(self.app / "VERSION", b"1.0-test\n")
        assets["verify"](self.app, "windows", create=True, allow_no_sdk=not sdk)
        root = self.app.parent
        self.write(root / "runtime/python310/python.exe")
        for name in assets["WINDOWS_LAUNCHERS"]:
            self.write(root / name)
        assets["verify"](self.app, "windows", wrapping=True, allow_no_sdk=not sdk)
        image = self.root / "fixture.exe"
        # .NET 存档会使用反斜杠，前有启动器，后有校验尾部。
        self.write(image, b"MZ")
        with zipfile.ZipFile(image, "a", zipfile.ZIP_DEFLATED) as z:
            for path in root.rglob("*"):
                if path.is_file():
                    name = path.relative_to(root).as_posix()
                    if name != omitted:
                        z.writestr(name.replace("/", chr(92)),
                                   b"changed" if name == changed else path.read_bytes())
            if extra:
                with warnings.catch_warnings():
                    # Windows zipfile 自动将反斜杠归一化，此处特意提供重复路径。
                    warnings.filterwarnings("ignore", message="Duplicate name: .*", category=UserWarning)
                    z.writestr(extra, b"extra")
        with image.open("ab") as stream:
            stream.write(bytes(48))
        info = {"control_api": 6, "sources": {"fafu_motor": "demo"}} if sdk else None
        data = {"version": "1.0-test", "exe": image.name, "sdk": info,
                "assets_sha256": hashlib.sha256((self.app / assets["MANIFEST"]).read_bytes()).hexdigest().upper()}
        manifest = image.parent / "BUILD_MANIFEST.json"
        self.write(manifest, json.dumps(data).encode("utf-8-sig"))
        return image, manifest, data

    def test_windows_image_checks_actual_sdk_version_and_digest(self):
        image, manifest, data = self.make_windows_image()
        verify = assets["verify_windows_image"]
        verify(self.app, image, data["sdk"])
        for key, wrong in (("version", "1.0"), ("exe", "stale.exe"), ("assets_sha256", "bad"),
                           ("sdk", None), ("sdk", {**data["sdk"], "control_api": 6.0})):
            with self.subTest(key=key):
                self.write(manifest, json.dumps({**data, key: wrong}).encode())
                with self.assertRaisesRegex(ValueError, key):
                    verify(self.app, image, data["sdk"])

    def test_windows_image_without_sdk_verifies_explicit_null(self):
        image, _, _ = self.make_windows_image(sdk=False)
        assets["verify_windows_image"](self.app, image, None)

    def test_windows_image_rejects_swapped_runtime_with_matching_application(self):
        image, _, data = self.make_windows_image(changed="runtime/python310/python.exe")
        with self.assertRaisesRegex(ValueError, "python.exe"):
            assets["verify_windows_image"](self.app, image, data["sdk"])

    def test_windows_image_rejects_extra_file(self):
        image, _, data = self.make_windows_image(extra="app/recordings/old.jsonl")
        with self.assertRaisesRegex(ValueError, "old.jsonl"):
            assets["verify_windows_image"](self.app, image, data["sdk"])

    def test_windows_image_rejects_duplicate_path(self):
        image, _, data = self.make_windows_image(extra="app/VERSION")
        with self.assertRaisesRegex(ValueError, "VERSION"):
            assets["verify_windows_image"](self.app, image, data["sdk"])

    def test_windows_image_rejects_missing_launcher(self):
        image, _, data = self.make_windows_image(omitted="FAFU_station-refactor.exe")
        with self.assertRaisesRegex(ValueError, "FAFU_station-refactor.exe"):
            assets["verify_windows_image"](self.app, image, data["sdk"])

    def test_inventory_matches_loaded_code_after_checking_files(self):
        self.stage("windows")
        identity = {"sdk_api": 4, "control_api": 6}
        with patch.dict(assets["verify"].__globals__, {"_packaged_sdk": lambda *args: dict(identity)}):
            verify = assets["verify"]
            verify(self.app, "windows", create=True, inspect_sdk=True)
            self.assertEqual(verify(self.app, "windows", inspect_sdk=True)["sdk_identity"], identity)
            identity["control_api"] = 6.
            with self.assertRaisesRegex(ValueError, "SDK"):
                verify(self.app, "windows", inspect_sdk=True)
        self.write(self.staged/"fafu_model.py", b"replacement")
        with patch.dict(assets["verify"].__globals__, {"_packaged_sdk": self.fail}):
            with self.assertRaisesRegex(ValueError, "清单"):
                verify(self.app, "windows", inspect_sdk=True)

    def test_both_linux_libraries_must_directly_link_shared_cpp_runtime(self):
        check = assets["_check_linux_libraries"]
        dynamic = " 0x1 (NEEDED) Shared library: [libstdc++.so.6]"
        wrong = " 0x1 (NEEDED) Shared library: [libserial_cmake.so]"
        for order in ([dynamic, wrong], [wrong, dynamic]):
            with patch("subprocess.check_output", side_effect=order):
                with self.assertRaisesRegex(ValueError, "共享"):
                    check(self.staged)
        with patch("subprocess.check_output", return_value=dynamic) as read:
            check(self.staged)
        self.assertEqual([Path(c.args[0][2]).name for c in read.call_args_list], list(assets["NATIVE"]["linux"]))

    def test_windows_takes_one_abi_and_exact_manual(self):
        self.stage("windows")
        staged = {p.name for p in self.staged.iterdir()}
        self.assertEqual(staged, set(assets["SDK_FILES"] + assets["NATIVE"]["windows"]))
        self.assertEqual((self.app/"README.md").read_bytes(), (ROOT/"docs/客户使用说明.md").read_bytes())
        self.assertEqual({p.name for p in (self.app/"configs").iterdir()}, {"station.example.yaml"})
        self.assertEqual({p.name for p in (self.app/"urdf").iterdir()}, set(assets["MODELS"]))
        manifest = assets["verify"](self.app, "windows", create=True)
        self.assertEqual(assets["verify"](self.app, "windows"), manifest)
        with self.assertRaisesRegex(ValueError, "旧内容"):
            self.stage("windows")

    def test_linux_never_reuses_developer_binary(self):
        self.stage("linux")
        self.assertEqual({p.name for p in self.staged.iterdir()}, set(assets["SDK_FILES"]))
        self.assertEqual((self.app/"README.md").read_bytes(), (ROOT/"docs/客户使用说明-linux.md").read_bytes())
        with self.assertRaisesRegex(ValueError, "ABI"):
            assets["verify"](self.app, "linux", create=True)
        for name in assets["NATIVE"]["linux"]:
            self.write(self.staged / name)
        assets["verify"](self.app, "linux", create=True)
        self.write(self.staged/"robot.cfg", b"changed")
        with self.assertRaisesRegex(ValueError, "清单"):
            assets["verify"](self.app, "linux")

    def test_unknown_artifacts_block_wrapping(self):
        self.stage("windows")
        assets["verify"](self.app, "windows", create=True)
        for name in ("recordings/activity.jsonl", "app/urdf/.selected", "app/configs/station.yaml",
                     "app/robot_station/debug.log", "app/robot_station/old.py", "app/vendor/fafu_test_stream.pyd"):
            with self.subTest(name=name):
                path = self.app.parent / name
                self.write(path)
                with self.assertRaises(ValueError):
                    assets["verify"](self.app, "windows")
                path.unlink()
                if path.parent.name == "recordings":
                    path.parent.rmdir()
                assets["verify"](self.app, "windows")

    def test_missing_or_duplicate_manual_cannot_default_to_other_platform(self):
        folder = self.source/"docs"
        text = (folder/"客户使用说明.md").read_bytes()
        (folder/"客户使用说明.md").unlink()
        with self.assertRaisesRegex(ValueError, "唯一客户说明"):
            assets["customer_manual"](folder, "windows")
        for name in ("A.md", "B.md"):
            self.write(folder/name, text)
        with self.assertRaisesRegex(ValueError, "唯一客户说明"):
            assets["customer_manual"](folder, "windows")

    def test_sim_only_output_cannot_claim_live_sdk(self):
        self.stage("windows", sdk=False)
        self.write(self.app / "vendor/PUT_SDK_HERE.txt")
        with self.assertRaisesRegex(ValueError, "SDK"):
            assets["verify"](self.app, "windows", create=True)
        manifest = assets["verify"](self.app, "windows", create=True, allow_no_sdk=True)
        self.assertFalse(manifest["sdk"])
        with self.assertRaisesRegex(ValueError, "SDK"):
            assets["verify"](self.app, "windows")
