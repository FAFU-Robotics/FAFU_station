"""仅构造临时小包。无网络，不执行待测构件，不需要发布凭证。"""
from __future__ import annotations

import hashlib
import io
import json
import runpy
import subprocess
import sys
import tempfile
import unittest
import zipfile
from pathlib import Path
from unittest.mock import patch

from robot_station import APP_ID, APP_TITLE, __version__
from robot_station.sdk_contract import HELPERS, PYTHON_APIS
from tests.test_single_exe import bundle_bytes

ROOT = Path(__file__).resolve().parents[1]
SCRIPT = ROOT / "packaging/verify_release.py"
release = runpy.run_path(str(SCRIPT))
check = release["check_package"]


def sha(raw):
    return hashlib.sha256(raw).hexdigest()


class ReleaseIdentityTests(unittest.TestCase):
    def test_preview_name_is_consistent_across_platforms(self):
        web = ROOT / "robot_station/web/static"
        self.assertIn(f"<title>{APP_TITLE}</title>", (web / "index.html").read_text(encoding="utf-8"))
        self.assertIn(APP_TITLE, (web / "js/app.js").read_text(encoding="utf-8"))
        desktop = ROOT / "packaging/linux" / f"{APP_ID}.desktop"
        fields = desktop.read_text(encoding="utf-8").splitlines()
        self.assertIn("Name=" + APP_TITLE, fields)
        self.assertIn("Icon=" + APP_ID, fields)
        self.assertIn("X-AppImage-Name=" + APP_ID, fields)
        launcher = (ROOT / "packaging/windows/SingleFileLauncher.cs").read_text(encoding="utf-8")
        self.assertIn(f'AssemblyProduct("{APP_TITLE}")', launcher)
        self.assertIn(f'AssemblyInformationalVersion("{__version__}")', launcher)
        self.assertIn(f'Path.Combine(local, "{APP_ID}")', launcher)
        self.assertIn(APP_ID + ".exe", launcher)
        self.assertNotEqual(APP_ID, "FAFUArmStation")

    def test_preview_release_uses_both_artifacts_and_keeps_stable_download(self):
        github = ROOT.parent / ".github"
        workflow = (github / "workflows/release.yml").read_text(encoding="utf-8")
        notes = (github / "release-notes" / f"v{__version__}.md").read_text(encoding="utf-8")
        self.assertIn("prerelease: true", workflow)
        self.assertIn('make_latest: "false"', workflow)
        for _, filename, _, _ in release["PACKAGES"].values():
            self.assertIn("release-files/" + filename, workflow)
            self.assertIn(filename, notes)
        self.assertIn("git clone --branch v" + __version__ + " --recurse-submodules", notes)


class ReleaseContractTests(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.root = Path(directory.name)
        self.output = self.root / "结果"
        self.folder = {p: self.root / item[0] for p, item in release["PACKAGES"].items()}
        self.source = self.root / "arm.py"
        self.source.write_bytes(b"value = 1\n")
        self.config = self.root / "robot.cfg"
        self.config.write_bytes(b"M7\n")
        self.native = self.root / "arm.pyd"
        self.native.write_bytes(b"native\r\n")
        sdk = release["SDK_DIR"].as_posix() + "/"
        self.config_key = sdk + "robot.cfg"
        self.ext_key = sdk + release["NATIVE"]["windows"][0]
        sources = {"robot_station/arm.py": self.source, self.config_key: self.config}
        sources.update({sdk + helper + ".py": self.source for helper in HELPERS})

        def files(root, platform, sdk_root):
            yield from sources.items()
            if platform == "windows":
                yield self.ext_key, self.native

        replacement = patch.dict(check.__globals__, source_files=files)
        replacement.start()
        self.addCleanup(replacement.stop)
        self.reports = {}
        self.images = {}
        self.assets = {}
        for platform, folder in self.folder.items():
            folder.mkdir()
            _, name, prefix, magic = release["PACKAGES"][platform]
            ext, serial = release["NATIVE"][platform]
            hashes = {h: sha(b"value = 1\r\n") for h in HELPERS}
            hashes.update(fafu_motor=sha(self.native.read_bytes()), serial=sha(b"serial"))
            identity = dict(abi="cpython-310", python="3.10.15", sources=hashes,
                            sha256=hashes["fafu_motor"], config_sha256=sha(b"M7\n"),
                            **{k.lower(): v for k, v in PYTHON_APIS.items()})
            inventory = {key: sha(p.read_bytes()) for key, p in sources.items()}
            inventory.update({sdk + helper + ".py": hashes[helper] for helper in HELPERS})
            inventory.update({sdk + ext: hashes["fafu_motor"], sdk + serial: hashes["serial"],
                              "VERSION": sha(__version__.encode()),
                              "station_client.conf": sha(release["CLIENT_DEFAULTS"])})
            data = dict(sdk=True, platform=platform, files=inventory, sdk_identity=identity)
            self.assets[platform] = data
            raw = json.dumps(data).encode()
            report = {"version": __version__, "magic": magic, prefix: name, "sdk": identity,
                      "assets_sha256": sha(raw)}
            if platform == "windows":
                buf = io.BytesIO()
                with zipfile.ZipFile(buf, "w") as archive:
                    archive.writestr(r"app\BUILD_ASSETS.json", raw)
                payload = buf.getvalue()
                blob = bundle_bytes(b"MZstub", payload)
                report.update(zip_bytes=len(payload), payload_sha256=sha(payload).upper())
            else:
                blob = b"\x7fELF\x02\x01\x01\x00AI\x02linux"
                (folder / release["MANIFEST"]).write_bytes(raw)
                report.update(window_engine="qtwebengine", webkit_present=False, sdk_present=True,
                              fafu_motor=ext, fafu_motor_sha256=identity["sha256"],
                              config_sha256=identity["config_sha256"], serial_sha256=hashes["serial"],
                              renderer_sha256=sha(b"renderer"), apprun_sha256=sha(b"app"))
            report[prefix + "_bytes"] = len(blob)
            report[prefix + "_sha256"] = sha(blob).upper()
            self.images[platform] = folder / name
            self.images[platform].write_bytes(blob)
            self.reports[platform] = report
            self.save(platform, report)

    def save(self, platform, data):
        (self.folder[platform] / release["REPORT"]).write_text(json.dumps(data), encoding="utf-8-sig")

    def test_pair_matches_inputs_and_no_overwrite(self):
        release["prepare"](self.root, self.output)
        self.assertEqual(len(list(self.output.iterdir())), 5)
        for path in self.images.values():
            self.assertEqual(path.read_bytes(), (self.output / path.name).read_bytes())
            self.assertIn(sha(path.read_bytes()) + "  " + path.name, (self.output / "SHA256SUMS").read_text())
        with self.assertRaises(FileExistsError):
            release["prepare"](self.root, self.output)

    def test_old_or_ambiguous_sdk_contract(self):
        for os, report in self.reports.items():
            for key, value in (("abi", "cpython-312"), ("feedback_api", 2), ("control_api", 6.0),
                               ("sdk_api", None), ("config_api", True), ("python", "3.1.3")):
                with self.subTest(platform=os, field=key), self.assertRaises(ValueError):
                    self.save(os, {**report, "sdk": {**report["sdk"], key: value}})
                    check(os, self.folder[os])

    def test_cross_platform_or_ambiguous_manifest(self):
        for os, key, value in (("windows", "version", "1.0"), ("linux", "sdk_present", 1),
                               ("linux", "serial_sha256", sha(b"other")), ("windows", "magic", "FAFUAPP1"),
                               ("linux", "image_bytes", float(self.images["linux"].stat().st_size)),
                               ("windows", "zip_bytes", 0), ("windows", "payload_sha256", sha(b"")),
                               ("linux", "renderer_sha256", "a" * 63), ("linux", "image", "../other")):
            with self.subTest(key=key), self.assertRaises(ValueError):
                self.save(os, {**self.reports[os], key: value})
                check(os, self.folder[os])
        path = self.folder["linux"] / release["REPORT"]
        path.write_text('{"version":"old",' + json.dumps(self.reports["linux"])[1:], encoding="utf-8")
        with self.assertRaisesRegex(ValueError, "重复"):
            check("linux", self.folder["linux"])

    def test_old_code_or_model_config_refused_before_copy(self):
        self.config.write_bytes(b"old\n")
        with self.assertRaisesRegex(ValueError, "robot.cfg"):
            release["prepare"](self.root, self.output)
        self.assertFalse(self.output.exists())
        self.config.write_bytes(b"M7\n")
        self.native.write_bytes(b"native\n")
        with self.assertRaisesRegex(ValueError, "pyd"):
            check("windows", self.folder["windows"])
        self.source.write_bytes(b"value = 2\r\n")
        with self.assertRaisesRegex(ValueError, "arm.py"):
            check("linux", self.folder["linux"])

    def test_assets_are_bound_to_image_metadata_and_checkout(self):
        path = self.folder["linux"] / release["MANIFEST"]
        data = self.assets["linux"]
        original = self.reports["linux"]
        data["files"]["recordings/me.jsonl"] = sha(b"private")
        raw = json.dumps(data).encode()
        path.write_bytes(raw)
        with self.assertRaisesRegex(ValueError, "BUILD_ASSETS"):
            check("linux", self.folder["linux"])
        self.save("linux", {**original, "assets_sha256": sha(raw)})
        with self.assertRaisesRegex(ValueError, "文件集合"):
            check("linux", self.folder["linux"])

    def test_recomputed_file_digest_does_not_hide_bad_footer_or_header(self):
        for os, key, offset in (("linux", "image_sha256", 8), ("windows", "exe_sha256", -30)):
            path = self.images[os]
            damaged = bytearray(path.read_bytes())
            damaged[offset] ^= 1
            path.write_bytes(damaged)
            with self.assertRaises(ValueError):
                check(os, self.folder[os])
            self.save(os, {**self.reports[os], key: sha(damaged)})
            with self.assertRaises(ValueError):
                check(os, self.folder[os])

    def test_tag_validation_stays_active_with_optimized_python(self):
        for tag, ok in (("v" + __version__, True), ("v0.0.0", False), (__version__, False)):
            run = subprocess.run([sys.executable, "-I", "-B", "-OO", "-X", "utf8", str(SCRIPT), "--tag", tag],
                                 capture_output=True, timeout=20)
            self.assertEqual(run.returncode == 0, ok, run.stderr)
