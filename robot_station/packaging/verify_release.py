"""离线核对标签、实载 SDK 和两种构件。只读包内容，不加载包中的代码。"""
from __future__ import annotations

import argparse
import hashlib
import json
import re
import sys
import zipfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "packaging"), str(ROOT)]
try:
    from stage_assets import CLIENT_DEFAULTS, MANIFEST, NATIVE, SDK_DIR, source_files
    from robot_station import __version__, control_json
    from robot_station.sdk_contract import HELPERS, PYTHON_APIS, matches_version
finally:
    del sys.path[:2]

PACKAGES = {
    "windows": ("windows-exe", "FAFUArmStation.exe", "exe", "FAFUEXE1"),
    "linux": ("linux-appimage", "FAFUArmStation-x86_64.AppImage", "image", "FAFUAPP1"),
}
REPORT = "BUILD_MANIFEST.json"


def _expect(condition, field):
    if not condition:
        raise ValueError(f"构件校验失败，检查 {field}")


def _digest(value):
    _expect(isinstance(value, str) and re.fullmatch("[0-9a-fA-F]{64}", value), "SHA256")
    return value.lower()


def _hash(stream, size):
    digest = hashlib.sha256()
    while size:
        chunk = stream.read(min(1024 * 1024, size))
        _expect(chunk, "文件截短")
        digest.update(chunk)
        size -= len(chunk)
    return digest.hexdigest()


def _source_hashes(path):
    # 检出源码时 Git 可能转换文本换行。二进制文件只接受原始字节。
    raw = path.read_bytes()
    yield hashlib.sha256(raw).hexdigest()
    if path.suffix in (".py", ".cfg", ".md", ".css", ".js", ".html", ".txt", ".urdf", ".json", ".yaml"):
        lf = raw.replace(b"\r\n", b"\n")
        for data in (lf, lf.replace(b"\n", b"\r\n")):
            if data != raw:
                yield hashlib.sha256(data).hexdigest()


def _check_sdk(sdk):
    _expect(isinstance(sdk, dict) and sdk.get("abi") == "cpython-310"
            and re.fullmatch(r"3\.10\.\d+", str(sdk.get("python"))), "SDK ABI")
    for name, version in PYTHON_APIS.items():
        _expect(matches_version(sdk.get(name.lower()), version), name)
    sources = sdk.get("sources")
    _expect(isinstance(sources, dict) and set(sources) == {"fafu_motor", "serial", *HELPERS}, "SDK 文件")
    _expect(_digest(sdk["sha256"]) == _digest(sources["fafu_motor"]), "SDK 扩展摘要")


def _check_assets(raw, platform, report):
    _expect(hashlib.sha256(raw).hexdigest() == _digest(report["assets_sha256"]), MANIFEST)
    data = control_json.loads(raw)
    sdk = report["sdk"]
    _expect(data["platform"] == platform and data["sdk"] is True and
            json.dumps(data["sdk_identity"], sort_keys=True) == json.dumps(sdk, sort_keys=True), "实载 SDK")
    files = data["files"]
    _expect(isinstance(files, dict), "资源清单")
    expected = {"VERSION", "station_client.conf"}
    for rel, src in source_files(ROOT, platform, ROOT.parent / "fafu_arm_sdk"):
        expected.add(rel)
        _expect(_digest(files.get(rel)) in _source_hashes(src), rel)
    native, serial = NATIVE[platform]
    by_name = {name + ".py": sdk["sources"][name] for name in HELPERS}
    by_name.update({native: sdk["sha256"], serial: sdk["sources"]["serial"], "robot.cfg": sdk["config_sha256"]})
    for name, digest in by_name.items():
        rel = (SDK_DIR / name).as_posix()
        expected.add(rel)
        _expect(_digest(files.get(rel)) == _digest(digest), rel)
    _expect(set(files) == expected, "资源文件集合")
    _expect(_digest(files["station_client.conf"]) == hashlib.sha256(CLIENT_DEFAULTS).hexdigest(), "客户默认连接")
    _digest(files["VERSION"])


def _windows_assets(stream, size, report):
    length = report["zip_bytes"]
    _expect(type(length) is int and 4 < length < size - 48 and stream.read(2) == b"MZ", "ZIP 长度或启动器")
    stream.seek(-48, 2)
    footer = stream.read(48)
    _expect(footer[-8:] == b"FAFUEXE1" and int.from_bytes(footer[32:40], "little") == length, "EXE 尾部")
    stream.seek(size - 48 - length)
    _expect(stream.read(4) == b"PK\x03\x04", "ZIP 起点")
    stream.seek(-4, 1)
    _expect(_hash(stream, length) == footer[:32].hex() == _digest(report["payload_sha256"]), "ZIP 摘要")
    with zipfile.ZipFile(stream) as archive:
        entries = [i for i in archive.infolist() if i.orig_filename.replace("\\", "/") == "app/" + MANIFEST]
        _expect(len(entries) == 1, MANIFEST)
        return archive.read(entries[0])


def _linux_assets(stream, directory, report):
    _expect(stream.read(11) == b"\x7fELF\x02\x01\x01\x00AI\x02", "AppImage 文件头")
    _expect(report["sdk_present"] is True and report["fafu_motor"] == NATIVE["linux"][0], "Linux 扩展")
    _expect(report["window_engine"] == "qtwebengine" and report["webkit_present"] is False, "Linux 渲染器")
    for key in ("apprun_sha256", "renderer_sha256"):
        _digest(report[key])
    sdk = report["sdk"]
    for key, value in (("fafu_motor_sha256", sdk["sha256"]), ("config_sha256", sdk["config_sha256"]),
                       ("serial_sha256", sdk["sources"]["serial"])):
        _expect(_digest(report[key]) == _digest(value), key)
    # 构建时读 AppDir，下载构件后读随附的同一份资源清单。发布步骤不执行镜像。
    sidecar = directory / MANIFEST
    if not sidecar.exists():
        sidecar = directory / "FAFUArmStation.AppDir" / "app" / MANIFEST
    return sidecar.read_bytes()


def check_package(platform: str, directory: Path):
    _, filename, prefix, magic = PACKAGES[platform]
    raw = (directory / REPORT).read_bytes()
    report = control_json.loads(raw.decode("utf-8-sig"))
    _expect(report["version"] == __version__ and report["magic"] == magic and report[prefix] == filename,
            "版本、格式或文件名")
    _check_sdk(report.get("sdk"))
    path = directory / filename
    size = report[prefix + "_bytes"]
    _expect(type(size) is int and size == path.stat().st_size > 0, "文件长度")
    with path.open("rb") as stream:
        digest = _hash(stream, size)
        _expect(digest == _digest(report[prefix + "_sha256"]), filename)
        stream.seek(0)
        assets = (_windows_assets(stream, size, report) if platform == "windows"
                  else _linux_assets(stream, directory, report))
    _check_assets(assets, platform, report)
    return path, raw, digest


def prepare(artifacts: Path, output: Path):
    packages = {os: check_package(os, artifacts / names[0]) for os, names in PACKAGES.items()}
    output.mkdir()
    lines = []
    for platform, (path, raw, digest) in packages.items():
        # 只复制已校验的文件名和清单，复制过程中重新核对输入内容。
        with path.open("rb") as src, (output / path.name).open("xb") as dst:
            current = hashlib.sha256()
            while chunk := src.read(1024 * 1024):
                current.update(chunk)
                dst.write(chunk)
            _expect(current.hexdigest() == digest, "复制时文件已变化")
        (output / (platform + "-" + REPORT)).write_bytes(raw)
        lines.append(f"{digest}  {path.name}\n")
    (output / "SHA256SUMS").write_bytes("".join(lines).encode("ascii"))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--tag")
    parser.add_argument("--platform", choices=PACKAGES)
    parser.add_argument("--directory", type=Path)
    parser.add_argument("--artifacts", type=Path)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    if args.tag is not None and args.tag != "v" + __version__:
        parser.error("发布标签与站控版本不符")
    if args.platform or args.directory:
        if not (args.platform and args.directory) or args.artifacts or args.output:
            parser.error("单平台核对需要 --platform 和 --directory")
        path, _, digest = check_package(args.platform, args.directory)
        print(digest, path.name)
    elif args.artifacts or args.output:
        if not (args.tag and args.artifacts and args.output):
            parser.error("准备构件需要 --tag、--artifacts 和 --output")
        prepare(args.artifacts, args.output)
    elif args.tag is None:
        parser.error("请指定 --tag 或待核对的构件")
    print("核对通过", __version__)


if __name__ == "__main__":
    main()
