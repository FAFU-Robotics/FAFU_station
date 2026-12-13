"""生成并校验 Linux 构件清单，逐块读取镜像，避免占用整包大小的内存。"""
from __future__ import annotations

import argparse
import hashlib
import json
import platform
from pathlib import Path


def sha256(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as handle:
        for chunk in iter(lambda: handle.read(1024 * 1024), b""):
            h.update(chunk)
    return h.hexdigest()


def describe(image: Path, appdir: Path) -> dict:
    if not image.is_file() or not image.stat().st_size:
        raise ValueError("AppImage 缺失或大小为零")
    app = appdir / "app"
    sdk = app / "vendor/fafu_arm_sdk/fafu_robot_python"
    native = list(sdk.glob("fafu_motor.cpython-310*-linux-gnu.so"))
    if len(native) != 1 or not (sdk / "fafu_robot_controller.py").is_file():
        raise ValueError("镜像必须带有唯一的 CPython 3.10 SDK")
    assets = json.loads((app / "BUILD_ASSETS.json").read_text(encoding="utf-8"))
    identity = assets.get("sdk_identity")
    if not isinstance(identity, dict) or identity.get("abi") != "cpython-310":
        raise ValueError("镜像缺少实载 SDK 记录")
    qt = appdir / "runtime/python310/lib/python3.10/site-packages/PySide6/Qt"
    version = (app / "VERSION").read_text(encoding="utf-8").partition("\n")[0].strip()
    if not version:
        raise ValueError("无有效版本号")
    return {
        "magic": "FAFUAPP1", "version": version, "image": image.name,
        "image_bytes": image.stat().st_size, "image_sha256": sha256(image),
        "assets_sha256": sha256(app / "BUILD_ASSETS.json"),
        "sdk_present": True, "sdk": identity, "fafu_motor": native[0].name,
        "fafu_motor_sha256": sha256(native[0]), "config_sha256": sha256(sdk / "robot.cfg"),
        "serial_sha256": sha256(sdk / "libserial_cmake.so"),
        "window_engine": "qtwebengine", "webkit_present": False,
        "renderer_sha256": sha256(qt / "libexec/QtWebEngineProcess"),
        "apprun_sha256": sha256(appdir / "AppRun"),
    }


def verify(image: Path, appdir: Path) -> None:
    raw = (image.parent / "BUILD_MANIFEST.json").read_text(encoding="utf-8")
    data = json.loads(raw)
    for key, value in describe(image, appdir).items():
        if json.dumps(data.get(key), sort_keys=True) != json.dumps(value, sort_keys=True):
            raise ValueError(f"manifest mismatch {key}")
    print("manifest-ok", data["version"], data["image_bytes"], data["window_engine"])


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("operation", choices=("create", "verify"))
    parser.add_argument("image", type=Path)
    parser.add_argument("appdir", type=Path)
    args = parser.parse_args()
    if args.operation == "verify":
        verify(args.image, args.appdir)
        return
    data = describe(args.image, args.appdir)
    data.update(uname_m=platform.machine(), glibc=" ".join(platform.libc_ver()))
    target = args.image.parent / "BUILD_MANIFEST.json"
    target.write_text(json.dumps(data, indent=2) + "\n", encoding="utf-8")
    print("Wrote", target)


if __name__ == "__main__":
    main()
