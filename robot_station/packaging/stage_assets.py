"""两种私有运行时共用用户数据隔离、资源复制和封装前校验。"""
from __future__ import annotations

import argparse
import hashlib
import json
import shutil
import subprocess
import sys
import zipfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SDK_DIR = Path("vendor/fafu_arm_sdk/fafu_robot_python")
# 只交付站控实际使用的 SDK；测试串口、示教例程和其它解释器的扩展不进入应用。
SDK_FILES = ("__init__.py", "fafu_runtime.py", "fafu_udev.py", "fafu_feedback.py", "fafu_model.py",
             "fafu_robot_controller.py", "robot.cfg",
             "_toppra_bridge.py", "_toppra_interp.py", "_toppra_worker.py")
NATIVE = {"windows": ("fafu_motor.cp310-win_amd64.pyd", "serial_cmake.dll"),
          "linux": ("fafu_motor.cpython-310-x86_64-linux-gnu.so", "libserial_cmake.so")}
MODELS = ("fafu_baseV1.urdf", "fafu_baseV1_teach.urdf", "fafu_baseV1_d405.urdf",
          "fafu_baseV2.urdf", "fafu_baseV2_onlyd405.urdf", "fafu_baseV2_onlysmy.urdf")
DOCUMENTS = ("SPEC.md", "PROGRAMMING.md", "使用说明.md", "客户使用说明.md", "客户使用说明-linux.md")
MARKERS = {"windows": "station-customer-readme", "linux": "station-customer-readme-linux"}
MANIFEST = "BUILD_ASSETS.json"
WINDOWS_LAUNCHERS = ("FAFU_station-refactor.exe", "FAFU_station-refactor.ico", "Install.bat", "Uninstall.bat",
                     "install_shortcut.vbs", "Readme.txt", "StartLive.bat", "启动真机.bat")
APP_FILES = ("run_station.py", "station_desktop.py", "requirements.txt")
CLIENT_DEFAULTS = b"HOST=127.0.0.1\nPORT=9400\nPATH=/\n"
# 只有经过审核的源文件才随包交付。缺件也必须在封装前阻止，不能只校验碰巧复制到的文件。
APPLICATION_MODULES = {
    "robot_station": (
        "__init__ __main__ action_evidence asset_io bridge cartesian config connection control_clock control_data "
        "control_json control_session control_trace diagnostics feedback feedback_view grav_urdf linux_preflight "
        "linux_window lock maintenance motion motion_transport netinfo path_geometry portable program_plan "
        "program_runner program_session programs recording replay runtime safety sdk_contract sdk_loader "
        "serial_guard service telem traj "
        "trajectory_data trajectory_playback trajectory_workspace usb_watch world"
    ),
    "robot_station/adapters": "__init__ arm arm_base camera fafu_arm fafu_dyn fafu_kin fafu_sim fafu_tracik torque_control",
    "robot_station/vendor_fafu": "fafu_robot_controller",
    "robot_station/web": "__init__ server",
}
STATIC = "robot_station/web/static/"
RESOURCES = {
    *(f"{folder}/{name}.py" for folder, names in APPLICATION_MODULES.items() for name in names.split()),
    *(STATIC + f"css/{name}.css" for name in "app theme trajectories workbench".split()),
    *(STATIC + f"js/{name}.js" for name in (
        "app arm3d cmdqueue connections control-state dialog notifications numbers overview theme "
        "trajectories workbench").split()),
    "robot_station/adapters/fafu_baseV1_kin.urdf",
    *(STATIC + name for name in ("index.html", "lab.html", "vendor/three.min.js",
                                 "meshes/urdf_visual.json", "meshes/base_link.bin",
                                 "fonts/NotoSansSC-UI.woff2", "fonts/OFL-NotoSansSC.txt", "fonts/README.txt")),
    *(STATIC + f"meshes/link{i}.bin" for i in range(1, 7)),
}


def _is_application_file(rel):
    if rel in APP_FILES or rel in RESOURCES or rel in ("README.md", "VERSION", "station_client.conf"):
        return True
    path = Path(rel)
    if path.parent.as_posix() == "docs":
        return path.name in DOCUMENTS
    if rel == "configs/station.example.yaml" or rel.startswith(("vendor/", "urdf/")):
        return True
    return False


def _copy(src, dst):
    if src.is_symlink() or not src.is_file():
        raise ValueError(f"缺失或无效的打包文件 {src}")
    dst.parent.mkdir(parents=True, exist_ok=True)
    shutil.copyfile(src, dst)


def customer_manual(folder, platform):
    marker = "<!-- " + MARKERS[platform] + " -->"
    matches = [p for p in folder.glob("*.md") if p.is_file() and
               p.read_text(encoding="utf-8-sig").partition("\n")[0].strip() == marker]
    if len(matches) != 1:
        raise ValueError(f"{platform} 需要唯一客户说明，匹配 {len(matches)} 份")
    return matches[0]


def source_files(root: Path, platform: str, sdk: Path | None):
    """复制和发布校验使用同一份 目标相对路径 → 源文件 映射。"""
    for rel in (*APP_FILES, *sorted(RESOURCES), "configs/station.example.yaml",
                *("docs/" + name for name in DOCUMENTS), *("urdf/" + name for name in MODELS)):
        if (root / rel).resolve() != root.resolve() / rel or not _is_application_file(rel):
            raise ValueError(f"源码路径不符合打包要求 {rel}")
        yield rel, root / rel
    yield "README.md", customer_manual(root / "docs", platform)
    if sdk is not None:
        # Linux 的两个动态库随后由目标解释器单独构建，不从开发树复制。
        folder = sdk / "fafu_robot_python"
        for name in SDK_FILES + (NATIVE[platform] if platform == "windows" else ()):
            if (folder / name).resolve() != sdk.resolve() / "fafu_robot_python" / name:
                raise ValueError(f"SDK 源码路径不符合打包要求 {name}")
            yield (SDK_DIR / name).as_posix(), folder / name


def stage(root: Path, app: Path, platform: str, sdk: Path | None):
    for name in ("configs", "docs", "urdf", "vendor", "robot_station", "README.md",
                 "station_client.conf", "VERSION", MANIFEST, *APP_FILES):
        target = app / name
        if target.exists() or target.is_symlink():
            raise ValueError(f"输出含旧内容 {target}，请使用新的打包目录")
    for rel, src in source_files(root, platform, sdk):
        _copy(src, app / rel)
    (app / "station_client.conf").write_bytes(CLIENT_DEFAULTS)


def _inventory(app, platform, *, allow_no_sdk):
    paths = {}
    for path in sorted(app.rglob("*")):
        name = path.relative_to(app).as_posix()
        if (path.is_symlink() or path.resolve() != app.resolve() / name
                or path.name.lower() in {"recordings", ".selected", "station.yaml", "workspace", ".git"}
                or path.suffix.lower() in {".log", ".jsonl"}):
            raise ValueError(f"包含非交付文件或外部路径 {name}")
        if path.is_file() and name != MANIFEST:
            if not _is_application_file(name):
                raise ValueError(f"应用目录中含额外文件 {name}")
            paths[name] = hashlib.sha256(path.read_bytes()).hexdigest()
    sdk_present = (app / SDK_DIR).is_dir()
    if not sdk_present and not allow_no_sdk:
        raise ValueError("缺少 SDK，不能生成真机安装包")
    expected = ({(SDK_DIR / n).as_posix() for n in SDK_FILES + NATIVE[platform]}
                if sdk_present else {"vendor/PUT_SDK_HERE.txt"})
    if expected != {p for p in paths if p.startswith("vendor/")}:
        raise ValueError("SDK 文件或 ABI 不匹配")
    if set(MODELS) != {p[5:] for p in paths if p.startswith("urdf/")}:
        raise ValueError("打包模型清单不匹配")
    if {p[5:] for p in paths if p.startswith("docs/")} != set(DOCUMENTS):
        raise ValueError("缺少交付说明")
    if (app / "station_client.conf").read_bytes() != CLIENT_DEFAULTS:
        raise ValueError("安装包不能保留个人站控窗口配置")
    if (app / "README.md").read_bytes() != customer_manual(app / "docs", platform).read_bytes():
        raise ValueError("安装目录使用说明与平台不匹配")
    for name in ("configs/station.example.yaml", *APP_FILES, *sorted(RESOURCES)):
        if name not in paths:
            raise ValueError(f"缺少站控运行文件 {name}")
    return {"platform": platform, "sdk": sdk_present, "files": paths}


def _windows_tree(root: Path):
    if {child.name for child in root.iterdir()} != {"app", "runtime", *WINDOWS_LAUNCHERS}:
        raise ValueError("便携根目录含用户文件或缺少启动文件，拒绝封装")
    for name in WINDOWS_LAUNCHERS:
        file = root / name
        if not file.is_file() or file.is_symlink() or file.resolve() != root.resolve() / name:
            raise ValueError(f"启动文件无效 {name}")
    runtime = root / "runtime"
    if (not (runtime / "python310/python.exe").is_file()
            or {child.name for child in runtime.iterdir()} != {"python310"}):
        raise ValueError("缺少私有运行时或存在其他 Python 环境")
    for path in runtime.rglob("*"):
        if (path.is_symlink() or path.name.lower() in
                {"workspace", ".selected", "recordings", ".git", "station.yaml"}
                or path.suffix.lower() in {".log", ".jsonl"}
                or (path.is_dir() and path.resolve() != root.resolve() / path.relative_to(root))):
            raise ValueError(f"私有运行时包含非交付文件 {path}")


def _same_json(first, second):
    # true、1 和 1.0 的 Python 判等结果相同，接口版本等信息需要区分类型。
    return json.dumps(first, sort_keys=True) == json.dumps(second, sort_keys=True)


def verify(app: Path, platform: str, *, create=False, allow_no_sdk=False, wrapping=False, inspect_sdk=False):
    if app.is_symlink() or app.resolve() != app.parent.resolve() / app.name:
        raise ValueError("应用目录不能是链接")
    if wrapping and platform == "windows":
        _windows_tree(app.parent)
    if (app.parent / "recordings").exists():
        raise ValueError("输出目录含用户录制，禁止封装")
    current = _inventory(app, platform, allow_no_sdk=allow_no_sdk)
    output = app / MANIFEST
    if not create:
        saved = json.loads(output.read_text(encoding="utf-8"))
        identity = saved.pop("sdk_identity", None)
        # 先检查每个文件的摘要，再加载应用和原生扩展。
        if not _same_json(saved, current):
            raise ValueError("应用文件与构建清单不一致，请重新构建")
    if current["sdk"] and inspect_sdk:
        current["sdk_identity"] = _packaged_sdk(app, platform)
    if create:
        with output.open("x", encoding="utf-8") as fp:
            json.dump(current, fp, indent=2, sort_keys=True, ensure_ascii=False)
    elif not _same_json(current.get("sdk_identity"), identity):
        raise ValueError("实载 SDK 与应用清单不符")
    return current


def _check_linux_libraries(directory: Path):
    # 只看 ldd 的间接依赖无法辨别另一个库是否静态嵌入了一份 C++ 运行库。
    for name in NATIVE["linux"]:
        metadata = subprocess.check_output(["readelf", "-d", str(directory / name)], text=True)
        if not any("(NEEDED)" in line and "[libstdc++.so.6]" in line for line in metadata.splitlines()):
            raise ValueError(f"{name} 缺少共享 C++ 运行库依赖，请配套重编两个动态库")


def _packaged_sdk(app: Path, platform: str) -> dict:
    if platform == "linux":
        _check_linux_libraries(app / SDK_DIR)
    sys.path.insert(0, str(app.resolve()))
    from robot_station.sdk_loader import preflight

    identity = preflight(app / "vendor/fafu_arm_sdk")
    return {k: identity[k] for k in ("abi", "python", "sdk_api", "feedback_api", "config_api", "control_api",
                                     "sha256", "config_sha256", "sources")}


def verify_windows_image(app: Path, exe: Path, sdk: dict | None) -> None:
    """核对带启动器的 ZIP 与刚刚检查过的整个目录；不解压也不启动程序。"""
    data = json.loads((exe.parent / "BUILD_MANIFEST.json").read_text(encoding="utf-8-sig"))
    version = (app / "VERSION").read_text(encoding="utf-8-sig").partition("\n")[0].strip()
    if not version:
        raise ValueError("无有效版本号")
    expected = {"version": version, "exe": exe.name, "sdk": sdk,
                "assets_sha256": hashlib.sha256((app / MANIFEST).read_bytes()).hexdigest().upper()}
    for key, value in expected.items():
        if key not in data or not _same_json(data[key], value):
            raise ValueError(f"构建清单与便携目录不符 {key}")

    root = app.parent
    pending = {}
    directories = set()
    for path in root.rglob("*"):
        name = path.relative_to(root).as_posix()
        if path.is_dir():
            directories.add(name + "/")
        else:
            pending[name] = path
    with zipfile.ZipFile(exe) as archive:
        for entry in archive.infolist():
            name = entry.orig_filename.replace("\\", "/")
            if name in directories and entry.file_size == 0:
                directories.remove(name)
                continue
            path = pending.pop(name, None)
            if path is None:
                raise ValueError(f"单文件包包含额外或重复文件 {name}")
            if entry.file_size != path.stat().st_size:
                raise ValueError(f"单文件包大小不符 {name}")
            with archive.open(entry) as contents, path.open("rb") as source:
                while chunk := contents.read(512 * 1024):
                    if chunk != source.read(len(chunk)):
                        raise ValueError(f"单文件包内容不符 {name}")
                if source.read(1):
                    raise ValueError(f"单文件包文件被截短 {name}")
    if pending:
        raise ValueError(f"单文件包缺少 {min(pending)}")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("command", choices=("stage", "inventory", "verify"))
    parser.add_argument("platform", choices=MARKERS)
    parser.add_argument("app", type=Path)
    parser.add_argument("--sdk", type=Path)
    parser.add_argument("--allow-no-sdk", action="store_true")
    parser.add_argument("--wrapping", action="store_true")
    parser.add_argument("--windows-exe", type=Path)
    parser.add_argument("--sdk-json", action="store_true")
    args = parser.parse_args()
    check_windows = args.command == "verify" and args.platform == "windows" and args.wrapping
    if (args.windows_exe or args.sdk_json) and not check_windows:
        parser.error("--windows-exe / --sdk-json 仅供 verify windows --wrapping 使用")
    if args.command == "stage":
        stage(ROOT, args.app, args.platform, args.sdk)
    else:
        manifest = verify(args.app, args.platform, create=args.command == "inventory",
                          allow_no_sdk=args.allow_no_sdk, wrapping=args.wrapping, inspect_sdk=True)
        sdk = manifest.get("sdk_identity")
        if args.windows_exe:
            verify_windows_image(args.app, args.windows_exe, sdk)
        if args.sdk_json:
            print(json.dumps(sdk))
            return
        if sdk:
            print("sdk-ok", sdk)
        print("已核对应用文件", len(manifest["files"]), args.platform)


if __name__ == "__main__":
    main()
