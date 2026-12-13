"""站控、SDK 与内存设备的离线回归。绝不扫描 SDK 示例目录。"""
from __future__ import annotations

import argparse
import os
from pathlib import Path
import runpy
import shutil
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[1]
SDK = ROOT.parent / "fafu_arm_sdk"
MODELS = runpy.run_path(str(ROOT / "packaging/stage_assets.py"))["MODELS"]
SDK_RUNNER = SDK / "fafu_robot_python/tests/run_offline.py"


def commands(suite):
    python = [sys.executable, "-B", "-X", "utf8", "-X", "faulthandler"]
    if suite in ("all", "native"):
        abi = f"cp{sys.version_info.major}{sys.version_info.minor}"
        build = SDK / "fafu_robot_cpp" / ("build_linux" if sys.platform.startswith("linux") else f"build-{abi}")
        yield "ctest", ROOT, ["ctest", "--test-dir", str(build), "-C", "Release",
                             "--output-on-failure", "-R", "^offline_", "--no-tests=error"]
    yield "preflight", ROOT, [*python, "-m", "robot_station.sdk_loader"]
    if suite in ("all", "sdk"):
        folder = SDK / "fafu_robot_python"
        for script, *args in runpy.run_path(str(SDK_RUNNER))["SDK_TESTS"]:
            yield script, folder, [*python, str(folder / "tests" / script), *args]
    if suite in ("all", "station"):
        yield "station", ROOT, [*python, "-m", "unittest", "discover", "-s", "tests", "-t", ".", "-v"]
    if suite in ("all", "job"):
        yield "job", ROOT, [*python, "scripts/check_gripper_job.py", "--offline", "--case", "all"]


def environment(directory):
    # 不继承站控自启动开关、设备参数、用户目录和旧 SDK 路径。
    env = {k: v for k, v in os.environ.items() if not k.upper().startswith(("STATION_", "FAFU_"))}
    for name in ("APPDIR", "APPIMAGE", "PYTHONOPTIMIZE"):
        env.pop(name, None)
    models = directory / "urdf"
    models.mkdir()
    for name in MODELS:
        shutil.copyfile(ROOT / "urdf" / name, models / name)
    env.update(STATION_RECORDINGS_DIR=str(directory / "recordings"), STATION_URDF_DIR=str(models),
               STATION_ALLOW_LIVE_ARM="0", STATION_ARM_WATCH="0", STATION_CAMERA_WATCH="0",
               STATION_NO_BROWSER="1", FAFU_ARM_SDK=str(SDK), PYTHONDONTWRITEBYTECODE="1", PYTHONUTF8="1",
               MPLBACKEND="Agg", MPLCONFIGDIR=str(directory / "mpl"))
    return env


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--suite", choices=("all", "native", "sdk", "station", "job"), default="all")
    parser.add_argument("--list", action="store_true", help="仅打印将要执行的命令")
    args = parser.parse_args(argv)
    if args.suite in ("all", "sdk") and not SDK_RUNNER.is_file():
        parser.error("缺少配套的 SDK 离线入口，请先核对子模块检出版本")
    if args.list:
        for label, cwd, cmd in commands(args.suite):
            print(label, cwd, cmd)
        return 0
    with tempfile.TemporaryDirectory(prefix="station-offline-") as tmp:
        env = environment(Path(tmp))
        for label, cwd, cmd in commands(args.suite):
            print(f"\n=== {label} ===", flush=True)
            try:
                code = subprocess.run(cmd, cwd=cwd, env=env).returncode
            except OSError as exc:
                print(f"启动失败 {label}，{exc}", file=sys.stderr)
                return 1
            if code:
                print(f"离线检查中止，{label} 退出码 {code}", file=sys.stderr)
                return code
    print("所选离线检查执行完毕。可选依赖的跳过项请查各组输出。")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
