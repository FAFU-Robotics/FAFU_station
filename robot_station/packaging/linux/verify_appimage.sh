#!/usr/bin/env bash
# 校验本机刚刚构建的便携包。只运行桌面依赖测试，不启动站控。
set -euo pipefail
PACK_DIR="$(cd -- "$(dirname -- "$0")" && pwd)"
DIST="$PACK_DIR/../../dist"
APPDIR="$DIST/FAFU_station-refactor.AppDir"
IMAGE="$DIST/FAFU_station-refactor-x86_64.AppImage"
ALLOW_NO_SDK=0
DIR_ONLY=0
while [ $# -gt 0 ]; do
  case "$1" in
    --appdir) shift; APPDIR="$1" ;;
    --image) shift; IMAGE="$1" ;;
    --dir-only) DIR_ONLY=1 ;;
    --allow-no-sdk) ALLOW_NO_SDK=1 ;;
    *) echo "unknown arg: $1" >&2; exit 1 ;;
  esac
  shift
done

APPDIR="$(realpath -e -- "$APPDIR")"
unset PYTHONPATH PYTHONHOME PYTHONSTARTUP APPIMAGE_EXTRACT_AND_RUN GI_TYPELIB_PATH
export STATION_ALLOW_LIVE_ARM=0 STATION_PORTABLE=1 STATION_INSTALL_ROOT="$APPDIR"
export PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1 STATION_CAMERA_WATCH=0 STATION_ARM_WATCH=0
die() { echo "FAIL: $*" >&2; exit 1; }
[ -x "$APPDIR/AppRun" ] || die "AppRun missing"
[ -f "$APPDIR/FAFU_station-refactor.desktop" ] || die "desktop missing"
PY="$APPDIR/runtime/python310/bin/python3"
[ -x "$PY" ] || die "bundled Python missing"
export LD_LIBRARY_PATH="$APPDIR/usr/lib:$APPDIR/runtime/python310/lib"
export FAFU_ARM_SDK="$APPDIR/app/vendor/fafu_arm_sdk"
args=(verify linux "$APPDIR/app")
if [ -f "$APPDIR/app/vendor/PUT_SDK_HERE.txt" ]; then
  [ "$DIR_ONLY" -eq 1 ] && [ "$ALLOW_NO_SDK" -eq 1 ] || die "SDK missing"
  args+=(--allow-no-sdk)
else
  compgen -G "$FAFU_ARM_SDK/fafu_robot_python/fafu_motor.cpython-310*-linux-gnu.so" >/dev/null ||
    die "Linux fafu_motor.so missing"
fi
"$PY" -I -B -X utf8 "$PACK_DIR/../stage_assets.py" "${args[@]}"
"$PY" -I -B -c "import websockets, yaml, numpy, webview; print('deps-ok')"
QT="$APPDIR/runtime/python310/lib/python3.10/site-packages/PySide6/Qt"
for lib in "$QT/libexec/QtWebEngineProcess" "$QT/plugins/platforms/libqxcb.so"; do
  links="$(ldd "$lib")"
  if grep -q 'not found' <<< "$links"; then
    grep 'not found' <<< "$links" >&2
    die "Qt WebEngine desktop requirements missing"
  fi
done
"$APPDIR/AppRun" --check-qt
if [ "$DIR_ONLY" -eq 0 ]; then
  IMAGE="$(realpath -e -- "$IMAGE")"
  # BUILD_MANIFEST.json 核实后再解出成品，严禁只测打包前目录。
  python3 -I -B "$PACK_DIR/manifest.py" verify "$IMAGE" "$APPDIR"
  python3 -I -B - "$IMAGE" "$PACK_DIR" <<'PY'
import subprocess, sys, tempfile
from pathlib import Path
image, pack = sys.argv[1:]
with tempfile.TemporaryDirectory(prefix="fafu-verify-") as tmp:
    subprocess.run([image, "--appimage-extract"], cwd=tmp, check=True, stdout=subprocess.DEVNULL)
    root = Path(tmp) / "squashfs-root"
    subprocess.run([sys.executable, "-I", "-B", pack + "/manifest.py", "verify", image, str(root)], check=True)
    subprocess.run(["bash", pack + "/verify_appimage.sh", "--dir-only", "--appdir", str(root)], check=True)
PY
elif [ "$(id -u)" -eq 0 ]; then
  echo "SKIP: root 不运行渲染进程。请以桌面普通用户复测 --check-window，不能据此验收。"
else
  "$APPDIR/AppRun" --check-window
fi
echo "verify ok"
