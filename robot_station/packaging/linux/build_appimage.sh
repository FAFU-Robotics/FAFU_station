#!/usr/bin/env bash
# Build dist/FAFU_station-refactor.AppDir and dist/FAFU_station-refactor-x86_64.AppImage
# Must run on Ubuntu 22.04 x86_64 (or the packaging/linux Docker image).
set -euo pipefail

PACK_DIR="$(cd "$(dirname "$0")" && pwd)"
REPO="$(cd "$PACK_DIR/../.." && pwd)"
OUT_DIR="${OUT_DIR:-$REPO/dist/FAFU_station-refactor.AppDir}"
CACHE="${CACHE:-$PACK_DIR/cache}"
PY_VER="${PY_VER:-3.10.15}"
STANDALONE_TAG="${STANDALONE_TAG:-20241016}"
APPIMAGETOOL_URL="${APPIMAGETOOL_URL:-https://github.com/AppImage/appimagetool/releases/download/1.9.1/appimagetool-x86_64.AppImage}"
TOOL_SHA256="ed4ce84f0d9caff66f50bcca6ff6f35aae54ce8135408b3fa33abfc3cb384eb0"
PYTHON_SHA256="3db2171e03c1a7acdc599fba583c1b92306d3788b375c9323077367af1e9d9de"
ALLOW_NO_SDK=0
SKIP_IMAGE=0
FORCE=0
# AppImages of the pack tools must not depend on host FUSE (Docker/CI).
export APPIMAGE_EXTRACT_AND_RUN=1

while [ $# -gt 0 ]; do
  case "$1" in
    --allow-no-sdk) ALLOW_NO_SDK=1 ;;
    --skip-image) SKIP_IMAGE=1 ;;
    --force) FORCE=1 ;;
    --out) shift; OUT_DIR="$1" ;;
    -h|--help)
      sed -n '2,8p' "$0"
      exit 0
      ;;
    *)
      echo "unknown arg: $1" >&2
      exit 1
      ;;
  esac
  shift
done

echo "Repo:    $REPO"
echo "AppDir:  $OUT_DIR"

fetch_url() {
  local url="$1" dest="$2"
  echo "Downloading $url"
  rm -f "$dest"
  mkdir -p "$(dirname "$dest")"
  if command -v curl >/dev/null 2>&1; then
    curl -fL --retry 5 --retry-delay 2 --connect-timeout 30 \
      -A "FAFU_station-refactor-pack/1.0" -o "$dest" "$url"
  else
    wget -U "FAFU_station-refactor-pack/1.0" -O "$dest" "$url"
  fi
  if [ ! -s "$dest" ]; then
    echo "download empty: $url" >&2
    exit 1
  fi
}

check_digest() {
  if [ "$(sha256sum -- "$1" | cut -d ' ' -f1)" != "$2" ]; then
    echo "SHA-256 mismatch $1" >&2
    exit 1
  fi
}

require_gzip() {
  local f="$1"
  local magic
  magic="$(od -An -tx1 -N2 "$f" | tr -d ' \n')"
  if [ "$magic" != "1f8b" ]; then
    echo "not gzip: $f (magic $magic)" >&2
    file "$f" >&2 || true
    head -c 240 "$f" >&2 || true
    echo >&2
    exit 1
  fi
}

find_sdk() {
  local c
  if [ -n "${FAFU_ARM_SDK:-}" ]; then
    [ -f "$FAFU_ARM_SDK/fafu_robot_python/fafu_robot_controller.py" ] || return 1
    (cd "$FAFU_ARM_SDK" && pwd)
    return 0
  fi
  for c in "$REPO/../fafu_arm_sdk" "$REPO/vendor/fafu_arm_sdk"
  do
    [ -n "$c" ] || continue
    if [ -f "$c/fafu_robot_python/fafu_robot_controller.py" ]; then
      (cd "$c" && pwd)
      return 0
    fi
  done
  return 1
}

mkdir -p "$CACHE"
if [ -L "$OUT_DIR" ]; then
  echo "AppDir cannot be a symlink" >&2
  exit 1
fi
OUT_DIR="$(realpath -m -- "$OUT_DIR")"
if [ -d "$OUT_DIR" ] && [ -n "$(find "$OUT_DIR" -maxdepth 1 -mindepth 1 -print -quit)" ]; then
  if [ "$FORCE" -ne 1 ] || [ -e "$OUT_DIR/recordings" ] || [ ! -f "$OUT_DIR/app/station_desktop.py" ] ||
     [ ! -f "$OUT_DIR/runtime/python310/bin/python3" ]; then
    echo "Use an empty output directory. --force only retires a prior AppDir without recordings." >&2
    exit 1
  fi
  previous="$(mktemp -d -- "$OUT_DIR.previous.XXXXXX")"
  mv -- "$OUT_DIR" "$previous/AppDir"
  echo "Previous build preserved: $previous/AppDir"
fi
mkdir -p "$OUT_DIR/runtime" "$OUT_DIR/app" "$OUT_DIR/usr/bin" "$OUT_DIR/usr/share/fafu"

PYDIR="$OUT_DIR/runtime/python310"
PY="$PYDIR/bin/python3"

install_python() {
  if [ -x "$PY" ] && [ "$FORCE" -eq 0 ]; then
    echo "Using existing $PY"
    return 0
  fi
  local tar="cpython-${PY_VER}+${STANDALONE_TAG}-x86_64-unknown-linux-gnu-install_only.tar.gz"
  local url="https://github.com/astral-sh/python-build-standalone/releases/download/${STANDALONE_TAG}/${tar}"
  local zip="$CACHE/$tar"
  echo "Downloading relocatable CPython $PY_VER"
  if [ ! -f "$zip" ]; then
    fetch_url "$url" "$zip"
  fi
  check_digest "$zip" "$PYTHON_SHA256"
  require_gzip "$zip"
  mkdir -p "$OUT_DIR/runtime"
  tar -xzf "$zip" -C "$OUT_DIR/runtime"
  if [ -d "$OUT_DIR/runtime/python" ] && [ ! -d "$PYDIR" ]; then
    mv "$OUT_DIR/runtime/python" "$PYDIR"
  fi
  chmod +x "$PY" 2>/dev/null || true
  if [ ! -x "$PY" ]; then
    echo "python3 missing after extract: $PYDIR" >&2
    ls -la "$OUT_DIR/runtime" >&2 || true
    ls -la "$PYDIR/bin" >&2 || true
    exit 1
  fi
}

install_python

export PYTHONNOUSERSITE=1
export PYTHONDONTWRITEBYTECODE=1
export PIP_USER=0
unset PYTHONHOME || true
export PYTHONPATH="$OUT_DIR/app"

echo "Installing pip packages into private runtime"
"$PY" -m ensurepip --upgrade >/dev/null 2>&1 || true
"$PY" -m pip install --no-warn-script-location --no-user -U pip setuptools wheel
core_req="$(mktemp)"
grep -vE '^[[:space:]]*(#|$)' "$REPO/requirements.txt" | grep -viE '^pyrealsense2' > "$core_req"
"$PY" -m pip install --no-warn-script-location --no-user -r "$core_req" numpy \
  'pybind11>=2.12,<3' 'pywebview==6.2.1'
"$PY" -m pip install --only-binary=:all: --no-user --no-compile --no-deps --force-reinstall \
  --require-hashes -r "$PACK_DIR/requirements-window.txt"
"$PY" -m pip check
rm -f "$core_req"
if ! "$PY" -m pip install --no-warn-script-location --no-user 'pyrealsense2>=2.54'; then
  echo "WARNING: pyrealsense2 not installed; camera stays mock until a cp310 Linux wheel is available"
fi

echo "Copying app"
# 以完整的 station-customer-readme-linux 标识选择用户说明，不回退到 Windows 手册。
STAGE="$PACK_DIR/../stage_assets.py"
SDK="$(find_sdk || true)"
stage_args=(stage linux "$OUT_DIR/app")
verify_args=(linux "$OUT_DIR/app")
if [ -n "$SDK" ]; then
  stage_args+=(--sdk "$SDK")
elif [ -n "${FAFU_ARM_SDK:-}" ]; then
  echo "Invalid explicit SDK." >&2
  exit 1
elif [ "$ALLOW_NO_SDK" -eq 1 ]; then
  verify_args+=(--allow-no-sdk)
fi
"$PY" -I -B -X utf8 "$STAGE" "${stage_args[@]}"

cp -f "$PACK_DIR/99-fafu-debug-board.rules" "$OUT_DIR/usr/share/fafu/99-fafu-debug-board.rules"

pkg_ver="$(cd "$OUT_DIR/app" && "$PY" -B -c 'from robot_station import __version__;print(__version__)')"
printf '%s\npacked %s\n' "$pkg_ver" "$(date -Iseconds)" > "$OUT_DIR/app/VERSION"

if [ -n "$SDK" ]; then
  echo "Building fafu_motor.so for bundled Python"
  "$PY" -c "import sys,sysconfig,pybind11; print('py', sys.executable); print(sys.version); print('inc', sysconfig.get_path('include')); print('lib', sysconfig.get_config_var('LIBDIR')); print('pybind11', pybind11.get_cmake_dir())"
  export Python3_ROOT_DIR="$(cd "$(dirname "$PY")/.." && pwd)"
  export CMAKE_PREFIX_PATH="${Python3_ROOT_DIR}${CMAKE_PREFIX_PATH:+:$CMAKE_PREFIX_PATH}"
  export LD_LIBRARY_PATH="${Python3_ROOT_DIR}/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
  export LIBRARY_PATH="${Python3_ROOT_DIR}/lib${LIBRARY_PATH:+:$LIBRARY_PATH}"
  bash "$SDK/fafu_robot_cpp/linux/build.sh" \
    --stage-module "$OUT_DIR/app/vendor/fafu_arm_sdk/fafu_robot_python" --python "$PY" --jobs 2
  so="$(ls "$OUT_DIR/app/vendor/fafu_arm_sdk/fafu_robot_python"/fafu_motor.cpython-310*-linux-gnu.so 2>/dev/null | head -n1 || true)"
  if [ -z "$so" ]; then
    echo "fafu_motor.so was not produced" >&2
    exit 1
  fi
  # 由公共清单脚本在最终目录中核对实载扩展、串口库和模型模块。
else
  if [ -n "${FAFU_ARM_SDK:-}" ] || [ -d "$OUT_DIR/app/vendor/fafu_arm_sdk" ]; then
    echo "Invalid explicit SDK or stale SDK in output." >&2
    exit 1
  fi
  echo "WARNING: fafu_arm_sdk not found"
  mkdir -p "$OUT_DIR/app/vendor"
  printf '%s\n' \
    "Place official fafu_arm_sdk here (must contain fafu_robot_python)." \
    "Live USB will not work until this folder is present and the package is rebuilt." \
    > "$OUT_DIR/app/vendor/PUT_SDK_HERE.txt"
  if [ "$ALLOW_NO_SDK" -eq 0 ]; then
    echo "Refusing customer AppImage without SDK (pass --allow-no-sdk for a sim-only AppDir)." >&2
    exit 1
  fi
fi

cp -f "$PACK_DIR/AppRun" "$OUT_DIR/AppRun"
chmod +x "$OUT_DIR/AppRun"
cp -f "$PACK_DIR/FAFU_station-refactor.desktop" "$OUT_DIR/FAFU_station-refactor.desktop"

ICON_SRC="$REPO/packaging/windows/FAFU_station-refactor.ico"
ICON_DST="$OUT_DIR/FAFU_station-refactor.png"
if command -v convert >/dev/null 2>&1 && [ -f "$ICON_SRC" ]; then
  convert "$ICON_SRC[0]" -resize 256x256 "$ICON_DST" || true
fi
if [ ! -f "$ICON_DST" ]; then
  "$PY" - "$ICON_DST" <<'PY'
import struct, zlib, sys
from pathlib import Path
path = Path(sys.argv[1])
w = h = 32
raw = bytearray()
for y in range(h):
    raw.append(0)
    for x in range(w):
        raw.extend(b"\x1a\x3a\x52")
def chunk(tag, data):
    crc = zlib.crc32(tag + data) & 0xFFFFFFFF
    return struct.pack(">I", len(data)) + tag + data + struct.pack(">I", crc)
ihdr = struct.pack(">IIBBBBB", w, h, 8, 2, 0, 0, 0)
path.write_bytes(b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", ihdr) + chunk(b"IDAT", zlib.compress(bytes(raw), 1)) + chunk(b"IEND", b""))
PY
fi

"$PY" -I -B -X utf8 "$PACK_DIR/qt_system_libs.py" "${FAFU_DESKTOP_USR:-/usr}" "$OUT_DIR/usr"
"$PY" -I -B -X utf8 "$STAGE" inventory "${verify_args[@]}"
verify=(bash "$PACK_DIR/verify_appimage.sh" --appdir "$OUT_DIR")
if [ "$SKIP_IMAGE" -eq 1 ]; then
  if [ "$ALLOW_NO_SDK" -eq 1 ]; then verify+=(--allow-no-sdk); fi
  "${verify[@]}" --dir-only
  echo "Skip AppImage wrap. AppDir at $OUT_DIR"
  exit 0
fi
if [ -f "$OUT_DIR/app/vendor/PUT_SDK_HERE.txt" ]; then
  echo "No SDK; not wrapping a customer AppImage (--allow-no-sdk requires --skip-image)" >&2
  exit 1
fi

APPIMAGETOOL="$CACHE/appimagetool-x86_64.AppImage"
if [ ! -f "$APPIMAGETOOL" ]; then
  fetch_url "$APPIMAGETOOL_URL" "$APPIMAGETOOL"
fi
check_digest "$APPIMAGETOOL" "$TOOL_SHA256"
chmod +x "$APPIMAGETOOL"
# 经校验的 Type 2 工具自带运行时。只取 SquashFS 之前的前缀，禁止封装时再下载浮动版本。
offset="$(env -u APPIMAGE_EXTRACT_AND_RUN "$APPIMAGETOOL" --appimage-offset)"
if ! [[ "$offset" =~ ^[0-9]+$ ]] || [ "$offset" -lt 64 ] ||
   [ "$(od -An -tx1 -j "$offset" -N4 "$APPIMAGETOOL" | tr -d ' \n')" != "68737173" ]; then
  echo "Invalid AppImage runtime offset" >&2
  exit 1
fi
runtime="$(mktemp)"
trap 'rm -f -- "$runtime"' EXIT
head -c "$offset" "$APPIMAGETOOL" > "$runtime"
IMAGE_OUT="${IMAGE_OUT:-$REPO/dist/FAFU_station-refactor-x86_64.AppImage}"
mkdir -p "$(dirname "$IMAGE_OUT")"
"$PY" -I -B -X utf8 "$STAGE" verify "${verify_args[@]}"
ARCH=x86_64 "$APPIMAGETOOL" --runtime-file "$runtime" \
  --mksquashfs-opt -processors --mksquashfs-opt 2 "$OUT_DIR" "$IMAGE_OUT"
echo "Wrote $IMAGE_OUT"
python3 -I -B "$PACK_DIR/manifest.py" create "$IMAGE_OUT" "$OUT_DIR"
"${verify[@]}" --image "$IMAGE_OUT"
