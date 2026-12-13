#!/usr/bin/env bash
# 在实际桌面验收独立窗口。使用仿真臂和模拟相机，无需 USB。
set -euo pipefail
die() { echo "FAIL: $*" >&2; exit 1; }
skip() { echo "NOT B: $*" >&2; exit 2; }
if [[ $# -ne 1 || "$1" == "-h" || "$1" == "--help" ]]; then
  echo "bash packaging/linux/handtest_open_window.sh ./FAFU_station-refactor-x86_64.AppImage"
  exit 2
fi
if grep -qiE 'microsoft|wsl' /proc/version || [ -d /run/WSL ] || [ -n "${WSL_DISTRO_NAME:-}" ]; then
  skip "WSL is not ACCEPTANCE B. Use a physical Ubuntu desktop or Live USB."
fi
[ "$(uname -m)" = x86_64 ] && [ -n "${DISPLAY:-}${WAYLAND_DISPLAY:-}" ] || skip "需要 x86_64 图形桌面"
[ "$(id -u)" -ne 0 ] || skip "请用普通桌面用户验收"
IMAGE="$(realpath -e -- "$1")"
[ -x "$IMAGE" ] || die "请先给目标 AppImage 添加执行权限"
unset APPIMAGE_EXTRACT_AND_RUN
man="$(dirname -- "$IMAGE")/BUILD_MANIFEST.json"
if [ -f "$man" ]; then
  python3 -I -B - "$IMAGE" "$man" <<'PY'
import hashlib, json, sys
from pathlib import Path
image, manifest = map(Path, sys.argv[1:])
meta = json.loads(manifest.read_text(encoding="utf-8"))
h = hashlib.sha256()
with image.open("rb") as src:
    for chunk in iter(lambda: src.read(1024 * 1024), b""):
        h.update(chunk)
if (meta.get("magic") != "FAFUAPP1" or meta.get("image_sha256") != h.hexdigest()
        or meta.get("window_engine") != "qtwebengine" or meta.get("sdk_present") is not True):
    raise SystemExit("构件与清单不符")
PY
else
  echo "没有相邻清单，请另行核实来源和镜像摘要。"
fi
export STATION_ALLOW_LIVE_ARM=0
"$IMAGE" --appimage-extract-and-run --check-window || die "Qt WebEngine 离屏窗口失败"
# 每轮使用新日志和临时录制目录，不截断原有现场证据。
work="$(mktemp -d -t fafu-handtest.XXXXXX)"
export TEMP="$work" TMP="$work" STATION_RECORDINGS_DIR="$work/recordings"
log="$work/FAFU_station-refactor-app.log"
echo "查看本轮日志 $work"
"$IMAGE" --appimage-extract-and-run --sim-only >"$work/launch.log" 2>&1 &
pid=$!
deadline=$((SECONDS + 60))
while kill -0 "$pid" 2>/dev/null && [ "$SECONDS" -lt "$deadline" ]; do
  if grep -q 'control page rendered qtwebengine' "$log" 2>/dev/null; then
    echo "已确认独立窗口中的站控页面完成加载。请人工核对仿真臂、3D、控制权交接和关闭后重开。"
    echo "仍须在 Ubuntu 22.04 和 24.04 桌面分别验收同一份 AppImage。"
    exit 0
  fi
  sleep 1
done
tail -n 20 "$log" "$work/launch.log" >&2 || true
die "无法打开独立控制窗口或未确认页面渲染。请检查本轮日志，保留进程供排查。"
