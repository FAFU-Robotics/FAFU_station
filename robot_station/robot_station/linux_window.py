"""Linux 便携窗口。离线检查使用固定的内存网页，不加载站控或设备。"""
from __future__ import annotations

import os
import sys
import tempfile
import threading
import time
from pathlib import Path

REQUIRED = (
    "libexec/QtWebEngineProcess", "lib/libQt6WebEngineCore.so.6",
    "plugins/platforms/libqxcb.so", "plugins/platforms/libqoffscreen.so",
    "resources/icudtl.dat", "resources/qtwebengine_resources.pak",
    "resources/qtwebengine_resources_100p.pak", "resources/qtwebengine_resources_200p.pak",
    "resources/v8_context_snapshot.bin", "translations/qtwebengine_locales/zh-CN.pak",
    "translations/qtwebengine_locales/en-US.pak",
)


def require_assets(qt: Path) -> None:
    for name in REQUIRED:
        path = qt / name
        if (not path.is_file() or not path.stat().st_size or not path.resolve().is_relative_to(qt.resolve())
                or (name.startswith("libexec/") and not os.access(path, os.X_OK))):
            raise RuntimeError(f"便携窗口缺少可用文件 {name}")


def check_engine() -> str:
    """仅导入并核对路径。允许在无图形会话的环境中执行。"""
    from .portable import install_root

    root = install_root()
    if root is None:
        raise RuntimeError("未找到便携版私有运行时")
    qt = root / "runtime/python310/lib/python3.10/site-packages/PySide6/Qt"
    require_assets(qt)
    os.environ["QT_API"] = "pyside6"
    from PySide6.QtCore import QLibraryInfo, qVersion

    if Path(QLibraryInfo.path(QLibraryInfo.LibraryExecutablesPath)).resolve() != (qt / "libexec").resolve():
        raise RuntimeError("Qt 窗口组件与便携包不匹配")
    from webview.platforms import qt as backend

    if backend.renderer != "qtwebengine":
        raise RuntimeError("未找到 Qt WebEngine 后端")
    return f"Qt WebEngine {qVersion()}"


class _Echo:
    def echo(self, text: str) -> str:
        return "OK/" + text


def check_window() -> None:
    """实际启动渲染进程，用 JS → Python → DOM 验证明细，外部 timeout 限时。"""
    if os.environ.get("STATION_ALLOW_LIVE_ARM") != "0" or os.environ.get("QT_QPA_PLATFORM") != "offscreen":
        raise RuntimeError("仅支持离屏且禁止真机的检查环境")
    print(check_engine(), flush=True)
    import webview

    passed = threading.Event()

    def loaded(win):
        try:
            if not win.events.loaded.wait(18) or webview.renderer != "qtwebengine":
                return
            # 在页面上读取结果，避免把没有返回值的 Promise 序列化交给 Qt。
            win.evaluate_js(
                "window.pywebview.api.echo('probe').then(value => {document.title = value}); true"
            )
            for _ in range(60):
                if win.evaluate_js("document.title") == "OK/probe":
                    passed.set()
                    return
                time.sleep(0.1)
        finally:
            win.destroy()

    window = webview.create_window(
        "离线检查", html="<html><head><title>probe</title></head><body>FAFU</body></html>",
        js_api=_Echo(), width=440, height=260,
    )
    with tempfile.TemporaryDirectory() as storage:
        webview.start(loaded, window, gui="qt", private_mode=True, storage_path=storage)
    if not passed.is_set():
        raise RuntimeError("Qt 本地页面或 Python 回显未完成")
    print("qt-webengine-ok", flush=True)


if __name__ == "__main__":
    if sys.argv[1:2] == ["--desktop"]:
        from .portable import supervise_desktop

        raise SystemExit(supervise_desktop(Path(__file__).resolve().parents[1] / "station_desktop.py", sys.argv[2:]))
    if sys.argv[1:] == ["--render"]:
        check_window()
    elif len(sys.argv) == 1:
        print(check_engine())
    else:
        raise SystemExit("仅支持无参数检查或 --render")
