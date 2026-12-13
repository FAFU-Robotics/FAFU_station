#!/usr/bin/env python3
"""PC 宿主窗口：拉起本机站控，再用独立应用窗口打开，不走系统浏览器。"""

from __future__ import annotations

import argparse
import html
import http.client
import os
import shutil
import subprocess
import sys
import threading
import time
from urllib.parse import quote
from pathlib import Path

from robot_station import APP_TITLE

HERE = Path(__file__).resolve().parent
CONF = HERE / "station_client.conf"
DEFAULT_PORT = 9400
DEFAULT_PATH = "/"
WAIT_S = 25.0
LOG_DIR = Path(
    os.environ.get("TEMP")
    or os.environ.get("TMP")
    or os.environ.get("XDG_CACHE_HOME")
    or (str(Path.home() / ".cache") if os.name != "nt" else str(HERE))
)
LOG = LOG_DIR / "FAFU_station-refactor-app.log"
HOST_LOG = LOG_DIR / "FAFU_station-refactor-host.log"

_PAGE_CSS = """
  html, body {{
    margin: 0; min-height: 100%;
    background: #0a1016; color: #e8eef5;
    font: 15px/1.5 "Segoe UI", "PingFang SC", "Microsoft YaHei", sans-serif;
  }}
  .box {{
    max-width: 520px; margin: 12vh auto; padding: 28px 26px;
    background: #141d27; border: 1px solid #243140; border-radius: 16px;
  }}
  h1 {{ margin: 0 0 8px; font-size: 20px; }}
  p {{ color: #8b9aab; }}
  button {{
    margin-top: 16px; width: 100%; padding: 10px 12px; border-radius: 8px;
    border: 1px solid #2d6f8f; background: #123346; color: #d7f3ff;
    font: inherit; cursor: pointer;
  }}
"""

_LOADING_HTML = """<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="utf-8"/>
<title>""" + html.escape(APP_TITLE) + """</title>
<style>""" + _PAGE_CSS + """</style>
</head>
<body>
  <div class="box">
    <h1>正在启动 FAFU_station 重构预览版</h1>
    <p>目标：<code>{url}</code></p>
    <p>正在核对本机服务。请在控制页确认连接目标及使能状态。</p>
    <p>日志：%TEMP%\\FAFU_station-refactor-app.log</p>
    <!-- host={host} port={port} -->
  </div>
</body>
</html>
"""

_OFFLINE_HTML = """<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="utf-8"/>
<title>""" + html.escape(APP_TITLE) + """</title>
<style>""" + _PAGE_CSS + """</style>
</head>
<body>
  <div class="box">
    <h1>本机站控未启动</h1>
    <p>目标：<code>{url}</code></p>
    <p>日志：%TEMP%\\FAFU_station-refactor-app.log</p>
    <button onclick="retry()">重新连接</button>
    <!-- host={host} -->
  </div>
  <script>
    function retry() {{
      if (window.pywebview && window.pywebview.api) {{
        window.pywebview.api.reconnect('127.0.0.1', '{port}');
      }}
    }}
  </script>
</body>
</html>
"""


def _log(msg: str) -> None:
    line = time.strftime("%H:%M:%S ") + msg
    try:
        with LOG.open("a", encoding="utf-8") as fh:
            fh.write(line + "\n")
    except OSError:
        pass


def _alert(text: str, title: str = APP_TITLE) -> None:
    _log(text)
    if os.name == "nt":
        try:
            import ctypes

            ctypes.windll.user32.MessageBoxW(0, text, title, 0x10)
            return
        except Exception:
            pass
    zenity = shutil.which("zenity")
    if zenity:
        try:
            subprocess.run(
                [zenity, "--error", f"--title={title}", "--width=480", f"--text={text}"],
                timeout=180,
                check=False,
            )
            return
        except (OSError, subprocess.TimeoutExpired):
            pass
    print(text, file=sys.stderr)


def _repo_root() -> Path:
    here = Path(__file__).resolve().parent
    if (here / "run_station.py").is_file():
        return here
    parent = here.parent
    if (parent / "run_station.py").is_file():
        return parent
    return here


def _load_conf(path: Path) -> dict[str, str]:
    data: dict[str, str] = {}
    if not path.is_file():
        return data
    with path.open("r", encoding="utf-8-sig") as fh:
        for i, raw in enumerate(fh, 1):
            line = raw.strip()
            if not line or line.startswith("#"):
                continue
            key, sep, value = line.partition("=")
            key = key.strip()
            if key not in ("HOST", "PORT", "PATH") or key in data or not sep or not value.strip():
                raise ValueError(f"窗口配置第 {i} 行字段无效或重复")
            data[key] = value.strip()
    return data


def _norm_path(path: str) -> str:
    raw = (path or DEFAULT_PATH).strip() or DEFAULT_PATH
    if raw.startswith("//") or "\\" in raw or any(ord(c) < 32 for c in raw):
        raise ValueError("窗口页面必须为本机相对路径")
    return quote(raw if raw.startswith("/") else "/" + raw, safe="/?&=_%+#:@~-")


def _make_url(host: str, port: int, path: str) -> str:
    return f"http://{host}:{int(port)}{_norm_path(path)}"


def _port_open(host: str, port: int, timeout: float = 0.35, *, http=False) -> bool:
    from robot_station.lock import port_open

    return bool(host) and port_open(port, host, http=http, timeout=timeout)


def _wait_ready(host: str, port: int, timeout_s: float, proc: subprocess.Popen | None = None) -> bool:
    if not host:
        return False
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        if proc is not None and proc.poll() is not None:
            _log(f"host exited {proc.returncode} before :{port} listened")
            return False
        if _port_open(host, port, http=True) and _station_http_ok(port):
            return True
        time.sleep(0.3)
    return False


def _python_exe() -> str:
    exe = Path(sys.executable)
    if exe.name.lower() == "pythonw.exe":
        alt = exe.with_name("python.exe")
        if alt.is_file():
            return str(alt)
    return str(exe)


def _has_pinocchio() -> bool:
    try:
        import pinocchio  # noqa: F401
    except Exception:
        return False
    return True


def _live_arm_wanted() -> bool:
    from robot_station.serial_guard import live_serial_allowed

    return live_serial_allowed()


def _desktop_config(port: int | None = None):
    from robot_station.config import load_config

    live = _live_arm_wanted()
    if os.environ.get("STATION_DESKTOP_SIM_ONLY") == "1":
        cfg = load_config().for_launch(host="127.0.0.1", port=port, arm="sim", camera="mock")
        if live or cfg.arm_allow_motion or cfg.arm_connect_on_start or cfg.arm_watch or cfg.camera_watch:
            raise ValueError("仿真验收禁止真机授权、自动连接和设备热插拔监测")
        return cfg
    return load_config().for_launch(
        host="127.0.0.1", port=port, arm="fafu" if live else None,
        allow_motion=live, camera="auto" if live else None, arm_watch=live, camera_watch=live,
    )


def _station_info(port: int) -> dict:
    """直连本机，不经系统代理，也不跟随重定向。"""
    from robot_station.control_json import loads

    conn = http.client.HTTPConnection("127.0.0.1", int(port), timeout=0.8)
    try:
        conn.request("GET", "/api/info", headers={"Connection": "close"})
        with conn.getresponse() as resp:
            if resp.status != 200:
                return {}
            raw = resp.read(65537)
            if len(raw) > 65536:
                return {}
            data = loads(raw)
    except (http.client.HTTPException, OSError, ValueError, RecursionError):
        return {}
    finally:
        conn.close()
    return data if isinstance(data, dict) else {}


def _running_code_matches(port: int, *, info=None, cfg=None) -> bool:
    """只采信运动启动时冻结的 boot_rev，不能用运行期间从磁盘重算的版本替代。"""
    from robot_station.runtime import station_code_rev

    if info is None:
        info = _station_info(port)
    boot = info.get("boot_rev")
    if not isinstance(boot, str) or not boot:
        return False
    try:
        cfg = cfg or _desktop_config(port)
        disk = station_code_rev(_repo_root(), sdk_root=cfg.arm_sdk, cfg_path=cfg.arm_cfg)
    except (OSError, ValueError, RuntimeError):
        return False
    return boot == disk


def _existing_live_station_ok(info: dict) -> bool:
    # 许可属于当前运动进程。操作员可以已切到仿真，不能为恢复窗口擅自切换设备。
    return info.get("arm_allow_motion") is True and info.get("live_serial_allowed") is True


def _motion_up() -> bool:
    try:
        cfg = _desktop_config()
        return _port_open(cfg.motion_host, cfg.motion_port)
    except (OSError, ValueError):
        return False


def _station_http_ok(port: int) -> bool:
    """首次启动、窗口复用、网页补启和重连共享此判据。"""
    if not _motion_up():
        return False
    try:
        cfg = _desktop_config(port)
        info = _station_info(port)
        return (
            info.get("ok") is True and type(info.get("http_port")) is int
            and info["http_port"] == port and info.get("robot_id") == cfg.robot_id
            and info.get("motion_config_rev") == cfg.motion_hash()
            and (_existing_live_station_ok(info) if _live_arm_wanted() else
                 info.get("arm_allow_motion") is False and info.get("live_serial_allowed") is False)
            and _running_code_matches(port, info=info, cfg=cfg)
        )
    except (OSError, ValueError, RuntimeError):
        return False


def _station_should_outlive_window() -> bool:
    """Live motion must keep 100 Hz hold; the window is only a viewer."""
    return _live_arm_wanted() or _motion_up()


def _spawn_local_station(web_only: bool = False, *, port: int = DEFAULT_PORT) -> subprocess.Popen | None:
    root = _repo_root()
    run_py = root / "run_station.py"
    if not run_py.is_file():
        return None
    try:
        from robot_station.portable import bundle_child_options, child_env

        cfg = _desktop_config(port)
        env = child_env(root)
        bundle_options = bundle_child_options()
        cmd = [_python_exe(), "-B", str(run_py), "--no-browser", "--host", cfg.listen_host,
               "--port", str(port), "--expected-motion-config", cfg.motion_hash()]
    except (ImportError, OSError, ValueError, RuntimeError) as exc:
        _log(f"无法确定站控配置或私有运行时，已取消启动 {exc}")
        return None
    if web_only:
        cmd.append("--web-only")
    live = _live_arm_wanted()
    if live:
        cmd.extend(["--arm", "fafu", "--allow-motion", "--camera", "auto"])
        env["STATION_ARM_WATCH"] = "1"
        env["STATION_CAMERA_WATCH"] = "1"
    elif os.environ.get("STATION_DESKTOP_SIM_ONLY") == "1":
        cmd.extend(["--arm", "sim", "--camera", "mock"])
    log_fh = None
    try:
        log_fh = HOST_LOG.open("a", encoding="utf-8")
    except OSError:
        log_fh = subprocess.DEVNULL
    kwargs: dict = {
        "cwd": str(root),
        "env": env,
        "stdout": log_fh,
        "stderr": subprocess.STDOUT,
        **bundle_options,
    }
    if os.name == "nt":
        # 纯仿真留在父作业内。受限的 Windows 作业可能拒绝子进程脱离。
        # 真机控制不能随桌面窗口退出，保留独立启动要求，失败时不降级重试。
        flags = subprocess.CREATE_NEW_PROCESS_GROUP | subprocess.CREATE_NO_WINDOW
        if live or cfg.arm_allow_motion or cfg.arm not in ("sim", "mock"):
            flags |= subprocess.CREATE_BREAKAWAY_FROM_JOB
        kwargs["creationflags"] = flags
    else:
        kwargs["start_new_session"] = True
    _log("spawn " + " ".join(cmd))
    try:
        return subprocess.Popen(cmd, **kwargs)
    except OSError as exc:
        _log(f"无法启动站控子进程 {exc}")
        return None
    finally:
        if log_fh != subprocess.DEVNULL:
            log_fh.close()


def _spawn_and_wait(port: int, *, web_only: bool) -> tuple[bool, subprocess.Popen | None]:
    proc = _spawn_local_station(web_only=web_only, port=port)
    if proc is not None and _wait_ready("127.0.0.1", port, WAIT_S, proc):
        return True, proc
    _log("未核实站控启动结果，保留已有进程")
    return False, None


def _select_station(port: int, *, wait: bool) -> tuple[bool, subprocess.Popen | None]:
    """桌面只附着同版站控或补缺失网页，不为替换代码、模型或依赖抢占设备。"""
    if _port_open("127.0.0.1", port, http=True):
        if not _station_http_ok(port):
            _log(f"existing :{port} has no matching motion identity, never replace while motion")
            return False, None
        if _live_arm_wanted() and _has_pinocchio() and not _station_info(port).get("dyn_ready"):
            _log("dyn_ready=false, keep the current station and its selected model")
        _log(f"attach existing :{port}")
        return True, None
    motion_up = _motion_up()
    if motion_up:
        _log(f"port {port} down, motion still up, request web-only (do not kill arm)")
    if wait:
        return _spawn_and_wait(port, web_only=motion_up)
    return False, _spawn_local_station(web_only=motion_up, port=port)


def _ensure_local_station(port: int) -> tuple[bool, subprocess.Popen | None]:
    return _select_station(port, wait=True)


def _kickoff_local_station(port: int) -> tuple[bool, subprocess.Popen | None]:
    return _select_station(port, wait=False)


def _guard_web(
    window,
    host: str,
    port: int,
    path: str,
    halt: threading.Event,
    state: dict,
) -> None:
    """While the window is open: if 9400 dies and 9470 lives, only respawn the web process."""
    misses = 0
    while not halt.wait(1.5):
        listening = _port_open(host, port, http=True)
        if listening:
            misses = 0
            if state.get("offline"):
                if not _station_http_ok(port):
                    continue
                try:
                    window.load_url(_make_url(host, port, path))
                    state["offline"] = False
                    _log("web restored, reloaded window")
                except Exception as exc:
                    _log(f"reload after web restore failed: {exc}")
            continue
        if not _motion_up():
            misses = 0
            continue
        misses += 1
        if misses < 2:
            continue
        _log("web lost, motion still up; respawn web-only")
        ok, _proc = _spawn_and_wait(port, web_only=True)
        if not ok:
            continue
        misses = 0
        if state.get("offline"):
            try:
                window.load_url(_make_url(host, port, path))
                state["offline"] = False
            except Exception as exc:
                _log(f"reload after web restore failed: {exc}")


class _Api:
    def __init__(self, window_holder: dict, path: str, port: int) -> None:
        self._holder = window_holder
        self._path = path
        self._port = port

    def reconnect(self, host: str, port: str) -> None:
        if not isinstance(host, str) or not isinstance(port, str) or not port.isdecimal() or len(port) > 5:
            return
        port_i = int(port)
        if host not in ("127.0.0.1", "localhost") or port_i != self._port:
            return
        ready, _proc = _ensure_local_station(port_i)
        window = self._holder.get("window")
        if window is None:
            return
        url = _make_url(host, port_i, self._path)
        if ready:
            window.load_url(url)
        else:
            window.load_html(_OFFLINE_HTML.format(url=html.escape(url), host=host, port=port_i))


def _app_profile_dir() -> Path:
    if os.name == "nt":
        base = os.environ.get("LOCALAPPDATA") or str(Path.home() / "AppData" / "Local")
        return Path(base) / "FAFU_station-refactorWeb"
    return Path(os.environ.get("XDG_CACHE_HOME") or (Path.home() / ".cache")) / "FAFU_station-refactor-app"


def _windows_browser_exes() -> list[Path]:
    pf = os.environ.get("PROGRAMFILES", r"C:\Program Files")
    pf86 = os.environ.get("PROGRAMFILES(X86)", r"C:\Program Files (x86)")
    local = os.environ.get("LOCALAPPDATA", "")
    return [
        Path(pf86) / "Microsoft/Edge/Application/msedge.exe",
        Path(pf) / "Microsoft/Edge/Application/msedge.exe",
        Path(local) / "Microsoft/Edge/Application/msedge.exe",
        Path(pf) / "Google/Chrome/Application/chrome.exe",
        Path(pf86) / "Google/Chrome/Application/chrome.exe",
        Path(local) / "Google/Chrome/Application/chrome.exe",
    ]


def _app_shell_argv(url: str) -> list[str] | None:
    """网页服务显式请求独立浏览器窗口时使用。桌面入口使用 pywebview。"""
    profile = str(_app_profile_dir())
    args_tail = [
        f"--app={url}",
        "--window-size=1280,860",
        f"--user-data-dir={profile}",
        "--no-first-run",
        "--no-default-browser-check",
        "--new-window",
        "--class=FAFU_station-refactor",
    ]
    if os.name == "nt":
        for exe in _windows_browser_exes():
            if exe.is_file():
                return [str(exe), *args_tail]
        for name in ("msedge", "chrome"):
            found = shutil.which(name)
            if found:
                return [found, *args_tail]
        return None
    for name in ("chromium-browser", "chromium", "google-chrome", "microsoft-edge"):
        found = shutil.which(name)
        if found:
            return [found, *args_tail]
    return None


def _load_webview():
    try:
        import webview

        return webview
    except ImportError:
        try:
            from robot_station.portable import is_portable

            portable = is_portable()
        except Exception:
            portable = False
        if portable:
            _alert(
                "便携包缺少独立窗口组件 pywebview。\n"
                "Windows：请用 packaging\\windows\\build_portable.ps1 重新打包。\n"
                "Ubuntu：请用 packaging/linux/build_appimage.sh 重新打包。\n"
                "不要对系统 Python 执行 pip。"
            )
            return None
        _log("pywebview missing, pip install")
        try:
            subprocess.check_call(
                [_python_exe(), "-m", "pip", "install", "pywebview"],
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
            )
            import webview

            return webview
        except Exception as exc:
            _alert(
                "无法加载独立窗口组件 pywebview。\n"
                f"{exc}\n\n请执行：python -m pip install pywebview"
            )
            return None


def _start_webview(
    url: str,
    ready: bool,
    host: str,
    port: int,
    path: str,
    child: subprocess.Popen | None = None,
) -> int:
    webview = _load_webview()
    if webview is None:
        return 1
    holder: dict = {}
    profile = _app_profile_dir()
    try:
        profile.mkdir(parents=True, exist_ok=True)
    except OSError:
        pass
    window_kwargs = {
        "title": APP_TITLE,
        "width": 1280,
        "height": 860,
        "min_size": (900, 640),
        "text_select": True,
        "confirm_close": False,
        "js_api": _Api(holder, path, port),
        "background_color": "#0A1016",
    }
    if ready:
        window_kwargs["url"] = url
    else:
        window_kwargs["html"] = _LOADING_HTML.format(url=html.escape(url), host=host, port=port)
    window = webview.create_window(**window_kwargs)
    holder["window"] = window
    halt = threading.Event()
    state = {"offline": not ready}

    def _page_loaded() -> None:
        if halt.is_set():
            return
        try:
            # 加载页和离线页同样产生 loaded 事件，不能用它们作为站控窗口的成功证据。
            current = window.evaluate_js(
                "!!(document.getElementById('app') && document.getElementById('btnReleaseControl'))"
            )
            if current is True and _station_http_ok(port):
                _log(f"control page rendered {webview.renderer}")
        except Exception as exc:
            _log(f"control page check failed {exc}")

    window.events.loaded += _page_loaded

    def _after_start() -> None:
        # 初次等待与恢复守护不能同时装载页面，或在启动未完成时再拉一份网页。
        if not ready:
            online = _wait_ready(host, port, WAIT_S, child)
            if halt.is_set():
                return
            try:
                if online:
                    window.load_url(url)
                    state["offline"] = False
                    _log("control page loaded")
                else:
                    window.load_html(_OFFLINE_HTML.format(url=html.escape(url), host=host, port=port))
                    _log("station identity not confirmed; showing offline page")
            except Exception as exc:
                _log(f"control page load failed: {exc}")
        if not halt.is_set():
            threading.Thread(
                target=_guard_web,
                args=(window, host, port, path, halt, state),
                name="web-guard",
                daemon=True,
            ).start()

    _log(f"window {url} ready={ready}")
    start_kwargs = {
        "private_mode": False,
        "storage_path": str(profile),
    }
    if os.name == "nt":
        start_kwargs["gui"] = "edgechromium"
    else:
        from robot_station.portable import is_portable

        if is_portable():
            from robot_station.linux_window import check_engine

            try:
                _log(check_engine())
            except Exception as exc:
                _alert(f"无法打开独立控制窗口，请核对 AppImage 组件。\n{exc}")
                return 1
            start_kwargs["gui"] = "qt"
        else:
            start_kwargs["gui"] = "gtk"
    try:
        try:
            webview.start(_after_start, **start_kwargs)
            return 0
        except Exception as exc:
            _log(f"primary gui failed: {exc}")
            if os.name == "nt":
                try:
                    start_kwargs.pop("gui", None)
                    webview.start(_after_start, **start_kwargs)
                    return 0
                except Exception as exc2:
                    _alert(f"无法打开站控窗口：{exc2}")
                    return 1
            if start_kwargs["gui"] == "qt":
                _alert(f"无法打开独立控制窗口，请检查 Qt WebEngine 和桌面会话。\n{exc}")
                return 1
            _alert(
                "无法打开独立控制窗口（需要 WebKitGTK / pywebview GTK 后端）。\n"
                f"{exc}\n\n请使用官方 AppImage，或安装：\n"
                "sudo apt install gir1.2-webkit2-4.0 gir1.2-gtk-3.0"
            )
            return 1
    finally:
        halt.set()


def main() -> int:
    try:
        from robot_station.portable import apply_bundled_runtime

        apply_bundled_runtime()
        conf = _load_conf(CONF)
        default_port = int(conf.get("PORT", DEFAULT_PORT))
    except (ImportError, OSError, ValueError, RuntimeError) as exc:
        _alert(f"站控运行时或窗口配置无效\n{exc}")
        return 1
    parser = argparse.ArgumentParser(description=APP_TITLE)
    parser.add_argument("--host", default=conf.get("HOST") or "127.0.0.1")
    parser.add_argument("--port", type=int, default=default_port)
    parser.add_argument("--path", default=conf.get("PATH") or DEFAULT_PATH)
    parser.add_argument("--sim-only", action="store_true", help="禁用真实设备，仅启动仿真臂和模拟相机")
    args = parser.parse_args()
    if args.sim_only:
        os.environ.update(STATION_DESKTOP_SIM_ONLY="1", STATION_ALLOW_LIVE_ARM="0",
                          STATION_ARM_WATCH="0", STATION_CAMERA_WATCH="0")
    host = args.host.strip()
    if host not in ("127.0.0.1", "localhost") or not 0 < args.port <= 65535:
        _alert("控制窗口仅支持本机地址和有效端口，请检查配置。")
        return 1
    try:
        path = _norm_path(args.path)
        cfg = _desktop_config(args.port)
        if _live_arm_wanted():
            from robot_station.sdk_loader import preflight

            _log(f"SDK {preflight(cfg.arm_sdk, cfg.arm_cfg)}")
    except Exception as exc:
        _alert(f"SDK 或配置核验失败，已取消启动。请核对版本和文件路径。\n{exc}")
        return 1
    _log(f"launch desktop exe={sys.executable}")
    ready, child = _kickoff_local_station(args.port)
    if not ready and child is None:
        _alert("现有站控版本、运动进程或端口无法核实。已保留原进程。"
               "请在原窗口核对现场与设备状态，正常断开后再更新。")
        return 1
    url = _make_url(host, args.port, path)
    try:
        return _start_webview(url, ready, host, args.port, path, child)
    finally:
        if _station_should_outlive_window():
            _log("window closed; leave station running (do not kill arm / web)")
        else:
            if child is not None and child.poll() is None:
                from robot_station.maintenance import request_exit
                request_exit("web", args.port, expected_pid=child.pid)


if __name__ == "__main__":
    raise SystemExit(main())
