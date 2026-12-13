from __future__ import annotations

import asyncio
import json
import logging
import mimetypes
import os
import secrets
import struct
import subprocess
import sys
import threading
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from urllib.parse import parse_qs, urlsplit

from websockets.datastructures import Headers
from websockets.exceptions import ConnectionClosedError, ConnectionClosedOK, InvalidMessage
from websockets.http11 import Request, Response

try:
    # websockets 13+（conda 里常见）
    from websockets.asyncio.server import ServerConnection, serve

    _WS_LEGACY = False
except ImportError:
    # Desktop/venv 目前是 12.0，没有 websockets.asyncio；12 也只认 HTTP GET
    from websockets.legacy.server import WebSocketServerProtocol as ServerConnection
    from websockets.server import serve

    _WS_LEGACY = True

from robot_station import APP_TITLE, __version__
from robot_station.config import StationConfig
from robot_station.connection import (
    CONTROL_PROTOCOL, PROTOCOL_ERROR, CommandQueue, compatible_control, decode_command, emergency_message,
    expired, loopback, needs_session, rejected,
)
from robot_station.control_data import number
from robot_station.service import Station
from robot_station.telem import pack_telem

logger = logging.getLogger("station.web")

STATIC = Path(__file__).resolve().parent / "static"


class _HandshakeLog(logging.LoggerAdapter):
    """区分浏览器预连接、握手中断和已建立会话的错误。仅供本站 HTTP 服务使用。"""

    def log(self, level, msg, *args, **kwargs):
        # 一些版本把普通 GET 返回的 200 也写成 connection rejected，干扰现场排查。
        if (level == logging.INFO and msg in ("connection rejected (%d %s)", "HTTP response sent (%d %s)")
                and len(args) == 2 and isinstance(args[0], int) and 200 <= args[0] < 300):
            level, msg = logging.DEBUG, "HTTP response sent (%d %s)"
        if msg == "opening handshake failed" and kwargs.get("exc_info") is True:
            error = sys.exc_info()[1]
            cause = getattr(error, "__cause__", None)
            origin = getattr(cause, "__cause__", None)
            if (isinstance(error, InvalidMessage) and isinstance(cause, EOFError)
                    and cause.args == ("connection closed while reading HTTP request line",)
                    and isinstance(origin, EOFError)
                    and origin.args == ("stream ends after 0 bytes, before end of line",)):
                level, msg = logging.DEBUG, "HTTP 预连接在发送请求前关闭"
            elif isinstance(error, ConnectionClosedError):
                level, msg = logging.WARNING, f"HTTP 握手期间连接中断，尚未建立会话（{error}）"
                kwargs["exc_info"] = self.isEnabledFor(logging.DEBUG)
        # 保留 websockets 自带的连接标识。未知异常和请求不完整一律按原级别记录。
        self.logger.log(level, msg, *args, **kwargs)


def _teleop_hot(st: Station) -> bool:
    fn = getattr(st, "teleop_hot", None)
    return bool(fn()) if callable(fn) else False
VID_HDR = struct.Struct("!BBHHHI")
REASONS = {
    200: "OK",
    204: "No Content",
    400: "Bad Request",
    401: "Unauthorized",
    403: "Forbidden",
    404: "Not Found",
    405: "Method Not Allowed",
    409: "Conflict",
    413: "Content Too Large",
}


def _http(status: int, body: bytes, content_type: str, extra: list[tuple[str, str]] | None = None) -> Response:
    headers = Headers()
    headers["Content-Type"] = content_type
    headers["Content-Length"] = str(len(body))
    headers["Cache-Control"] = "no-store"
    headers["Connection"] = "close"
    if extra:
        for key, value in extra:
            headers[key] = value
    return Response(status, REASONS.get(status, "OK"), headers, body)


def _json(status: int, payload: dict, extra: list[tuple[str, str]] | None = None) -> Response:
    return _http(status, json.dumps(payload).encode("utf-8"), "application/json; charset=utf-8", extra)


def _open_browser(url: str, wait: bool = False) -> None:
    def _go() -> None:
        time.sleep(0.5)
        if os.environ.get("STATION_NO_BROWSER"):
            return
        try:
            from station_desktop import _app_shell_argv

            argv = _app_shell_argv(url)
            if argv:
                subprocess.Popen(argv)
                logger.info("已打开本机窗口")
                return
        except Exception:
            pass
        if os.name != "nt":
            try:
                subprocess.Popen(
                    ["xdg-open", url],
                    stdout=subprocess.DEVNULL,
                    stderr=subprocess.DEVNULL,
                    start_new_session=True,
                )
                logger.info("已尝试打开本机浏览器")
                return
            except Exception:
                pass
        try:
            import webbrowser

            webbrowser.open(url)
            logger.info("已尝试打开本机浏览器")
        except Exception:
            logger.warning("没能自动打开浏览器，请手动访问 %s", url)

    thread = threading.Thread(target=_go, name="open-browser", daemon=not wait)
    thread.start()
    if wait:
        thread.join(timeout=4.0)


def _ws_path(ws: ServerConnection) -> str:
    req = getattr(ws, "request", None)
    if req is not None:
        return urlsplit(req.path).path
    return urlsplit(getattr(ws, "path", "/") or "/").path


def local_request(headers, port):
    """浏览器只允许与本机站控同源。原生本机诊断客户端可以没有 Origin。"""
    try:
        host = urlsplit("http://" + headers["Host"])
        if (not host.hostname or not loopback(host.hostname) or host.username is not None
                or host.password is not None or host.path or host.query or host.fragment
                or (host.port or 80) != port):
            return False
        origin = headers.get("Origin")
        if origin is None:
            return True
        sender = urlsplit(origin)
        return (sender.scheme == "http" and sender.netloc.lower() == host.netloc.lower()
                and not sender.path and not sender.query and not sender.fragment)
    except (KeyError, ValueError, TypeError):
        return False


def serve_http(station: Station, cfg: StationConfig, stop_event: threading.Event) -> None:
    if not loopback(cfg.listen_host):
        raise ValueError("当前版本只支持本机网页控制，请使用 127.0.0.1 或 localhost")
    # 大文件、串口诊断和常规命令可能长时间阻塞。急停、连接管理各有独立执行资源。
    files = asyncio.Semaphore(2)

    def dispatch(path: str, method: str, headers: Headers) -> Response | None:
        if not local_request(headers, cfg.http_port):
            return _http(403, b"local same-origin requests only", "text/plain")
        parsed = urlsplit(path)
        path = parsed.path
        method = method.upper()
        upgrade = (headers.get("Upgrade") or "").lower()

        if upgrade == "websocket":
            if path in ("/ws", "/ws/cmd", "/ws/stop", "/ws/video", "/ws/rtt"):
                return None
            return _http(404, b"not found", "text/plain; charset=utf-8")

        if path in ("/", "/login", "/index.html") and method == "GET":
            return _file(STATIC / "index.html")
        if path in ("/lab", "/lab.html") and method == "GET":
            return _file(STATIC / "lab.html")
        if path == "/api/lab" and method == "GET":
            from robot_station.lock import list_ipv4_addrs
            from robot_station.runtime import inspect_runtime

            st = inspect_runtime(cfg)
            return _json(
                200,
                {
                    "ok": True,
                    "station_port": cfg.http_port,
                    "motion_up": bool(st.motion_up),
                    "http_up": True,
                    "host_ip": station.host_ip,
                    "ips": list_ipv4_addrs() if cfg.listen_host in ("0.0.0.0", "::") else [station.host_ip],
                },
            )
        if path.startswith("/static/") and method == "GET":
            rel = path[len("/static/") :]
            target = (STATIC / rel).resolve()
            if not target.is_relative_to(STATIC.resolve()) or not target.is_file():
                return _http(404, b"not found", "text/plain; charset=utf-8")
            return _file(target)
        if path == "/api/info" and method == "GET":
            snap = station.snapshot()
            from robot_station.serial_guard import motion_permissions

            arm = (snap.get("arm") or {}).get("backend")
            permissions = motion_permissions(snap)
            control = snap.get("control") or {}
            boot = str(snap.get("code_rev") or "").strip()
            arm_snap = snap.get("arm") or {}
            return _json(
                200,
                {
                    "ok": True,
                    "title": APP_TITLE,
                    "version": __version__,
                    "robot_id": control.get("robot_id"),
                    "host_ip": station.host_ip,
                    "http_port": cfg.http_port,
                    "control_hz": control.get("target_hz"),
                    "video_hz": cfg.video_hz,
                    "arm": arm,
                    "camera": cfg.camera,
                    "live_serial_allowed": permissions["serial"],
                    "arm_allow_motion": permissions["motion"],
                    "capabilities": snap.get("capabilities", {}),
                    "connection": snap.get("connection", {}),
                    "arm_port": (snap.get("connection") or {}).get("port"),
                    "code_rev": boot,
                    "boot_rev": boot,
                    "motion_config_rev": control.get("motion_config_rev"),
                    "dyn_ready": bool(arm_snap.get("dyn_ready")),
                },
            )
        if path == "/api/diagnostics" and method == "GET":
            from robot_station.diagnostics import connection_diagnostics

            return _json(200, connection_diagnostics(
                cfg, station.snapshot(), in_process=isinstance(station, Station),
                motion_connected=bool(getattr(getattr(station, "motion", None), "connected", False))))
        if path == "/api/scripts" and method == "GET":
            from robot_station.adapters.fafu_arm import list_sdk_scripts, map_script

            names = list_sdk_scripts(cfg.arm_sdk or None)
            return _json(
                200,
                {
                    "ok": True,
                    "scripts": [
                        {"name": n, "mapped": map_script(n) is not None} for n in names
                    ],
                },
            )
        if path == "/api/workspace" and method == "GET":
            from robot_station.programs import WorkbenchStore
            try:
                return _json(200, {"ok": True, **WorkbenchStore().catalog()})
            except (ValueError, OSError) as exc:
                return _json(400, {"ok": False, "error": str(exc)})
        if path == "/api/urdf" and method == "GET":
            from robot_station.grav_urdf import model_catalog

            try:
                return _json(200, {"ok": True, **model_catalog()})
            except (OSError, ValueError) as exc:
                return _json(409, {"ok": False, "error": str(exc)})
        if path == "/api/traj" and method == "GET":
            from robot_station.traj import list_recordings

            return _json(200, {"ok": True, "files": list_recordings()})
        if path == "/api/traj/download" and method == "GET":
            from urllib.parse import quote
            from robot_station.traj import download_recording
            try:
                query = parse_qs(parsed.query, keep_blank_values=True)
                names = query.get("name", [])
                versions = query.get("sha256", [None])
                if len(names) != 1 or not names[0].strip() or len(versions) != 1:
                    return _json(400, {"ok": False, "error": "下载必须指定唯一的轨迹名称和版本"})
                file, data = download_recording(names[0], versions[0])
                return _http(200, data, "application/x-ndjson; charset=utf-8",
                             [("Content-Disposition", "attachment; filename*=UTF-8''" + quote(file.name))])
            except OverflowError as exc:
                return _json(413, {"ok": False, "error": str(exc)})
            except ValueError as exc:
                return _json(409, {"ok": False, "error": str(exc)})
            except OSError as exc:
                return _json(404, {"ok": False, "error": str(exc)})
        # HTTP 只读。删除和改名必须经命令会话验证控制权和源文件版本。
        if method != "GET":
            return _http(405, b"read only", "text/plain")
        return _http(404, b"not found", "text/plain; charset=utf-8")

    async def handle_request(path: str, method: str, headers: Headers):
        if not local_request(headers, cfg.http_port):
            return _http(403, b"local same-origin requests only", "text/plain")
        if path == "/api/ping" and not headers.get("Upgrade") and method == "GET":
            return _http(200, b"ok", "text/plain")
        if (headers.get("Upgrade") or "").lower() == "websocket":
            return dispatch(path, method, headers)
        async with files:
            return await asyncio.to_thread(dispatch, path, method, headers)

    async def process_request(connection: ServerConnection, request: Request) -> Response | None:
        response = await handle_request(request.path, getattr(request, "method", "GET") or "GET", request.headers)
        # 刷新页面时 HTTP 客户端可能在等待磁盘任务时已经关闭。避免向已发 EOF 的连接再次写响应。
        if connection.transport.is_closing() or getattr(connection.protocol, "eof_sent", False):
            raise asyncio.CancelledError
        return response

    async def process_request_legacy(path: str, request_headers: Headers):
        resp = await handle_request(path, "GET", request_headers)
        if resp is None:
            return None
        return resp.status_code, list(resp.headers.raw_items()), resp.body or b""

    async def handler(ws: ServerConnection) -> None:
        path = _ws_path(ws)
        if path == "/ws/video":
            await _until_closed(ws, _video(ws, station, cfg))
        elif path == "/ws/rtt":
            await _rtt(ws)
        elif path == "/ws/stop":
            await _stop_only(ws, station, urgent)
        elif path == "/ws/cmd":
            await _cmd(ws, station, cfg, urgent=urgent, lifecycle=lifecycle)
        else:
            await _until_closed(ws, _telem(ws, station, cfg))

    async def runner() -> None:
        async with serve(
            handler,
            cfg.listen_host,
            cfg.http_port,
            process_request=process_request_legacy if _WS_LEGACY else process_request,
            logger=_HandshakeLog(logger.getChild("http"), {}),
            ping_interval=20,
            ping_timeout=20,
            max_size=2**22,
            compression=None,
        ):
            local = cfg.local_url
            logger.info("本机机械臂入口 %s", local)
            if getattr(cfg, "open_browser", True):
                _open_browser(local)
            while not stop_event.is_set():
                await asyncio.sleep(0.2)

    with (ThreadPoolExecutor(max_workers=2, thread_name_prefix="web-estop") as urgent,
          ThreadPoolExecutor(max_workers=4, thread_name_prefix="web-session") as lifecycle):
        asyncio.run(runner())


async def _until_closed(ws, stream):
    """静默遥测源和无画面的相机都必须能在对端关闭时退出。"""
    tasks = (asyncio.create_task(ws.wait_closed()), asyncio.create_task(stream))
    try:
        done, _ = await asyncio.wait(tasks, return_when=asyncio.FIRST_COMPLETED)
        for task in done:
            task.result()
    finally:
        for task in tasks:
            task.cancel()
        await asyncio.gather(*tasks, return_exceptions=True)


def _file(path: Path) -> Response:
    data = path.read_bytes()
    mime, _ = mimetypes.guess_type(str(path))
    if path.suffix == ".js":
        mime = "text/javascript; charset=utf-8"
    elif path.suffix == ".css":
        mime = "text/css; charset=utf-8"
    elif path.suffix == ".html":
        mime = "text/html; charset=utf-8"
    return _http(200, data, mime or "application/octet-stream")


async def _rtt(ws: ServerConnection) -> None:
    """Empty socket: ping/pong must not sit behind pose or video frames."""
    try:
        async for raw in ws:
            if isinstance(raw, bytes):
                continue
            try:
                msg = json.loads(raw)
            except json.JSONDecodeError:
                continue
            if msg.get("t") != "ping":
                continue
            t_us = int(msg.get("t_us") or 0)
            now_us = int(time.monotonic() * 1e6) & 0xFFFFFFFF
            await ws.send(json.dumps({"t": "pong", "id": msg.get("id"), "t_us": t_us, "s_us": now_us}))
    except Exception:
        return


async def _stop_only(ws, station, urgent):
    """只允许软件急停。这个连接既不登记控制权，也不与普通命令、保活或文件请求排队。"""
    async for raw in ws:
        msg = _message(raw) if isinstance(raw, str) else None
        if not msg or msg["t"] != "e":
            await _respond(ws, msg or {}, rejected(msg or {}, "此连接只受理软件急停"))
            continue
        await _dispatch(station, "", msg, ws, urgent)


async def _cmd(ws: ServerConnection, st: Station, cfg: StationConfig, *, urgent=None, lifecycle=None) -> None:
    """接收循环与普通命令执行分离。急停不进入普通队列。"""
    cid = secrets.token_hex(16)
    queue = CommandQueue()
    ready = asyncio.Event()
    epoch = 0

    async def worker():
        while True:
            # 生产和消费都在同一个事件循环里，检查与 clear 之间不让出控制权。
            item = queue.take()
            if item is None:
                ready.clear()
                await ready.wait()
                continue
            generation, received, msg = item
            if needs_session(msg) and (generation != epoch or expired(msg, received, time.monotonic())):
                await _respond(ws, msg, rejected(msg, "请求已过期或被撤销"))
            else:
                await _dispatch(st, cid, msg, ws)

    loop = asyncio.get_running_loop()
    touch = None
    touch_error = loop.create_future()

    def observe_touch(task):
        if task.cancelled() or touch_error.done():
            return
        exc = task.exception()
        if exc is not None:
            touch_error.set_result(exc)

    async def receive():
        nonlocal epoch, touch
        async for raw in ws:
            if isinstance(raw, bytes):
                continue
            msg = _message(raw)
            if msg is None:
                continue
            if emergency_message(msg):
                epoch += 1
                await _dispatch(st, cid, msg, ws, urgent)
            elif needs_session(msg) and not compatible_control(msg):
                await _respond(ws, msg, rejected(msg, PROTOCOL_ERROR))
            elif msg["t"] == "touch":
                # 保活不排队，单个慢保活不得堵住同一连接上的急停。
                if touch is None or touch.done():
                    if touch is not None:
                        touch.result()
                    touch = asyncio.create_task(_dispatch(st, cid, msg, ws, lifecycle))
                    touch.add_done_callback(observe_touch)
            elif msg["t"] in ("ping", "rtt"):
                await _dispatch(st, cid, msg, ws)
            else:
                accepted, cancelled = queue.offer(msg, epoch, time.monotonic())
                if accepted:
                    ready.set()
                for previous in cancelled:
                    await _respond(ws, previous, rejected(previous, "请求已由松手或释放控制权撤销"))
                if not accepted:
                    await _respond(ws, msg, rejected(msg, "普通请求队列已满"))

    # 登记可能已经在另一个线程中进行。取消协程不能中断该线程，也不能把注销排在登记前面。
    registration = loop.run_in_executor(lifecycle, st.add_client, cid)
    tasks = []

    async def retire():
        if touch is not None:
            tasks.append(touch)
        for task in tasks:
            task.cancel()
        await asyncio.gather(registration, *tasks, return_exceptions=True)
        await loop.run_in_executor(lifecycle, st.drop_client, cid)

    try:
        await asyncio.shield(registration)
        await ws.send(json.dumps({"t": "hello", "cid": cid, "control_protocol": CONTROL_PROTOCOL}))
        tasks.extend([asyncio.create_task(worker()), asyncio.create_task(receive())])
        # 任一发包通道失效时不能留下只收不答的控制客户端。
        done, _ = await asyncio.wait([*tasks, touch_error], return_when=asyncio.FIRST_COMPLETED)
        if touch_error in done:
            raise touch_error.result()
        for task in tasks:
            if task in done:
                task.result()
    except ConnectionClosedOK:
        # 浏览器可能在登记完成、发送 hello 或回执之前已正常关闭。
        return
    finally:
        await asyncio.shield(retire())


async def _telem(ws: ServerConnection, st: Station, cfg: StationConfig) -> None:
    """Binary 100 Hz pose + up to 20 Hz JSON HUD. Incoming frames ignored."""
    wait_snap = getattr(st, "wait_snap", None)
    fallback = 1.0 / max(1, cfg.telemetry_hz)
    loop = asyncio.get_running_loop()
    box: asyncio.Queue = asyncio.Queue(maxsize=1)
    halt = threading.Event()
    decorate = getattr(st, "_decorate", None)

    def _put(item: tuple[bytes, str | None]) -> None:
        if box.full():
            try:
                _, pending_hud = box.get_nowait()
                # Pose-only updates may replace the binary frame, but must
                # not starve feedback / connection / program status updates.
                if item[1] is None and pending_hud is not None:
                    item = (item[0], pending_hud)
            except asyncio.QueueEmpty:
                pass
        box.put_nowait(item)

    def pump() -> None:
        last_seq = -1
        last_hud = 0.0
        last_full = None
        while not halt.is_set():
            try:
                if callable(wait_snap):
                    try:
                        seq, data = wait_snap(last_seq, 0.1, False)
                    except TypeError:
                        seq, data = wait_snap(last_seq, 0.1)
                    if seq == last_seq:
                        continue
                    last_seq = seq
                else:
                    if halt.wait(fallback):
                        return
                    data = st.snapshot()
                    seq = int((data or {}).get("seq") or last_seq + 1)
                    last_seq = seq
                blob = pack_telem(data or {})
                hud = None
                now = time.monotonic()
                # 独立运动进程已按 20 Hz 限频。完整状态可能比同序号姿态稍晚到达，
                # 若再次按时间节流，最后一份故障或完成状态会一直等不到下一帧。
                full = (data or {}).get("hud_seq")
                updated = callable(decorate) and full is not None and full != last_full
                if updated or now - last_hud >= 0.05:
                    last_full = full
                    # Keep camera suspension during teleoperation, while
                    # orientation, measured feedback and status stay current.
                    _teleop_hot(st)
                    payload = decorate(data) if callable(decorate) else data
                    hud = json.dumps({"t": "hud", "d": payload}, ensure_ascii=False, separators=(",", ":"))
                    last_hud = now
                if not halt.is_set():
                    loop.call_soon_threadsafe(_put, (blob, hud))
            except Exception:
                if not halt.is_set():
                    logger.exception("遥测生成失败")
                    loop.call_soon_threadsafe(_put, (b"", None))
                return

    th = threading.Thread(target=pump, name="telem-pump", daemon=True)
    th.start()
    try:
        while True:
            blob, hud = await box.get()
            if not blob:
                return
            # 拥塞时完整状态可能来自上一拍，先发状态再发最新姿态，避免回退。
            if hud:
                await ws.send(hud)
            await ws.send(blob)
    except Exception:
        pass
    finally:
        halt.set()
        # wait_snap 最多等 100 ms，避免关闭循环后仍有线程向它写入。
        for _ in range(25):
            if not th.is_alive():
                break
            await asyncio.sleep(.01)


async def _bus(ws: ServerConnection, st: Station, cfg: StationConfig) -> None:
    await _cmd(ws, st, cfg)


def _message(raw):
    return decode_command(raw)


async def _respond(ws, msg, result):
    if result is None:
        return
    if "request_id" in msg:
        result = {**result, "request_id": msg["request_id"]}
    try:
        packet = json.dumps(result, allow_nan=False)
    except (ValueError, TypeError, RecursionError):
        packet = json.dumps(rejected(msg, "应答含无效数据，结果未知"), allow_nan=False)
    await ws.send(packet)


async def _on_text(st: Station, cid: str, raw: str, ws: ServerConnection) -> None:
    msg = _message(raw)
    if msg is not None:
        await _dispatch(st, cid, msg, ws)


async def _dispatch(st, cid, msg, ws, executor=None):
    loop = asyncio.get_running_loop()
    kind = msg["t"]
    try:
        if emergency_message(msg):
            # 断开的是应答通道，不能撤销已经提交给独立线程池的软件急停。
            stop = loop.run_in_executor(executor, st.on_estop, "operator")
            await asyncio.shield(stop)
            result = {"t": "ack", "op": "e", "ok": True, "accepted": True}
        elif needs_session(msg):
            if not compatible_control(msg):
                result = rejected(msg, PROTOCOL_ERROR)
            elif not callable(getattr(st, "on_command", None)):
                result = rejected(msg, "工作台缺少控制入口")
            else:
                result = await loop.run_in_executor(executor, st.on_command, cid, msg)
        elif kind == "workbench":
            result = await asyncio.to_thread(st.on_workbench, cid, msg)
        elif kind == "rtt":
            st.note_rtt_ms(number(msg.get("ms", 0), "延时", lo=0))
            return
        elif kind == "ping":
            result = {"t": "pong", "id": msg.get("id"), "t_us": int(msg.get("t_us") or 0),
                      "s_us": int(time.monotonic() * 1e6) & 0xFFFFFFFF}
        else:
            result = rejected(msg, "不支持的操作")
    except Exception as exc:
        result = rejected(msg, str(exc) or type(exc).__name__)
    await _respond(ws, msg, result)


async def _video(ws: ServerConnection, st: Station, cfg: StationConfig) -> None:
    period = 1.0 / max(1, cfg.video_hz)
    last: list[bytes] = [b""] * 8
    try:
        while True:
            t0 = time.monotonic()
            if not _teleop_hot(st):
                for sid in st.camera.stream_ids():
                    got = st.camera.latest_png(sid)
                    if not got:
                        continue
                    w, h, blob = got
                    if blob == last[sid]:
                        continue
                    last[sid] = blob
                    await ws.send(VID_HDR.pack(0xA1, sid, w, h, 1, len(blob)) + blob)
            elapsed = time.monotonic() - t0
            await asyncio.sleep(max(0.0, period - elapsed))
    except Exception:
        return
