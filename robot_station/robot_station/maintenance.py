"""同一用户的站控进程协作退出。只接受本次启动的短期请求，无按端口杀进程的退路。"""
from __future__ import annotations

import logging
import os
import secrets
import tempfile
import threading
import time
from pathlib import Path
from typing import Callable

from robot_station import APP_ID
from robot_station.lock import ExclusiveLock

logger = logging.getLogger("station.maintenance")


def _registry() -> Path:
    suffix = str(os.getuid()) if hasattr(os, "getuid") else "user"
    path = Path(tempfile.gettempdir()) / (APP_ID + "-" + suffix)
    path.mkdir(mode=0o700, parents=True, exist_ok=True)
    info = path.stat()
    if path.is_symlink() or (os.name != "nt" and (info.st_uid != os.getuid() or info.st_mode & 0o077)):
        raise RuntimeError("站控运行目录不属于当前用户或权限不正确")
    return path


def _record(kind: str, port: int) -> Path:
    if kind not in ("web", "motion") or not 0 < int(port) <= 65535:
        raise ValueError("站控进程类型或端口无效")
    return _registry() / f"{kind}-{int(port)}.owner"


class ServiceLease:
    """独立于运动拍的进程登记。只由服务本身在空闲时同意退出。"""

    def __init__(self, kind: str, port: int, stop: threading.Event, retire: Callable[[], bool]):
        self.path = _record(kind, port)
        self.guard = ExclusiveLock(self.path.with_suffix(".lock"))
        self.token = secrets.token_hex(16)
        self.request = self.path.with_suffix("." + self.token)
        self.stop = stop
        self.retire = retire
        self.accepted = False
        self.closed = threading.Event()
        self.worker = threading.Thread(target=self._run, name=kind + "-maintenance", daemon=True)

    def __enter__(self):
        self.guard.acquire()
        try:
            # 只替换登记文件本身，不能经残留链接覆盖别处文件。
            temp = self.path.with_suffix("." + self.token + ".tmp")
            with temp.open("x", encoding="ascii") as out:
                out.write(f"{os.getpid()} {self.token}")
            temp.replace(self.path)
            self.worker.start()
            return self
        except BaseException:
            self.guard.release()
            raise

    def _run(self):
        while not self.closed.wait(0.1) and not self.stop.is_set():
            if not self.request.is_file():
                continue
            try:
                raw = self.request.read_text(encoding="ascii")
                if not raw.endswith("\n"):
                    continue
                elapsed = time.monotonic() - float(raw)
                if 0 <= elapsed <= 2 and self.retire():
                    self.accepted = True
                    self.stop.set()
                    return
                self.request.unlink(missing_ok=True)
            except FileNotFoundError:
                continue
            except Exception:
                logger.exception("退出检查失败，保留原进程")
                self.request.unlink(missing_ok=True)

    def __exit__(self, *_exc):
        self.closed.set()
        self.worker.join()
        try:
            self.path.unlink(missing_ok=True)
            self.request.unlink(missing_ok=True)
        finally:
            self.guard.release()


def request_exit(kind: str, port: int, *, expected_pid: int | None = None,
                 timeout: float = 5.0) -> bool:
    """只请求已登记的实例，超时或身份无法确认时保留进程。调用方再核对端口和运动锁。"""
    path = _record(kind, port)
    try:
        raw = path.read_text(encoding="ascii")
        pid, token = raw.split()
        if expected_pid is not None and int(pid) != expected_pid:
            return False
        if len(token) != 32 or any(c not in "0123456789abcdef" for c in token):
            return False
        request = path.with_suffix("." + token)
        with request.open("x", encoding="ascii") as out:
            out.write(f"{time.monotonic()}\n")
    except (OSError, ValueError):
        return False
    try:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if not path.exists():
                return True
            if path.read_text(encoding="ascii") != raw:
                return False
            if not request.exists():
                return not path.exists()
            time.sleep(0.05)
        return False
    except FileNotFoundError:
        return not path.exists()
    except OSError:
        return False
    finally:
        request.unlink(missing_ok=True)
