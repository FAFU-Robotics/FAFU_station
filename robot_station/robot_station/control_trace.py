"""仅用于事后诊断的有界队列。磁盘延迟和日志错误不得阻塞控制拍。"""
from __future__ import annotations

from robot_station.control_clock import now as control_now

import json
import queue
import threading
import time
from datetime import datetime

from robot_station.traj import recordings_dir


class ControlTrace:
    def __init__(self):
        self.queue = queue.Queue(maxsize=1024)
        self.dropped = 0
        self.last_error = ""
        self._thread = None
        self._lock = threading.Lock()
        self._closing = threading.Event()

    def start(self):
        with self._lock:
            if self._thread is not None and self._thread.is_alive():
                return
            self._closing.clear()
            self._thread = threading.Thread(target=self._consume, name="station-trace", daemon=True)
            self._thread.start()

    def put(self, entry):
        row = {**entry, "time_ns": time.time_ns()}
        if row.get("t") is None:
            row["t"] = control_now()
        try:
            self.queue.put_nowait(row)
        except queue.Full:
            self.dropped += 1

    def _consume(self):
        while not self._closing.is_set() or not self.queue.empty():
            try:
                row = self.queue.get(timeout=0.2)
            except queue.Empty:
                continue
            try:
                folder = recordings_dir() / "workspace" / "diagnostics"
                folder.mkdir(parents=True, exist_ok=True)
                path = folder / datetime.now().strftime("control-%Y%m%d.jsonl")
                line = json.dumps(row, ensure_ascii=False, allow_nan=False, separators=(",", ":"))
                with path.open("a", encoding="utf-8") as stream:
                    stream.write(line + "\n")
            except Exception as exc:
                self.dropped += 1
                self.last_error = str(exc)
            finally:
                self.queue.task_done()

    def close(self):
        self._closing.set()
        if self._thread:
            self._thread.join(timeout=1)
            if self._thread.is_alive():
                self.last_error = "诊断日志仍在写入"
