"""急停锁存与控制租约。互斥区内不执行硬件命令、磁盘访问和线程等待。"""
from __future__ import annotations

from robot_station.control_clock import now as control_now

from enum import IntEnum
import threading

from robot_station.control_data import number


class Safety(IntEnum):
    IDLE = 0
    OPERATING = 1
    ESTOP_LATCHED = 2
    WATCHDOG_TRIP = 3


class SafetyGate:
    def __init__(self, watchdog_s: float) -> None:
        self.watchdog_s = number(watchdog_s, "看门狗时间", lo=0.001)
        self._lock = threading.RLock()
        self.state = Safety.IDLE
        self.last_cmd_mono = control_now()
        self.owner = ""
        self._releasing = False
        self.last_touch = 0.0
        self.epoch = 0
        self.reason = ""

    def claim(self, cid: str, *, allow_latched=False, expected=None) -> bool:
        with self._lock:
            if self._releasing or not cid or (expected is not None and expected != self.epoch):
                return False
            if self.state == Safety.ESTOP_LATCHED and not allow_latched:
                return False
            if self.owner and self.owner != cid:
                return False
            self.owner = cid
            self.last_touch = control_now()
            return True

    def discard_claim(self, cid: str, expected: int) -> None:
        """仅撤回被拒绝的请求临时占用的空席，不改动急停、释放或其他会话。"""
        with self._lock:
            if self.epoch == expected and self.owner == cid and not self._releasing:
                self.owner = ""
                self.last_touch = 0.
                if self.state == Safety.OPERATING:
                    self.state = Safety.IDLE

    def touch(self, cid: str) -> bool:
        with self._lock:
            if not cid or self.owner != cid:
                return False
            self.last_touch = control_now()
            self.note_command()
            return True

    def release(self, cid: str, *, timeout_at=None, reserve=False) -> bool:
        with self._lock:
            if not cid or self.owner != cid:
                return False
            if timeout_at is not None and self.last_touch > timeout_at:
                return False
            self.owner = ""
            self._releasing = reserve
            self.epoch += 1
            if self.state != Safety.ESTOP_LATCHED:
                self.state = Safety.WATCHDOG_TRIP if timeout_at is not None else Safety.IDLE
            return True

    def finish_release(self) -> None:
        with self._lock:
            self._releasing = False

    def note_command(self) -> None:
        with self._lock:
            if self.state != Safety.ESTOP_LATCHED:
                self.last_cmd_mono = control_now()
                self.state = Safety.OPERATING

    def estop(self, reason: str = "operator") -> int:
        with self._lock:
            self.epoch += 1
            self.state = Safety.ESTOP_LATCHED
            self.reason = reason
            return self.epoch

    def clear(self, expected=None) -> bool:
        with self._lock:
            if expected is not None and expected != self.epoch:
                return False
            if self.state == Safety.ESTOP_LATCHED:
                self.epoch += 1
                self.state = Safety.IDLE
                self.reason = ""
                self.last_cmd_mono = control_now()
            return True

    def motion_allowed(self) -> bool:
        with self._lock:
            return self.state != Safety.ESTOP_LATCHED

    def tick_watchdog(self, now: float, moving: bool) -> bool:
        with self._lock:
            if self.state == Safety.ESTOP_LATCHED:
                return True
            if now - self.last_cmd_mono > self.watchdog_s:
                if moving or self.state == Safety.OPERATING:
                    self.state = Safety.WATCHDOG_TRIP
                return True
            return False
