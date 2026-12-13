"""控制写入授权，独立于轨迹解析、模式交接及上层运动锁。"""
from __future__ import annotations

import functools
import threading
from contextlib import contextmanager
from dataclasses import dataclass
from typing import Any

from robot_station.feedback import native_feedback


class Revoked(RuntimeError):
    pass


@dataclass(frozen=True, slots=True)
class Ticket:
    epoch: int
    device: Any
    native_epoch: int | None


def state_flag(device, name: str) -> bool | None:
    """状态字段只接受布尔值。缺失、异常、数字 0 或字符串均不能确认空闲。"""
    try:
        value = getattr(device, name)
    except Exception:
        return None
    return value if isinstance(value, bool) else None


def writer_problem(device, *, servo_owned: bool) -> str | None:
    """本站自己调度力矩线程，不与 SDK 内置重力环或其他伺服会话共用设备。"""
    gravity = state_flag(device, "is_gravity_compensating")
    if gravity is None:
        return "SDK 重力环状态未知"
    if gravity:
        return "SDK 重力环正在占用设备"
    servo = state_flag(device, "is_servoing")
    if servo is None:
        return "SDK 伺服会话状态未知"
    if servo != servo_owned:
        return "SDK 伺服会话未启动或意外结束" if servo_owned else "SDK 伺服会话仍在占用设备"
    return None


class WriteAccess:
    """每个调用沿用入口时的票据。急停先失效，旧调用退出后才可解除。"""

    def __init__(self):
        self._lock = threading.RLock()
        self._local = threading.local()
        self._active = 0
        self._command_active = False
        self.updating_model = False
        self._native_epoch = None
        self._device = None
        self.epoch = 0
        self.latched = False
        self.closing = False

    def attach(self, device):
        with self._lock:
            if device is None:
                raise Revoked("机械臂未连接")
            if self._active or self._device is not None:
                raise Revoked("旧设备尚未释放")
            native_epoch = None
            if native_feedback(device):
                native_epoch = device._ht.revoke_motion() if self.latched else device._ht.write_epoch()
            self._device = device
            self._native_epoch = native_epoch
            self.epoch += 1
            self.closing = False

    def issue(self, device):
        with self._lock:
            if self.latched or self.closing:
                raise Revoked("急停锁存中" if self.latched else "连接正在释放")
            if device is None or self._device is None:
                raise Revoked("机械臂未连接")
            if self._device is not device:
                raise Revoked("设备会话已变化")
            return Ticket(self.epoch, device, self._native_epoch)

    def check(self, device, ticket=None):
        current = ticket or getattr(self._local, "ticket", None)
        with self._lock:
            if current is None:
                current = self.issue(device)
            if (self.latched or self.closing or current.epoch != self.epoch
                    or device is None or self._device is not device or device is not current.device
                    or current.native_epoch != self._native_epoch):
                raise Revoked("急停锁存或控制权已撤销")
            if current.native_epoch is not None:
                device._ht.bind_writer(current.native_epoch)
            return current

    @contextmanager
    def use(self, device, ticket=None):
        previous = getattr(self._local, "ticket", None)
        with self._lock:
            current = self.check(device, ticket or previous)
            self._active += 1
            self._local.ticket = current
        try:
            yield current
            self.check(device, current)
        finally:
            with self._lock:
                self._local.ticket = previous
                self._active -= 1

    @contextmanager
    def command(self, *, model_update):
        """普通入口非阻塞互斥，回调也不得插入。控制拍、急停及原线程退出独立。"""
        with self._lock:
            if self._command_active:
                if self.updating_model or model_update:
                    raise Revoked("模型切换和其他命令不能同时进行")
                raise Revoked("机械臂正在处理上一操作，请等待完成")
            self._command_active = True
            self.updating_model = model_update
        try:
            yield
        finally:
            with self._lock:
                self._command_active = self.updating_model = False

    @contextmanager
    def commit(self, device):
        """只覆盖短内存写，不在锁内等待设备或线程。"""
        with self._lock:
            self.check(device)
            yield

    def latch(self):
        with self._lock:
            if not self.latched:
                self.epoch += 1
                self.latched = True
            device = self._device
            if self._native_epoch is not None and not self._native_epoch & 1:
                self._native_epoch = device._ht.revoke_motion()
            return self.epoch

    def resume(self, epoch):
        with self._lock:
            if not self.latched or self.epoch != epoch or self.closing:
                raise Revoked("急停代次已变化")
            if self._active:
                raise Revoked("旧操作尚未退出")
            if self._native_epoch is not None:
                ht = self._device._ht
                if not ht.resume_motion(self._native_epoch):
                    raise Revoked("驱动仍锁存")
                self._native_epoch = ht.write_epoch()
            self.latched = False
            self.epoch += 1

    def require_idle(self):
        with self._lock:
            if self._active:
                raise Revoked("旧操作尚未退出")

    def retire(self):
        with self._lock:
            self.closing = True
            self.epoch += 1
            if self._native_epoch is not None and not self._native_epoch & 1:
                self._native_epoch = self._device._ht.revoke_motion()

    def detach(self):
        with self._lock:
            if self._active:
                raise Revoked("控制线程仍在使用设备")
            self._device = None
            self._native_epoch = None
            self.epoch += 1


def guarded_command(fn=None, *, model_update=False):
    """适配器接受命令时固定代次，内部步骤沿用同一票据。"""
    if fn is None:
        return functools.partial(guarded_command, model_update=model_update)

    @functools.wraps(fn)
    def call(self, *args, **kwargs):
        try:
            with self._access.use(self._robot), self._access.command(model_update=model_update):
                return fn(self, *args, **kwargs)
        except (Revoked, ValueError) as exc:
            return str(exc)
    return call
