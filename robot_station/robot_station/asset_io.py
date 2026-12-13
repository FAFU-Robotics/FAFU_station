"""轨迹与模型共用的文件一致性检查。"""
from __future__ import annotations

import os
from contextlib import contextmanager
from pathlib import Path


def file_version(stat):
    return stat.st_dev, stat.st_ino, stat.st_size, stat.st_mtime_ns, stat.st_ctime_ns


@contextmanager
def stable_reader(path: Path, *, label="录制文件"):
    """文件名与打开的句柄分别核对，防止读取中途把两个版本拼成一个。"""
    original = path.stat()
    with path.open("rb") as stream:
        handle = os.fstat(stream.fileno())
        # Windows 的句柄与路径对 ctime 的解释可能不同，跨来源只比较设备与文件号。
        if path.is_symlink() or not os.path.samestat(original, handle):
            raise ValueError(f"{label}已变化，请重新预览")
        yield stream, handle.st_size
        if (file_version(handle) != file_version(os.fstat(stream.fileno())) or path.is_symlink()
                or file_version(original) != file_version(path.stat())):
            raise ValueError(f"{label}已变化，请重新预览")
