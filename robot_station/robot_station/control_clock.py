"""控制时钟。Windows CPython 3.10 的 monotonic 可能只有 15.625 ms 分辨率。"""
from time import monotonic as _coarse
from time import perf_counter


# 统一采用高精度单调计数器，保留原服务的单调时间基准，不能直接混减两个时钟。
_OFFSET = _coarse() - perf_counter()


def now():
    return perf_counter() + _OFFSET
