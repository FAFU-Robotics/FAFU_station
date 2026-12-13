"""控制请求、持久化程序与轨迹共用的严格 JSON 解码。"""
from __future__ import annotations

import json
import math


def _unique(pairs):
    out = {}
    for key, value in pairs:
        if key in out:
            # 字段本身可能含损坏的转义，不能再把它拼进应答。
            raise ValueError("重复的 JSON 字段 " + ascii(key[:40]))
        out[key] = value
    return out


def _finite(raw):
    value = float(raw)
    if not math.isfinite(value):
        raise ValueError(f"JSON 含非有限数 {raw[:32]}")
    return value


def _check_text(value):
    if isinstance(value, str):
        value.encode("utf-8")
    elif isinstance(value, list):
        for item in value:
            _check_text(item)
    elif isinstance(value, dict):
        for key, item in value.items():
            key.encode("utf-8")
            _check_text(item)


def loads(raw):
    """只接受 UTF-8。拒绝同名键、非有限常量和无法写入磁盘/传输的孤立代理码。"""
    if isinstance(raw, (bytes, bytearray)):
        raw = raw.decode("utf-8")
    elif not isinstance(raw, str):
        raise ValueError("需要 JSON 文本")
    elif not raw.isascii():
        raw.encode("utf-8")
    value = json.loads(raw, parse_float=_finite, parse_constant=_finite, object_pairs_hook=_unique)
    if "\\u" in raw:
        _check_text(value)
    return value
