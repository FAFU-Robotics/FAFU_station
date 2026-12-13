"""FAFU program trees, a small non-executable script language, and local assets.

Scripts are parsed as data, never evaluated as Python. The motion process owns
the runner; neither the editor nor a second SDK process can write the serial port.
"""
from __future__ import annotations

import ast
import copy
import hashlib
import json
import re
import threading
import tempfile
from pathlib import Path
from typing import Any

from robot_station import control_json
from robot_station.traj import recordings_dir
from robot_station.program_runner import ProgramRunner as ProgramRunner
from robot_station.control_data import DEFAULT_GRIPPER_EFFORT, gripper_effort, number as finite_number

MAX_NODES = 256
MAX_DEPTH = 8
CONDITIONS = ("gripper_open", "gripper_closed", "enabled", "online")
_STORE_LOCK = threading.RLock()
MAX_ASSET_BYTES = 4 * 1024 * 1024
_NODE_FIELDS = {
    "movej": {"point", "q", "speed"},
    "gripper": {"open", "effort", "release_at"},
    "wait": {"seconds"},
    "replay": {"file", "rate", "speed"},
    "loop": {"count", "children"},
    "if": {"condition", "children", "otherwise"},
    "comment": {"text"},
}


def _fields(item, allowed, label):
    if not isinstance(item, dict):
        raise ValueError(f"{label}格式无效")
    extra = item.keys() - allowed
    if extra:
        raise ValueError(f"{label}含无法识别的字段 {ascii(next(iter(extra)))[:64]}")


def _envelope(item, key):
    _fields(item, {"version", key}, "工作台文件")
    version = item.get("version", 1)
    if type(version) is not int or version != 1 or key not in item:
        raise ValueError("工作台文件版本或数据不匹配")
    return item[key]


def number(value: Any, low: float, high: float, label: str) -> float:
    return finite_number(value, label, lo=low, hi=high)


def asset_name(value: Any) -> str:
    if not isinstance(value, str):
        raise ValueError("请输入名称")
    value = value.strip()
    value.encode("utf-8")
    if not value or len(value) > 64 or re.search(r'[\\/:*?"<>|\x00-\x1f]', value) or value in {".", ".."}:
        raise ValueError("名称须为 1–64 个字符，不能包含路径或特殊文件字符")
    return value


def joint_values(value: Any) -> list[float]:
    if not isinstance(value, list) or len(value) != 6:
        raise ValueError("关节位置必须包含六个角度（单位 °）")
    return [number(x, -360, 360, "关节角度") for x in value]


def validate_points(raw: Any) -> list[dict]:
    if not isinstance(raw, list) or len(raw) > 500:
        raise ValueError("最多保存 500 个路点")
    result, names = [], set()
    for index, item in enumerate(raw):
        _fields(item, {"name", "q", "t"}, "路点")
        name = asset_name(item.get("name", f"路点_{index + 1}"))
        if name in names:
            raise ValueError(f"路点名称重复：{name}")
        names.add(name)
        result.append({"name": name, "q": joint_values(item.get("q")),
                       "t": number(item.get("t", 2), 0.2, 600, "路点时长")})
    return result


def validate_tree(raw: Any) -> list[dict]:
    count = 0
    ids: set[str] = set()

    def visit(items: Any, depth: int) -> list[dict]:
        nonlocal count
        if not isinstance(items, list) or depth > MAX_DEPTH:
            raise ValueError("程序结构无效或嵌套超过 8 层")
        result = []
        for item in items:
            count += 1
            if count > MAX_NODES or not isinstance(item, dict):
                raise ValueError("程序最多包含 256 个节点")
            kind = item.get("type")
            if not isinstance(kind, str) or kind not in _NODE_FIELDS:
                raise ValueError("不支持的程序节点")
            _fields(item, _NODE_FIELDS[kind] | {"type", "id"}, f"第 {count} 个 {kind} 节点")
            ident = item.get("id", f"n{count}")
            if not isinstance(ident, str) or not re.fullmatch(r"[A-Za-z0-9_-]{1,80}", ident) or ident in ids:
                raise ValueError("程序节点 ID 无效或重复")
            ids.add(ident)
            node = {"id": ident, "type": kind}
            if kind == "movej":
                if ("point" in item) == ("q" in item):
                    raise ValueError("MoveJ 需要唯一目标，只能选择一个路点或六轴角度")
                if "point" in item:
                    node["point"] = asset_name(item["point"])
                else:
                    node["q"] = joint_values(item.get("q"))
                node["speed"] = number(item.get("speed", 20), 5, 80, "速度 °/s")
            elif kind == "gripper":
                if not isinstance(item.get("open"), bool):
                    raise ValueError("请选择夹爪打开或闭合")
                node["open"] = item["open"]
                node["effort"] = gripper_effort(item.get("effort", DEFAULT_GRIPPER_EFFORT))
                if "release_at" in item:
                    if node["open"]:
                        raise ValueError("放置路点只能由需要确认夹持的闭合步骤指定")
                    node["release_at"] = asset_name(item["release_at"])
            elif kind == "wait":
                node["seconds"] = number(item.get("seconds", 0.5), 0, 3600, "等待秒数")
            elif kind == "replay":
                name = item.get("file")
                if not isinstance(name, str) or not name.endswith(".jsonl") or "/" in name or "\\" in name:
                    raise ValueError("请选择本机示教轨迹文件")
                name.encode("utf-8")
                node.update(file=name, rate=number(item.get("rate", 1), 0.5, 1, "回放倍率"),
                            speed=number(item.get("speed", 20), 5, 80, "接近速度 °/s"))
            elif kind == "loop":
                times = number(item.get("count", 2), 1, 1000, "重复次数")
                if times != int(times):
                    raise ValueError("重复次数必须是整数")
                node.update(count=int(times), children=visit(item.get("children", []), depth + 1))
            elif kind == "if":
                condition = item.get("condition", "gripper_open")
                if condition not in CONDITIONS:
                    raise ValueError("不支持此判断条件")
                node.update(condition=condition, children=visit(item.get("children", []), depth + 1),
                            otherwise=visit(item.get("otherwise", []), depth + 1))
            elif kind == "comment":
                text = item.get("text", "注释")
                if not isinstance(text, str) or len(text) > 500:
                    raise ValueError("注释需要 500 个字符以内的文字")
                text.encode("utf-8")
                node["text"] = text
            result.append(node)
        return result

    return visit(raw, 0)


def parse_script(source: str) -> list[dict]:
    if not isinstance(source, str) or len(source) > 100_000:
        raise ValueError("脚本超过 100 KB")
    try:
        module = ast.parse(source)
    except SyntaxError as exc:
        raise ValueError(f"第 {exc.lineno} 行：{exc.msg}") from None
    except (ValueError, RecursionError) as exc:
        raise ValueError("脚本语法或嵌套结构无效") from exc

    def literal(node: ast.AST) -> Any:
        try:
            return ast.literal_eval(node)
        except (ValueError, TypeError, SyntaxError, RecursionError):
            raise ValueError("参数只允许数值、字符串或关节角度列表") from None

    def block(items: list[ast.stmt], depth: int = 0) -> list[dict]:
        if depth > MAX_DEPTH:
            raise ValueError("程序嵌套超过 8 层")
        result = []
        for statement in items:
            try:
                if isinstance(statement, ast.Pass):
                    continue
                if isinstance(statement, ast.For):
                    call = statement.iter
                    if (not isinstance(statement.target, ast.Name) or not isinstance(call, ast.Call)
                            or not isinstance(call.func, ast.Name) or call.func.id != "range"
                            or len(call.args) != 1 or call.keywords or statement.orelse):
                        raise ValueError("循环格式：for _ in range(次数):")
                    node = {"type": "loop", "count": literal(call.args[0]),
                            "children": block(statement.body, depth + 1)}
                elif isinstance(statement, ast.If):
                    condition = statement.test
                    conditions = {"gripper_is_open": "gripper_open", "gripper_is_closed": "gripper_closed",
                                  "robot_is_enabled": "enabled", "robot_is_connected": "online"}
                    if (not isinstance(condition, ast.Call) or not isinstance(condition.func, ast.Name)
                            or condition.func.id not in conditions or condition.args or condition.keywords):
                        raise ValueError("判断支持 gripper_is_open/closed、robot_is_enabled/connected()")
                    node = {"type": "if", "condition": conditions[condition.func.id],
                            "children": block(statement.body, depth + 1),
                            "otherwise": block(statement.orelse, depth + 1)}
                elif isinstance(statement, ast.Expr) and isinstance(statement.value, ast.Call):
                    call = statement.value
                    if not isinstance(call.func, ast.Name) or any(k.arg is None for k in call.keywords):
                        raise ValueError("只允许调用 FAFU 程序指令")
                    name = call.func.id
                    args = [literal(x) for x in call.args]
                    kw = {k.arg: literal(k.value) for k in call.keywords}
                    if len(kw) != len(call.keywords):
                        raise ValueError("参数重复")
                    if name == "movej" and len(args) == 1 and set(kw) <= {"speed"}:
                        node = {"type": "movej", "point" if isinstance(args[0], str) else "q": args[0], **kw}
                    elif name in ("gripper_open", "gripper_close") and not args and set(kw) <= {"effort", "release_at"}:
                        node = {"type": "gripper", "open": name == "gripper_open", **kw}
                    elif name in ("sleep", "wait") and len(args) == 1 and not kw:
                        node = {"type": "wait", "seconds": args[0]}
                    elif name == "replay" and len(args) == 1 and set(kw) <= {"rate", "speed"}:
                        node = {"type": "replay", "file": args[0], **kw}
                    elif name == "comment" and len(args) == 1 and isinstance(args[0], str) and not kw:
                        node = {"type": "comment", "text": args[0]}
                    else:
                        raise ValueError(f"未知指令或参数不匹配：{name}")
                else:
                    raise ValueError("仅支持运动、夹爪、等待、回放、for 循环和 if 判断")
                result.append(node)
            except ValueError as exc:
                raise ValueError(f"第 {statement.lineno} 行：{exc}") from None
        return result

    return validate_tree(block(module.body))


def format_script(nodes: list[dict], depth: int = 0) -> str:
    lines = []
    def quote(x):
        # 保留双精度。默认 :g 只有六位有效数字，切换视图会改写速度和等待时间。
        if isinstance(x, float) and x.is_integer():
            x = int(x)
        return json.dumps(x, ensure_ascii=False, allow_nan=False)

    for node in nodes:
        kind = node["type"]
        if kind == "movej":
            text = f"movej({quote(node.get('point', node.get('q')))}, speed={quote(node['speed'])})"
        elif kind == "gripper":
            release = f", release_at={quote(node['release_at'])}" if "release_at" in node else ""
            text = f"gripper_{'open' if node['open'] else 'close'}(effort={node['effort']}{release})"
        elif kind == "wait":
            text = f"sleep({quote(node['seconds'])})"
        elif kind == "replay":
            text = f"replay({quote(node['file'])}, rate={quote(node['rate'])}, speed={quote(node['speed'])})"
        elif kind == "comment":
            text = f"comment({quote(node['text'])})"
        else:
            condition = {"gripper_open": "gripper_is_open", "gripper_closed": "gripper_is_closed",
                         "enabled": "robot_is_enabled", "online": "robot_is_connected"}
            text = (f"for _ in range({node['count']}):" if kind == "loop"
                    else f"if {condition[node['condition']]}():")
            lines.append("    " * depth + text)
            lines.append(format_script(node["children"], depth + 1) or "    " * (depth + 1) + "pass")
            if kind == "if" and node["otherwise"]:
                lines.append("    " * depth + "else:")
                lines.append(format_script(node["otherwise"], depth + 1))
            continue
        lines.append("    " * depth + text)
    return "\n".join(lines)


def content_hash(data) -> str:
    """对已验证的结构取摘要，忽略缩进和换行差异，保留参数和执行顺序。"""
    return hashlib.sha256(json.dumps(data, ensure_ascii=False, sort_keys=True, allow_nan=False,
                                     separators=(",", ":")).encode("utf-8")).hexdigest()


def import_points(source: str) -> list[dict]:
    if not isinstance(source, str) or len(source.encode("utf-8")) > 1024 * 1024:
        raise ValueError("路点文件需要 1 MiB 以内的 UTF-8 JSON")
    try:
        data = control_json.loads(source)
    except (ValueError, RecursionError) as exc:
        raise ValueError(f"路点文件无效 {exc}") from exc
    return validate_points(data if isinstance(data, list) else _envelope(data, "waypoints"))


_UNCHECKED = object()


class WorkbenchStore:
    def __init__(self, root: Path | None = None) -> None:
        self.root = Path(root) if root is not None else recordings_dir() / "workspace"

    def _read(self, path: Path, default: Any) -> Any:
        if not path.exists():
            return copy.deepcopy(default)
        with path.open("rb") as source:
            raw = source.read(MAX_ASSET_BYTES + 1)
        if len(raw) > MAX_ASSET_BYTES:
            raise ValueError("工作台文件超过 4 MiB")
        return control_json.loads(raw)

    def _write(self, path: Path, data: Any) -> None:
        path.parent.mkdir(parents=True, exist_ok=True)
        raw = json.dumps(data, ensure_ascii=False, indent=2, allow_nan=False).encode("utf-8")
        if len(raw) > MAX_ASSET_BYTES:
            raise ValueError("工作台文件超过 4 MiB")
        # 仅清理本次独占创建的临时文件，写完再原子替换，不能覆盖同名草稿。
        stream = tempfile.NamedTemporaryFile(dir=path.parent, suffix=".tmp", delete=False)
        temporary = Path(stream.name)
        try:
            with stream:
                stream.write(raw)
            temporary.replace(path)
        finally:
            temporary.unlink(missing_ok=True)

    def points(self) -> list[dict]:
        with _STORE_LOCK:
            return validate_points(self._read(self.root / "waypoints.json", []))

    def save_points(self, points: Any, *, expected_sha256=_UNCHECKED) -> list[dict]:
        result = validate_points(points)
        with _STORE_LOCK:
            if expected_sha256 is not _UNCHECKED and expected_sha256 != content_hash(self.points()):
                raise ValueError("路点库已变化，未覆盖其他修改。请先保留草稿，再刷新页面核对")
            self._write(self.root / "waypoints.json", result)
        return result

    def catalog(self) -> dict:
        with _STORE_LOCK:
            directory = self.root / "programs"
            files = sorted(directory.glob("*.json")) if directory.exists() else []
            points = self.points()
            return {"waypoints": points, "points_sha256": content_hash(points),
                    "programs": [p.stem for p in files if not p.is_symlink()]}

    def load(self, name: str) -> dict:
        with _STORE_LOCK:
            path = self.root / "programs" / (asset_name(name) + ".json")
            if path.is_symlink() or not path.is_file():
                raise ValueError("程序不存在或路径无效")
            data = self._read(path, {})
            nodes = validate_tree(_envelope(data, "nodes"))
            return {"name": path.stem, "nodes": nodes, "script": format_script(nodes),
                    "program_sha256": content_hash(nodes)}

    def _program_path(self, name, expected):
        path = self.root / "programs" / (asset_name(name) + ".json")
        if path.is_symlink():
            raise ValueError("程序路径无效")
        if expected is not _UNCHECKED:
            current = self.load(name)["program_sha256"] if path.exists() else None
            if current != expected:
                raise ValueError("程序文件已变化，操作未执行。请先另存草稿或重新打开核对")
        return path

    def save(self, name: str, nodes: Any, *, expected_sha256=_UNCHECKED) -> dict:
        name, nodes = asset_name(name), validate_tree(nodes)
        with _STORE_LOCK:
            path = self._program_path(name, expected_sha256)
            self._write(path, {"version": 1, "nodes": nodes})
        return {"name": name, "nodes": nodes, "script": format_script(nodes),
                "program_sha256": content_hash(nodes)}

    def delete(self, name: str, *, expected_sha256=_UNCHECKED) -> None:
        with _STORE_LOCK:
            self._program_path(name, expected_sha256).unlink()
