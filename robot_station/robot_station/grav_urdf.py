"""Station-local URDF folder for gravity compensation.

Put 6-DoF ``.urdf`` files in ``<station>/urdf/`` (or ``STATION_URDF_DIR``).
Gravity / Gra+Fri / Impedance and drag-teach use the file selected on the page.
"""
from __future__ import annotations

import hashlib
import math
import os
import tempfile
import xml.etree.ElementTree as ET
import re
from dataclasses import dataclass
from pathlib import Path
from typing import Sequence

from robot_station import portable
from robot_station.asset_io import stable_reader
from robot_station.config import ROOT
from robot_station.control_data import bounds, joint_limits, number, vector

_SAFE_NAME = re.compile(r"^[A-Za-z0-9._-]+\.urdf$", re.IGNORECASE)
PREFERRED = (
    "fafu_baseV1.urdf",
    "fafu_baseV1_teach.urdf",
    "fafu_baseV1_d405.urdf",
    "fafu_baseV2.urdf",
)


@dataclass(frozen=True)
class UrdfDynamics:
    name: str
    path: Path
    sha256: str
    tool_xyz: tuple[float, float, float]
    tool_rpy: tuple[float, float, float]
    end_frame: str
    limits_rad: tuple[tuple[float, float], ...]
    masses: tuple[float, ...]
    coms: tuple[tuple[float, float, float], ...]
    joints: tuple[tuple[tuple[float, float, float], tuple[float, float, float]], ...]


    def effective_limits(self, configured) -> list[tuple[float, float]]:
        """角度限位始终从原配置和本次模型重新求交，切回旧模型不残留上一次缩窄。"""
        result = []
        for i, ((lo, hi), (lower, upper)) in enumerate(zip(joint_limits(configured), self.limits_rad), 1):
            result.append(bounds((max(lo, math.degrees(lower)), min(hi, math.degrees(upper))),
                                 f"J{i} 配置与模型的共同范围"))
        return list(joint_limits(result))


@dataclass(frozen=True, slots=True)
class ModelBinding:
    """绑定同一份解析结果和生效范围。控制器完成配置且选择保存成功后一次发布。"""
    model: UrdfDynamics | None
    limits: tuple[tuple[float, float], ...]
    files: tuple[str, ...]
    error: str = ""

    @classmethod
    def prepare(cls, model: UrdfDynamics, configured):
        return cls(model, tuple(model.effective_limits(configured)), tuple(list_gravity_urdfs()))

    @classmethod
    def initial(cls, configured):
        try:
            model = load_selected_dynamics()
            if model is None:
                raise ValueError("未找到可用的六轴 URDF")
            return cls.prepare(model, configured)
        except (OSError, ValueError) as exc:
            return cls(None, joint_limits(configured), (), str(exc))

    def snapshot(self):
        model = self.model
        return {
            "urdf": model.name if model else "",
            "urdf_files": list(self.files),
            "model_sha256": model.sha256 if model else "",
            "end_frame": model.end_frame if model else "",
            "model_error": self.error,
            "tool_xyz": list(model.tool_xyz) if model else None,
            "tool_rpy": list(model.tool_rpy) if model else None,
            "joint_chain": model.joints if model else None,
            "limits": [list(p) for p in self.limits],
        }


def urdf_dir() -> Path:
    if portable.is_portable():
        return portable.app_root() / "urdf"
    override = (os.environ.get("STATION_URDF_DIR") or "").strip()
    return Path(override) if override else ROOT / "urdf"


def list_gravity_urdfs(directory: str | Path | None = None) -> list[str]:
    # 空目录是配置错误的证据。读取列表不创建目录，也不从其他 SDK 拷入模型。
    root = Path(directory) if directory is not None else urdf_dir()
    return sorted(p.name for p in root.glob("*.urdf")
                  if _SAFE_NAME.fullmatch(p.name) and not p.is_symlink() and p.is_file())


def resolve_gravity_urdf(name: str, directory: str | Path | None = None) -> Path:
    raw = (name or "").strip()
    if not _SAFE_NAME.fullmatch(raw):
        raise FileNotFoundError("URDF 文件名不合法")
    root = (Path(directory) if directory is not None else urdf_dir()).resolve()
    path = root / raw
    if path.is_symlink() or path.resolve().parent != root or not path.is_file():
        raise FileNotFoundError(f"找不到站控目录内的 URDF {raw}")
    return path


def _selection_path(directory):
    if directory is None and portable.is_portable():
        # AppImage 每次可能挂载在不同的只读路径。只把选择写到用户设置目录。
        from robot_station.traj import user_recordings_dir

        return user_recordings_dir() / "workspace" / "gravity.selected"
    return (Path(directory) if directory is not None else urdf_dir()) / ".selected"


def _model_bytes(path: Path) -> bytes:
    with stable_reader(path, label="URDF") as (stream, _):
        return stream.read()


def _stored_selection(directory):
    names = list_gravity_urdfs(directory)
    marker = _selection_path(directory)
    if marker.is_file():
        # 旧版 .selected 仅含名称。新选择同时记录内容摘要。
        selection = marker.read_text(encoding="utf-8").splitlines()
        if len(selection) not in (1, 2):
            raise ValueError("重力模型选择记录损坏，请重新选择")
        choice = selection[0].strip()
        if choice not in names:
            raise FileNotFoundError(f"上次选用的模型不存在 {choice!r}")
        return choice, selection[1] if len(selection) == 2 else None
    return next((n for n in PREFERRED if n in names), names[0] if names else ""), None


def _check_model(digest, expected):
    if expected is not None and expected != digest:
        raise ValueError("URDF 内容已变化，请核对模型并重新选择")


def selected_urdf_name(directory: str | Path | None = None) -> str:
    name, expected = _stored_selection(directory)
    if expected is not None:
        path = resolve_gravity_urdf(name, directory)
        _check_model(hashlib.sha256(_model_bytes(path)).hexdigest(), expected)
    return name


def model_catalog():
    # 选择损坏时仍提供可选文件，允许离线重新核对和选择。
    files = []
    for name in list_gravity_urdfs():
        path = resolve_gravity_urdf(name)
        files.append({"name": name, "sha256": hashlib.sha256(_model_bytes(path)).hexdigest()})
    try:
        selected, error = selected_urdf_name(), ""
    except (ValueError, OSError) as exc:
        selected, error = "", str(exc)
    return {"dir": str(urdf_dir()), "files": files, "selected": selected, "error": error}


def persist_selected_urdf(name: str, directory: str | Path | None = None, *, expected_sha256=None) -> None:
    # 只有可解析且内容仍然匹配本次选择的模型才可以生效。
    model = load_urdf_dynamics(resolve_gravity_urdf(name, directory))
    _check_model(model.sha256, expected_sha256)
    marker = _selection_path(directory)
    marker.parent.mkdir(parents=True, exist_ok=True)
    temp = None
    try:
        with tempfile.NamedTemporaryFile(mode="w", encoding="utf-8", dir=marker.parent,
                                         prefix=".selected-", delete=False) as handle:
            temp = Path(handle.name)
            handle.write(model.name + "\n" + model.sha256 + "\n")
        temp.replace(marker)
    finally:
        if temp is not None:
            temp.unlink(missing_ok=True)


def _vec3(text: str) -> tuple[float, float, float]:
    xyz = vector([float(x) for x in text.split()], 3, "URDF 三维向量")
    return xyz[0], xyz[1], xyz[2]


def _parse_model(text: str):
    # 每个质量、原点和轴都从对应节点读取，避免跨 link 匹配到下一个惯性块。
    try:
        robot = ET.fromstring(text)
    except ET.ParseError as exc:
        raise ValueError(f"URDF XML 无效 {exc}") from exc
    if robot.tag != "robot":
        raise ValueError("需要 URDF robot 根节点")

    def by_name(tag):
        rows = robot.findall(tag)
        found = {el.get("name"): el for el in rows}
        if len(found) != len(rows) or None in found:
            raise ValueError(f"URDF 有重复或缺名的 {tag}")
        return found

    def one(node, tag):
        matches = node.findall(tag)
        if len(matches) != 1:
            raise ValueError(f"URDF {node.get('name', node.tag)} 需要唯一的 {tag}")
        return matches[0]

    links, joints = by_name("link"), by_name("joint")
    if "base_link" not in links:
        raise ValueError("URDF 缺少 base_link")
    masses, coms, chain, limits = [], [], [], []
    parent = "base_link"
    for i in range(1, 7):
        target = f"link{i}"
        if target not in links or f"joint{i}" not in joints:
            raise ValueError(f"缺少 {target} 或 joint{i}")
        inert = one(links[target], "inertial")
        mass = number(float(one(inert, "mass").get("value", "nan")), "质量", lo=0)
        if mass <= 0:
            raise ValueError(f"{target} 质量必须为正")
        masses.append(mass)
        coms.append(_vec3(one(inert, "origin").get("xyz", "")))
        joint = joints[f"joint{i}"]
        if (joint.get("type") != "revolute" or one(joint, "parent").get("link") != parent
                or one(joint, "child").get("link") != target):
            raise ValueError(f"joint{i} 必须按串联六轴结构定义")
        constraint = one(joint, "limit")
        limits.append(bounds([float(constraint.get(key, "nan")) for key in ("lower", "upper")],
                             f"URDF J{i} 限位"))
        origin = one(joint, "origin")
        if any(_vec3(origin.get("rpy", "0 0 0"))):
            raise ValueError(f"关节 {i} 存在当前动力学求解器不支持的固定旋转")
        axis = _vec3(one(joint, "axis").get("xyz", ""))
        if not math.isclose(math.hypot(*axis), 1.0, abs_tol=1e-6):
            raise ValueError(f"joint{i} 转轴未归一化")
        chain.append((_vec3(origin.get("xyz", "")), axis))
        parent = target

    # 没有工具节点时使用 URDF 明确描述的末端 link6，不擅自补工具长度。
    tool_xyz = tool_rpy = (0.0, 0.0, 0.0)
    end_frame = "link6"
    if "tool_link" in links or "tool_joint" in joints:
        tool = joints.get("tool_joint")
        if (tool is None or "tool_link" not in links or tool.get("type") != "fixed"
                or one(tool, "parent").get("link") != parent
                or one(tool, "child").get("link") != "tool_link"):
            raise ValueError("工具坐标系定义不完整")
        if links["tool_link"].find("inertial") is not None:
            raise ValueError("不支持独立的工具惯性块，不能省略工具载荷")
        origin = one(tool, "origin")
        tool_xyz = _vec3(origin.get("xyz", "0 0 0"))
        tool_rpy = _vec3(origin.get("rpy", "0 0 0"))
        end_frame = "tool_link"
    if len(joints) != (7 if end_frame == "tool_link" else 6):
        raise ValueError("模型含有额外关节，不能保证动力学与运动学一致")
    return tuple(masses), tuple(coms), tuple(chain), tool_xyz, tool_rpy, end_frame, tuple(limits)


def parse_urdf_dynamics(text: str):
    return _parse_model(text)[:3]


def load_urdf_dynamics(path: str | Path) -> UrdfDynamics:
    target = Path(path)
    data = _model_bytes(target)
    masses, coms, joints, tool, rpy, end, limits = _parse_model(data.decode("utf-8-sig"))
    return UrdfDynamics(name=target.name, path=target, masses=masses, coms=coms, joints=joints,
                        sha256=hashlib.sha256(data).hexdigest(), tool_xyz=tool, tool_rpy=rpy,
                        end_frame=end, limits_rad=limits)


def load_selected_dynamics(name: str | None = None, directory: str | Path | None = None,
                           *, expected_sha256=None) -> UrdfDynamics | None:
    choice = (name or "").strip()
    if not choice:
        choice, stored = _stored_selection(directory)
        if not choice:
            return None
        if expected_sha256 is None:
            expected_sha256 = stored
    model = load_urdf_dynamics(resolve_gravity_urdf(choice, directory))
    _check_model(model.sha256, expected_sha256)
    return model


def table_or_default(
    dyn: UrdfDynamics | None,
    default_masses: Sequence[float],
    default_coms: Sequence[Sequence[float]],
    default_joints: Sequence[tuple[Sequence[float], Sequence[float]]],
) -> tuple[
    tuple[float, ...],
    tuple[tuple[float, float, float], ...],
    tuple[tuple[tuple[float, float, float], tuple[float, float, float]], ...],
]:
    if dyn is None:
        masses = tuple(float(x) for x in default_masses)
        coms = tuple((float(c[0]), float(c[1]), float(c[2])) for c in default_coms)
        joints = tuple(
            ((float(o[0]), float(o[1]), float(o[2])), (float(a[0]), float(a[1]), float(a[2])))
            for o, a in default_joints
        )
        return masses, coms, joints
    return dyn.masses, dyn.coms, dyn.joints
