"""有限作业在第一次运动前冻结全部分支、路点、倍率、设备要求和每份录制。"""
from __future__ import annotations

import hashlib
import json
import math
from dataclasses import dataclass
from types import MappingProxyType

from robot_station.adapters.fafu_kin import forward_pose
from robot_station.control_data import gripper_effort, checked_degrees, number
from robot_station.programs import content_hash, validate_points, validate_tree
from robot_station.path_geometry import JointGeometry
from robot_station.traj import resolve_traj_path
from robot_station.trajectory_data import check_cancel
from robot_station.trajectory_playback import Budget, HOME_Z_FLOOR_M, PathSpec, approach_speed, prepare_file


@dataclass(frozen=True, slots=True)
class ProgramPlan:
    name: str
    nodes: tuple
    spec: PathSpec
    scale: float
    sha256: str
    sources: tuple[tuple[str, str], ...]
    needs_m7: bool
    requires_grasp: bool


@dataclass(frozen=True, slots=True)
class ProgramReferences:
    """遍历已验证的节点一次，复制调用方核对过的版本，后台准备不再访问原请求。"""
    uses_points: bool
    trajectories: frozenset[str]
    points_hash: str | None
    expected: tuple[tuple[str, str], ...] | None

    @classmethod
    def collect(cls, nodes, request):
        named, paths = False, set()
        stack = list(nodes)
        while stack:
            node = stack.pop()
            named |= "point" in node or "release_at" in node
            if node["type"] == "replay":
                paths.add(node["file"])
            stack.extend(node.get("children", ()))
            stack.extend(node.get("otherwise", ()))
        if "assets" not in request and "control_protocol" not in request:
            # 进程内直接调用可以选择仅按读取时内容准备。网页协议必须提交引用版本。
            return cls(named, frozenset(paths), None, None)
        assets = request.get("assets", {})
        if not isinstance(assets, dict):
            raise ValueError("请刷新后重新核对作业引用")
        points = assets.get("points_sha256")
        versions = assets.get("trajectories", {})
        if named and not isinstance(points, str):
            raise ValueError("请先刷新并核对路点库")
        if not isinstance(versions, dict) or any(not isinstance(versions.get(p), str) for p in paths):
            raise ValueError("请先刷新并核对全部引用轨迹")
        return cls(named, frozenset(paths), points if named else None,
                   tuple(sorted((p, versions[p]) for p in paths)))

    def load_points(self, store):
        if not self.uses_points:
            return []
        points = store.points()
        if self.points_hash is not None and self.points_hash != content_hash(points):
            raise ValueError("路点库已变化，请刷新后重新核对目标")
        return points

    def verify(self, plan):
        if self.expected is not None and self.expected != plan.sources:
            raise ValueError("程序引用的轨迹已变化，请刷新后重新预览")


def _pose(values, spec):
    q = checked_degrees(values, spec.limits, "路点限位")
    xyz, _, _ = forward_pose(list(map(math.radians, q)), model=spec.model)
    if xyz[2] < HOME_Z_FLOOR_M:
        raise ValueError(f"路点工具高度 {xyz[2]:.3f} m 低于 {HOME_Z_FLOOR_M} m")
    return tuple(q)


def prepare_program(name, nodes, points, spec, *, start_deg, scale=1, cancel=None):
    """禁止在运动拍或持有设备锁时调用。重复引用同一文件只读一次。"""
    scale = number(scale, "作业总倍率", lo=0.1, hi=1)
    nodes = validate_tree(nodes)
    if not nodes:
        raise ValueError("程序没有步骤")
    points = validate_points(points)
    lookup = {p["name"]: p["q"] for p in points}
    expanded = 0
    needs_m7 = requires_grasp = False
    assets = {}
    budget = Budget()

    def resolve(items, multiplier=1):
        nonlocal expanded, needs_m7, requires_grasp
        result = []
        for item in items:
            check_cancel(cancel)
            expanded += multiplier
            if expanded > 10000:
                raise ValueError("程序展开后超过 10000 步，请减少循环次数")
            node = dict(item)
            kind = node["type"]
            if kind == "movej":
                node["effective_speed"] = node["speed"] * scale
                if "point" in node:
                    if node["point"] not in lookup:
                        raise ValueError(f"找不到路点 {node['point']}")
                    node["q"] = lookup[node["point"]]
                node["q"] = _pose(node["q"], spec)
            elif kind == "replay":
                key = node["file"]
                rate = node["rate"] * scale
                node["effective_speed"] = approach_speed(node["speed"], scale)
                if key not in assets:
                    try:
                        assets[key] = prepare_file(resolve_traj_path(key), spec, rate=rate,
                                                   budget=budget, cancel=cancel)
                    except InterruptedError:
                        raise
                    except (OSError, ValueError) as exc:
                        raise ValueError(f"节点 {node['id']} 轨迹 {key} 预检失败 {exc}") from exc
                path = assets[key]
                path.check_rate(rate, spec)
                node.update(trajectory=path, effective_rate=rate, needs_m7=path.channel.active)
            elif kind == "gripper":
                try:
                    gripper_effort(node["effort"], spec.gripper_effort_limit)
                except ValueError as exc:
                    raise ValueError(f"节点 {node['id']} {exc}") from exc
                node["needs_m7"] = True
                if "release_at" in node:
                    requires_grasp = True
                    if node["release_at"] not in lookup:
                        raise ValueError(f"找不到放置路点 {node['release_at']}")
                    node["release_q"] = _pose(lookup[node["release_at"]], spec)
            elif kind == "loop":
                node["children"] = resolve(node["children"], multiplier * node["count"])
            elif kind == "if":
                node["needs_m7"] = node["condition"].startswith("gripper")
                node["children"] = resolve(node["children"], multiplier)
                node["otherwise"] = resolve(node["otherwise"], multiplier)
            needs_m7 |= bool(node.get("needs_m7"))
            result.append(MappingProxyType(node))
        return tuple(result)

    frozen = resolve(nodes)
    start = tuple(checked_degrees(start_deg, spec.limits, "作业起点"))
    _check_transitions(frozen, start, spec, cancel)
    if requires_grasp:
        _check_releases(frozen, cancel)
    sources = tuple((key, path.sha256) for key, path in sorted(assets.items()))
    digest = hashlib.sha256(json.dumps([nodes, points, start, scale, spec.limits, spec.gripper,
                                        spec.gripper_effort_limit, spec.max_speed, spec.model.sha256,
                                        sources], allow_nan=False, sort_keys=True).encode()).hexdigest()
    return ProgramPlan(name, frozen, spec, scale, digest, sources, needs_m7, requires_grasp)


def _check_transitions(nodes, start, spec, cancel):
    """静态枚举每一步的可能前序姿态，包括空分支、循环边和录制段首尾。"""
    geometry = JointGeometry(spec.limits, spec.model)
    checked = set()

    def visit(items, origins):
        for item in items:
            check_cancel(cancel)
            kind = item["type"]
            if kind == "loop":
                for _ in range(item["count"]):
                    result = visit(item["children"], origins)
                    if result == origins:
                        break
                    origins = result
            elif kind == "if":
                origins = visit(item["children"], origins) | visit(item["otherwise"], origins)
            elif kind in ("movej", "replay"):
                if kind == "movej":
                    purpose, goal, final = "movej", item["q"], item["q"]
                else:
                    path = item["trajectory"]
                    purpose = "approach"
                    goal = tuple(map(math.degrees, path.sample(0)[0]))
                    final = tuple(map(math.degrees, path.sample(path.duration)[0]))
                for prior in sorted(origins):
                    edge = (prior, goal, purpose)
                    if edge in checked:
                        continue
                    check_cancel(cancel)
                    points = geometry.via(prior, goal, purpose=purpose)
                    geometry.require(prior, points, f"节点 {item['id']} 的衔接段")
                    checked.add(edge)
                origins = {final}
        return origins

    visit(nodes, {start})


def _check_releases(nodes, cancel):
    """跨循环、条件分支验证持物到放置的交接，运行时另查实测与传感证据。"""
    def visit(items, states):
        for item in items:
            check_cancel(cancel)
            kind = item["type"]
            if kind == "loop":
                if not item["children"]:
                    continue
                for _ in range(item["count"]):
                    updated = visit(item["children"], states)
                    if updated == states:
                        break
                    states = updated
            elif kind == "if":
                states = visit(item["children"], states) | visit(item["otherwise"], states)
            elif kind == "movej":
                states = {(release, release is not None and release == item.get("point"))
                          for release, _ in states}
            elif kind == "replay":
                if item["needs_m7"] and any(release for release, _ in states):
                    raise ValueError("持物期间不能由轨迹通道替代明确的放置打开步骤")
                states = {(release, False) for release, _ in states}
            elif kind == "gripper":
                for release, placed in states:
                    if release and (not item["open"] or not placed):
                        raise ValueError(f"持物时只允许到达放置路点 {release} 后打开")
                states = {(item.get("release_at"), False)}
        return states

    if any(point for point, _ in visit(nodes, {(None, False)})):
        raise ValueError("程序含未完成的持物任务，请补齐放置和打开步骤")
