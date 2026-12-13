"""笛卡尔规划只生成关节候选点。适配器负责设备授权、起点交接和整段几何校验。"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Callable

from robot_station.adapters.fafu_kin import (
    ORI_ACK_TOL_RAD, apply_delta_pose, as_rotation,
    checked_cartesian_pose, interpolate_rotation, inverse, orientation_ack_tol_rad,
    orientation_error_rad, position_ack_tol_m, rpy_to_matrix, step_cartesian, xyz_err,
)
from robot_station.control_data import checked_degrees, six, vector
from robot_station.grav_urdf import ModelBinding

WAYPOINT_SPACING_M = .012


@dataclass(frozen=True, slots=True)
class CartesianPlanner:
    binding: ModelBinding
    forward: Callable
    sdk_inverse: Callable | None = None

    def _point(self, q):
        if self.binding.model is None or self.binding.error:
            raise ValueError(self.binding.error or "笛卡尔规划缺少模型")
        angles = six(q, "逆解关节")
        checked_degrees(list(map(math.degrees, angles)), self.binding.limits, "逆解限位")
        return angles

    def _select(self, candidates, seed, xyz, rotation, position_tol, angle_tol):
        """两个求解器共用正解验收。无解可尝试其他候选，错误维度或非有限值直接失败。"""
        accepted = []
        for candidate in candidates:
            if candidate is None:
                continue
            q = self._point(candidate)
            pos, ori = self.forward(q)
            distance = xyz_err(pos, xyz)
            orientation = orientation_error_rad(ori, rotation)
            if distance <= position_tol and orientation <= angle_tol:
                # 误差均合格时优先延续当前关节构型，避免解支间的大幅跳变。
                accepted.append((max(abs(a-b) for a,b in zip(q, seed)), distance, orientation, q))
        return min(accepted)[-1] if accepted else None

    def _solve(self, xyz, rotation, seed, position_tol, angle_tol, *, final=False):
        candidates = []
        if final and self.sdk_inverse is not None:
            try:
                solved = self.sdk_inverse(xyz, rotation, is_euler=False, is_radians=True,
                                          init_q=seed, multi_init=False)
            except Exception as exc:
                raise RuntimeError(f"SDK 逆解失败 {exc}") from exc
            candidates.append(solved)
        station = inverse(xyz, rotation=rotation, seed_rad=seed, is_euler=False,
                          model=self.binding.model, limits=self.binding.limits,
                          max_iter=80 if final else 40)
        candidates.append(station)
        return self._select(candidates, seed, xyz, rotation, position_tol, angle_tol)

    def increment(self, start, dxyz, drpy_deg):
        """跟随只求一拍。必须向目标取得实质进展，不能把原姿态当成小步成功。"""
        q = self._point(start)
        pos, ori = self.forward(q)
        delta = vector(dxyz, 3, "平移增量")
        rotation = [math.radians(x) for x in vector(drpy_deg, 3, "旋转增量")]
        xyz, goal = apply_delta_pose(pos, ori, delta, rotation)
        distance = math.dist(pos, xyz)
        angle = orientation_error_rad(ori, goal)
        position_tol = position_ack_tol_m(distance)
        translation_only = not any(rotation)
        angle_tol = ORI_ACK_TOL_RAD if translation_only else orientation_ack_tol_rad(angle)
        step = step_cartesian(q, delta, rotation, model=self.binding.model, limits=self.binding.limits)
        accepted = self._select([step], q, xyz, goal, position_tol, angle_tol)
        if accepted is not None:
            return accepted
        # 零位附近雅可比矩阵可能降秩。纯平移也可以求位置解，但仍需通过同一姿态上限。
        if translation_only:
            candidate = inverse(xyz, rotation=goal, seed_rad=q, is_euler=False,
                                model=self.binding.model, limits=self.binding.limits,
                                max_iter=24, ori_weight=0.)
            accepted = self._select([candidate], q, xyz, goal, position_tol, angle_tol)
            if accepted is not None:
                return accepted
        # 控制拍只用站控模型，不调用可阻塞的原生求解器。
        return self._solve(xyz, goal, q, position_tol, angle_tol)

    def path(self, start, xyz_m, rpy_deg):
        """全程插值位置和方向。每个路点同时满足位置、姿态和六轴限位才能返回路径。"""
        xyz, rpy = checked_cartesian_pose(xyz_m, rpy_deg)
        goal = rpy_to_matrix([math.radians(v) for v in rpy])
        q = self._point(start)
        origin, orientation = self.forward(q)
        orientation = as_rotation(orientation)
        distance = xyz_err(origin, xyz)
        angle = orientation_error_rad(orientation, goal)
        count = max(1, min(48, math.ceil(distance / WAYPOINT_SPACING_M)), math.ceil(angle / (2*ORI_ACK_TOL_RAD)))
        position_tol = position_ack_tol_m(distance)
        angle_tol = orientation_ack_tol_rad(angle)
        points = []
        for i in range(1, count+1):
            t = i/count
            pos = [a + (b-a)*t for a,b in zip(origin, xyz)]
            rotation = interpolate_rotation(orientation, goal, t)
            q = self._solve(pos, rotation, q, position_tol, angle_tol, final=i == count)
            if q is None:
                return None
            points.append(q)
        return points
