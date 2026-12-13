"""从选定的串联模型计算工具点高度。只约束此点，不代表整臂或环境碰撞检测。"""
from __future__ import annotations

import math

import numpy as np

from robot_station.adapters.fafu_kin import URDF_JOINTS, URDF_TOOL_XYZ
from robot_station.control_data import checked_degrees, joint_limits, six
from robot_station.trajectory_data import check_cancel

HOME_Z_FLOOR_M = .14
J3_SEARCH_MAX_DEG = 130.


def tool_heights(q, model):
    """批量 FK 只传播旋转矩阵最后一行，逐帧求所选 URDF 的工具端 Z。"""
    z = np.zeros(len(q))
    row = np.zeros((len(q), 3))
    row[:, 2] = 1.0
    for angle, (xyz, axis) in zip(q.T, model.joints):
        z += np.einsum("ij,j->i", row, xyz)
        c, s = np.cos(angle)[:, None], np.sin(angle)[:, None]
        dot = np.einsum("ij,j->i", row, axis)[:, None]
        row = row*c + np.cross(row, axis)*s + (1.0-c)*dot*axis
    result = z + np.einsum("ij,j->i", row, model.tool_xyz)
    if not np.isfinite(result).all():
        raise ValueError("工具高度出现非有限数")
    return result


class JointGeometry:
    """规划、预检与实际交接使用同一条关节插值和工具高度判据，外部角度用度。"""

    def __init__(self, limits, model):
        self.limits = joint_limits(limits)
        # 只供未连接前的离线几何预览使用默认链。执行入口必须提供已选择的模型。
        self.joints = model.joints if model is not None else URDF_JOINTS
        self.tool = model.tool_xyz if model is not None else URDF_TOOL_XYZ
        self.lengths = tuple(math.hypot(*xyz) for xyz, _ in self.joints[1:]) + (math.hypot(*self.tool),)

    def height(self, radians):
        # 仅计算基坐标系 z 方向的一行旋转矩阵，短段无需构造批量数组。
        a, b, c, z = 0., 0., 1., 0.
        for angle, (xyz, axis) in zip(radians, self.joints, strict=True):
            z += a*xyz[0] + b*xyz[1] + c*xyz[2]
            x, y, w = axis
            co, si = math.cos(angle), math.sin(angle)
            k = (a*x + b*y + c*w)*(1.-co)
            a, b, c = (a*co+(b*w-c*y)*si+k*x, b*co+(c*x-a*w)*si+k*y, c*co+(a*y-b*x)*si+k*w)
        result = z + a*self.tool[0] + b*self.tool[1] + c*self.tool[2]
        if not math.isfinite(result):
            raise ValueError("工具高度出现非有限数")
        return result

    def _interval(self, start, end, za, zb, error, depth=0):
        low = min(za, zb) - HOME_Z_FLOOR_M
        if low < 0:
            return False
        if low >= error:
            return True
        # 无法在细分预算内证明整个区间满足下限就拒绝。
        if depth == 12:
            return False
        mid = tuple((x+y)*.5 for x, y in zip(start, end))
        zm = self.height(mid)
        return (self._interval(start, mid, za, zm, error*.25, depth+1)
                and self._interval(mid, end, zm, zb, error*.25, depth+1))

    def clear(self, start, end):
        a, b = tuple(map(math.radians, six(start))), tuple(map(math.radians, six(end)))
        # 单位区间内，连杆向量旋转的二阶导模长不超过长度乘前序轴角增量绝对值之和的平方。
        # 弦线插值误差不超过二阶导上界的 1/8，细分一次后上界缩小到 1/4。
        turn = bound = 0.
        for length, x, y in zip(self.lengths, a, b, strict=True):
            turn += abs(y-x)
            bound += length * turn * turn
        return self._interval(a, b, self.height(a), self.height(b), bound/8.)

    def check_block(self, q, z, phase, offset, cancel):
        """对轨迹大块批量求界，只细分靠近下限且无法直接判定的区间。"""
        turns = np.cumsum(np.abs(np.diff(q, axis=0)), axis=1)
        errors = np.einsum("ij,j->i", turns*turns, self.lengths)/8.
        for i in np.flatnonzero(np.minimum(z[:-1], z[1:]) - HOME_Z_FLOOR_M < errors):
            check_cancel(cancel)
            if not self._interval(q[i], q[i+1], z[i], z[i+1], errors[i]):
                raise ValueError(f"{phase}第 {offset+i+1}–{offset+i+2} 帧之间工具高度不满足 {HOME_Z_FLOOR_M} m 下限")

    def via(self, start, goal, *, purpose="movej"):
        """必要时先抬 J3。回放接近保留腕部角，不把到零位的策略套到录制段。"""
        now = checked_degrees(start, self.limits, "路径起点")
        goal = checked_degrees(goal, self.limits, "路径目标")
        lowering = now[1] > 55 and goal[1] < min(now[1]-8, 52)
        if (purpose == "movej" and not lowering) or self.clear(now, goal):
            return [goal]
        via = now.copy()
        if purpose != "approach":
            via[4] = via[5] = 0.
        low = now[2]
        high = min(self.limits[2][1], max(low, J3_SEARCH_MAX_DEG))
        for _ in range(16):
            via[2] = (low+high)*.5
            if self.clear(via, goal):
                high = via[2]
            else:
                low = via[2]
        via[2] = high
        checked_degrees(via, self.limits, "过渡点")
        return [via, goal] if max(abs(x-y) for x, y in zip(via, goal)) >= 6. else [goal]

    def require(self, start, points, phase):
        prior = checked_degrees(start, self.limits, "路径起点")
        for goal in points:
            checked_degrees(goal, self.limits, "路径目标")
            if not self.clear(prior, goal):
                raise ValueError(f"{phase}工具高度不满足 {HOME_Z_FLOOR_M} m 下限")
            prior = goal
