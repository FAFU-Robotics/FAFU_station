"""作业运行实例。设备写入仍由运动进程统一仲裁，执行器只接受本次操作的结果。"""
from __future__ import annotations

import itertools
import math
import threading
import uuid
from dataclasses import asdict, dataclass

from robot_station.action_evidence import (
    ARRIVAL_TIMEOUT_S, CONTACT_EFFORT_FRACTION, GRIP_TIMEOUT_S, at_pose,
)
from robot_station.control_data import number, six
from robot_station.feedback import GRIP_TOL_DEG, STILL_DEG_S, device_problem, grip_endpoint


@dataclass
class Block:
    nodes: tuple
    remaining: int = 1
    index: int = 0


def _current_node(node):
    """只发布已冻结的动作参数，不让观察窗口用自己草稿里的同名编号推断动作。"""
    if not node:
        return None
    result = {key: node[key] for key in ("id", "type", "point", "speed", "open", "effort", "release_at",
                                        "seconds", "file", "rate") if key in node}
    for key in ("q", "release_q"):
        if key in node:
            result[key] = list(node[key])
    if "trajectory" in node:
        result["sha256"] = node["trajectory"].sha256
    return result


class ProgramRunner:
    # 两条网络通道上的状态可能交叉到达。实例间共用单调序号以拒绝滞后状态。
    _sequence = itertools.count(1)

    def __init__(self, name="", *, single=False, scale=1.0, trace=None):
        self.name = name
        self.run_id = uuid.uuid4().hex if name else ""
        self.status = "preparing" if name else "idle"
        self._state_lock = threading.RLock()
        self.state_seq = next(self._sequence)
        self._phase = self.status
        self.single, self.scale = single, scale
        self.trace = trace
        self.plan = self.current = None
        self.stack = []
        self.error = self.operation = self.last_result = ""
        self.completed = self.instances = 0
        self.carry = None
        self.dispatched = False
        self.checkpoint = {}
        self.paused_at = self.after = None
        self.started_at = self.deadline = 0.0
        self.joint_id = None
        self.binding = None
        self.grip_id = None
        self.last_grip_status = None
        self.sent = False
        self._last_log = None
        self._trace_lost = 0
        self._revoked = False

    @property
    def phase(self):
        return self._phase

    @phase.setter
    def phase(self, value):
        with self._state_lock:
            if not self._revoked:
                self._phase = value

    def _transition(self, status, phase=None):
        # 不在状态锁内执行设备、预检或等待。被撤销的旧线程永远不能覆盖终态。
        with self._state_lock:
            if self._revoked:
                return False
            self.status, self._phase = status, phase or status
            self.state_seq = next(self._sequence)
            return True

    @property
    def active(self):
        return self.status in ("preparing", "running", "pausing", "paused", "stopping")

    @property
    def needs_grip(self):
        return bool(self.carry or (self.current and self.current.get("needs_m7")))

    def snapshot(self):
        with self._state_lock:
            return self._snapshot()

    def _snapshot(self):
        node = self.current or {}
        return {"state_seq": self.state_seq, "status": self.status, "name": self.name,
                "current_id": node.get("id", ""), "current_node": _current_node(node),
                "current_type": node.get("type", ""), "completed": self.completed,
                "error": self.error, "run_id": self.run_id, "operation": self.operation,
                "instance": self.instances, "phase": self.phase, "last_result": self.last_result,
                "plan_sha256": self.plan.sha256 if self.plan else "", "speed_scale": self.scale,
                "effective_rate": node.get("effective_rate"), "effective_speed": node.get("effective_speed"),
                "holding": "unknown" if self.carry and not self.active else bool(self.carry),
                "checkpoint": dict(self.checkpoint) if self.status in ("pausing", "paused", "stopping", "error") else {},
                "trace_dropped": self.trace.dropped if self.trace else self._trace_lost}

    def log(self, label, now, arm=None, **more):
        if not self.trace or (self._revoked and label != self.status):
            return
        row = {"t": now, "state_seq": self.state_seq, "event": label, "run": self.run_id, "op": self.operation,
               "node": (self.current or {}).get("id"), "phase": self.phase, **more}
        if arm is not None:
            row.update(joint_serial=arm.joint_serial, sent_at=arm.joint_sent_at,
                       q=arm.feedback_deg, target=arm.target_deg, gripper=dict(arm.gripper_action),
                       replay=dict(arm.replay_result), writer_error=arm.writer_error,
                       interruption=dict(arm.interruption),
                       feedback={mid: sample.wire() for mid, sample in arm.samples.items()})
        self.trace.put(row)

    def activate(self, plan, snap, now, binding):
        if self.status != "preparing" or self._revoked:
            raise ValueError("预检已取消")
        if plan.requires_grasp and snap.backend not in ("sim", "mock"):
            raise ValueError("当前设备没有已验证的独立夹持确认信号，不能自动搬运")
        self.check_health(snap, now, gripper=plan.needs_m7)
        with self._state_lock:
            if self.status != "preparing" or self._revoked:
                raise ValueError("预检已取消")
            self.plan, self.binding = plan, binding
            self.stack = [Block(plan.nodes)]
            self._transition("running", "ready")
        self.log("ready", now, snap, model=plan.spec.model.sha256, plan=plan.sha256,
                 files=plan.sources, scale=plan.scale, backend=snap.backend, binding=asdict(binding))

    def stop(self, reason="", *, now=None, arm=None):
        with self._state_lock:
            if not self._transition("error" if reason else "stopped"):
                return
            self._revoked = True
            self.error = reason
        self.log(self.status, now, arm, reason=reason, holding_unknown=bool(self.carry))

    def check_health(self, snap, now, *, gripper=None):
        error = device_problem(snap, now, gripper=self.needs_grip if gripper is None else gripper)
        if error:
            raise ValueError(error)
        if snap.ctrl_mode != "Position" or not snap.command_enabled:
            raise ValueError("尚未取得完整 Position 写入权限")
        if self.plan and self.plan.spec.model.sha256 != snap.model_sha256:
            raise ValueError("运行期间机械臂模型发生变化")
        if self.carry:
            node = self.current or {}
            if node.get("type") == "gripper" and node["open"] and self.dispatched:
                return
            g = snap.samples[7]
            if (snap.grip_confirmed is not True or abs(g.degrees-self.carry["degree"]) > GRIP_TOL_DEG
                    or abs(g.torque) < self.carry["threshold"] or abs(g.deg_s) > STILL_DEG_S):
                raise ValueError("夹持证据失效，工件状态未知")

    def _select(self, snap, now):
        # 限制一拍最多处理的结构节点，空分支与空循环也不能阻塞控制。
        for _ in range(32):
            if not self.stack:
                if self.carry:
                    raise ValueError("仍在持物，放置步骤未确认")
                self._transition("completed")
                self.log("completed", now, snap, completed=self.completed)
                return
            frame = self.stack[-1]
            if frame.index >= len(frame.nodes):
                frame.remaining -= 1
                if frame.remaining <= 0:
                    self.stack.pop()
                else:
                    frame.index = 0
                continue
            node = frame.nodes[frame.index]
            frame.index += 1
            kind = node["type"]
            if kind == "loop":
                if node["children"]:
                    self.stack.append(Block(node["children"], node["count"]))
            elif kind == "if":
                self.check_health(snap, now, gripper=bool(node["needs_m7"] or self.carry))
                if node["needs_m7"]:
                    grip = snap.samples[7]
                    opened = grip_endpoint(grip.degrees, self.plan.spec.gripper, grip.deg_s)
                    if opened is None or snap.gripper_action.get("status") in ("queued", "sending", "sent"):
                        raise ValueError("夹爪开合状态未知或未静止，禁止选择分支")
                    yes = opened if node["condition"] == "gripper_open" else not opened
                else:
                    yes = snap.online if node["condition"] == "online" else snap.enabled
                if not isinstance(yes, bool):
                    raise ValueError("条件状态未知")
                self.stack.append(Block(node["children"] if yes else node["otherwise"]))
            elif kind != "comment":
                self.current = node
                self.instances += 1
                self.operation = f"{self.run_id}-{self.instances}"
                self.dispatched = self.sent = False
                self.last_grip_status = self.grip_id = self.after = None
                self.joint_id = None
                self.phase = "dispatch"
                return

    def _dispatch(self, snap, now, dispatch, *, resume=False):
        node = self.current
        self.check_health(snap, now)
        kind = node["type"]
        if kind == "gripper" and self.carry:
            if not node["open"] or not at_pose(snap.samples, self.carry["pose"]):
                raise ValueError("尚未稳定到达指定放置路点，禁止释放工件")
        if self._revoked or self.status != "running":
            return
        self.joint_before = snap.joint_serial
        receipt = dispatch(node, self.operation, resume)
        if self._revoked:
            return
        # 仍在运动锁内。目标已经入队，但尚未进入下一次设备写入，发现错配时可以撤销。
        if kind == "movej":
            action_id = receipt.get("joint_id")
            if not isinstance(action_id, str) or not action_id or action_id == snap.joint_action.get("id"):
                raise ValueError("关节动作编号缺失或重复")
            goal = six(receipt.get("goal"), "关节回执目标")
            if any(abs(x-y) > 1e-9 for x, y in zip(goal, node["q"], strict=True)):
                raise ValueError("关节回执与预检目标不符")
            seconds = number(receipt.get("seconds"), "关节路径耗时", lo=0.)
            self.joint_id = action_id
            self.deadline = now + seconds * 1.25 + ARRIVAL_TIMEOUT_S
        elif kind == "gripper":
            action_id = receipt.get("grip_id")
            if type(action_id) is not int or action_id <= 0 or action_id == snap.gripper_action.get("id"):
                raise ValueError("夹爪动作编号缺失或重复")
            if receipt.get("open") is not node["open"] or receipt.get("effort") != node["effort"]:
                raise ValueError("夹爪回执与预检方向或力矩不符")
            self.grip_id = action_id
            self.deadline = now + GRIP_TIMEOUT_S
        elif kind == "replay":
            if (receipt.get("operation") != self.operation or receipt.get("sha256") != node["trajectory"].sha256
                    or receipt.get("rate") != node["effective_rate"]
                    or receipt.get("approach_speed") != node["effective_speed"]):
                raise ValueError("回放回执与预检结果不一致")
        elif kind == "wait":
            self.deadline = now + node["seconds"]
        self.dispatched = True
        self.started_at = now
        self.after = None
        self.sent = False
        self.phase = {"wait": "waiting", "movej": "moving", "replay": "approach",
                      "gripper": "wait_gripper"}[kind]
        self.log("continue" if resume else "dispatch", now, snap, receipt=receipt,
                 node_type=kind, rate=node.get("effective_rate"), speed=node.get("effective_speed"))

    def _grip_done(self, snap, now):
        action = snap.gripper_action
        if not self.grip_id or self.grip_id != action.get("id"):
            raise ValueError("夹爪操作编号不匹配")
        status = action.get("status")
        if status != self.last_grip_status:
            self.log("grip_"+str(status), now, snap)
            self.last_grip_status = status
        if status in ("queued", "sending", "sent"):
            return ""
        if status != "confirmed":
            raise ValueError(action.get("reason") or "夹爪结果未知")
        g, node = snap.samples[7], self.current
        if (action.get("source") != g.source or action.get("kind") != ("open" if node["open"] else "close")
                or action.get("effort") != node["effort"] or abs(g.deg_s) > STILL_DEG_S):
            raise ValueError("夹爪确认与本次动作不符")
        result = action.get("result")
        if "release_at" in node:
            if result != "contact" or snap.grip_confirmed is not True:
                raise ValueError("没有独立的夹持确认，禁止抬起或搬运")
            self.carry = {"pose": node["release_q"], "degree": g.degrees,
                          "threshold": node["effort"] * CONTACT_EFFORT_FRACTION}
            self.check_health(snap, now)
            return "grasp_confirmed"
        if result == "contact":
            raise ValueError("仅检测到接触，未到闭合终点且未确认夹持")
        target = self.plan.spec.gripper[int(node["open"])]
        if result != "at_angle" or abs(g.degrees-target) > GRIP_TOL_DEG:
            raise ValueError("夹爪角度未到位")
        if node["open"]:
            self.carry = None
            return "opened"
        return "closed_endpoint"

    def _progress(self, snap, now):
        node = self.current
        kind = node["type"]
        if kind == "wait":
            return "wait_elapsed" if now >= self.deadline else ""
        if kind == "replay":
            info = snap.replay_result
            if info.get("id") != self.operation or info.get("sha256") != node["trajectory"].sha256:
                raise ValueError("回放内容或动作编号不匹配")
            status = info.get("status")
            if status not in ("running", "completed"):
                raise ValueError(info.get("reason") or "回放中断")
            if info["phase"] != self.phase:
                self.phase = info["phase"]
                self.log("replay_phase", now, snap)
            if status == "completed":
                if snap.replay_active or info["phase"] != "completed" or snap.moving:
                    raise ValueError("回放终点结果与运动状态不一致")
                endpoint = list(map(math.degrees, node["trajectory"].sample(info["duration"])[0]))
                if not at_pose(snap.samples, endpoint):
                    raise ValueError("回放终点实测偏离目标")
                return "replay_verified"
            if not snap.replay_active:
                raise ValueError("回放缺少结束确认")
            return ""
        if now > self.deadline:
            raise ValueError("夹爪动作超时" if kind == "gripper" else "关节到位超时")
        if kind == "gripper":
            return self._grip_done(snap, now)
        event = snap.joint_action
        if event.get("id") != self.joint_id:
            raise ValueError("关节动作已变化，禁止使用其他操作的反馈")
        if event["status"] not in ("queued", "moving", "confirming", "confirmed"):
            raise ValueError(event.get("reason") or "关节运动已中断")
        if snap.joint_serial <= self.joint_before or snap.joint_sent_at is None:
            return ""
        if not self.sent:
            self.log("first_write", now, snap)
            self.sent = True
        if snap.joint_path_active or event.get("sent_at") is None:
            return ""
        if self.after is None:
            self.after = event["sent_at"]
            self.deadline = self.after + ARRIVAL_TIMEOUT_S
            self.phase = "confirming"
            self.log("last_write", now, snap)
        if event["status"] == "confirmed":
            if not at_pose(snap.samples, node["q"]) or snap.moving:
                raise ValueError("关节终点已偏离本次目标")
            return "joints_stable"
        return ""

    def request_stop(self, snap, now, stop_id, *, pause):
        if pause and self.status != "running":
            raise ValueError("当前程序不可暂停")
        if not self.active or self.status == "preparing":
            self.stop(now=now, arm=snap)
            return
        self.paused_at = now
        self.checkpoint = {
            "operation": self.operation, "stop_id": stop_id, "phase": self.phase,
            "requested_at": now, "request_deg": snap.feedback_deg,
            "remaining_wait": max(0.0, self.deadline-now) if self.phase == "waiting" else None,
            "grip_id": self.grip_id, "grip_status": snap.gripper_action.get("status"),
            "stack": [(block.index, block.remaining) for block in self.stack],
            "replay": dict(snap.replay_result) if snap.replay_active else {},
        }
        self._transition("pausing" if pause else "stopping")
        self.log(self.status, now, snap, checkpoint=self.checkpoint)

    def _observe_stop(self, snap, now):
        info = snap.interruption
        if info.get("id") != self.checkpoint["stop_id"]:
            raise ValueError("停止确认编号不匹配")
        if info["status"] == "stopping":
            if now-self.paused_at > ARRIVAL_TIMEOUT_S:
                raise ValueError("停止超时，未确认")
            return
        if info["status"] != "confirmed":
            raise ValueError(info.get("reason") or "停止未确认")
        self.checkpoint = {**self.checkpoint, "confirmed_at": info["confirmed_at"],
                           "stopped_deg": info["stopped_deg"], "stopped_grip": info["stopped_grip"],
                           "cancel": info["gripper"]}
        if self.status == "stopping":
            self.stop(now=now, arm=snap)
        else:
            self._transition("paused")
            self.log("paused", now, snap, checkpoint=self.checkpoint)

    def resume(self, snap, now, dispatch, *, single=False):
        if self.status != "paused" or self._revoked:
            raise ValueError("没有停止已确认的暂停程序")
        self.check_health(snap, now)
        cp = self.checkpoint
        if cp["cancel"] != "idle":
            raise ValueError("在途夹爪动作已中断，不能重发或跳过，请停止后重新预检")
        if not at_pose(snap.samples, cp["stopped_deg"]):
            raise ValueError("姿态偏离暂停位置，请停止后重新预检")
        if cp["stopped_grip"] is not None:
            g = snap.samples[7]
            if (g.problem(now) or abs(g.degrees - cp["stopped_grip"]) > GRIP_TOL_DEG
                    or abs(g.deg_s) > STILL_DEG_S):
                raise ValueError("夹爪偏离暂停位置")
        if self.dispatched and self.current["type"] == "replay":
            path = self.current["trajectory"]
            info = snap.replay_result
            if (info.get("status") != "paused" or info.get("id") != self.operation
                    or info.get("sha256") != path.sha256 or not snap.replay_active
                    or any(info.get(k) != cp["replay"].get(k) for k in ("phase", "cursor", "event", "gripper_id"))):
                raise ValueError("回放检查点已变化，请停止后重新预检")
            if info["phase"] != "approach":
                q, _ = path.sample(info["cursor"])
                if not at_pose(snap.samples, list(map(math.degrees, q))):
                    raise ValueError("实测偏离保留的轨迹点，请停止并重新预检")
        self.single = single
        if not self._transition("running", cp["phase"]):
            raise ValueError("作业已经撤销")
        if self.dispatched:
            kind = self.current["type"]
            if kind == "wait":
                self.deadline = now + cp["remaining_wait"]
            elif kind == "gripper":
                self.deadline += now-self.paused_at
            else:
                # 此后设备可能已收到恢复目标。异常由运动进程中断，不得直接回填暂停。
                self._dispatch(snap, now, dispatch, resume=True)
        self.paused_at = None
        self.checkpoint = {}
        self.log("resumed", now, snap)

    def _more_actions(self):
        def has_action(nodes):
            for item in nodes:
                kind = item["type"]
                if kind in ("loop", "if"):
                    if has_action(item["children"]) or has_action(item.get("otherwise", ())):
                        return True
                elif kind != "comment":
                    return True
            return False

        return any(has_action(block.nodes[block.index:]) or (block.remaining > 1 and has_action(block.nodes))
                   for block in self.stack)

    def tick(self, now, snap, dispatch):
        """一拍只处理一个动作实例。返回 pause 时由运动进程请求并核验停止。"""
        if not self.active or self._revoked or self.status == "preparing":
            return None
        self.check_health(snap, now)
        if self.status in ("pausing", "stopping"):
            self._observe_stop(snap, now)
            return None
        if self.status == "paused":
            return None
        if self.current is None:
            self._select(snap, now)
            if self.current is None:
                return None
        if not self.dispatched:
            self._dispatch(snap, now, dispatch)
            return None
        result = self._progress(snap, now)
        if not result or self._revoked:
            return None
        self.completed += 1
        self.last_result = result
        self.log("verified", now, snap, result=result)
        self.dispatched = False
        self.current = None
        self.phase = "ready"
        if self.single and self._more_actions():
            return "pause"
        if not self._more_actions():
            if self.carry:
                raise ValueError("工件释放尚未确认")
            self._transition("completed")
            self.log("completed", now, snap, completed=self.completed)
        return None
