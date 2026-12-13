"""一次作业的身份、准备线程、撤销和动作收据。控制拍不解析文件。"""
from __future__ import annotations

import math
import secrets
import threading
from dataclasses import dataclass, field

from robot_station.connection import valid_request_id
from robot_station.control_data import six
from robot_station.feedback import STILL_DEG_S, device_problem
from robot_station.recording import ENDPOINT_TOLERANCE_DEG
from robot_station.program_plan import ProgramReferences, prepare_program
from robot_station.program_runner import ProgramRunner
from robot_station.programs import number, validate_tree
from robot_station.world import ArmSnap


@dataclass(frozen=True, slots=True)
class DeviceBinding:
    """程序和按住移动共用同一份设备约束。反馈内容可变，设备来源不能偷换。"""
    session: str
    owner_epoch: int
    control_epoch: int
    backend: str
    sources: tuple[tuple[int, str], ...]
    model_sha256: str
    limits: tuple[tuple[float, float], ...]
    gripper_limits: tuple[float, ...]
    effort_limit: int | None

    @classmethod
    def capture(cls, session: str, owner_epoch: int, snap: ArmSnap):
        sources = tuple(sorted((mid, state.source) for mid, state in snap.samples.items()))
        return cls(session, owner_epoch, snap.control_epoch, snap.backend, sources, snap.model_sha256,
                   tuple(map(tuple, snap.limits or ())), tuple(snap.gripper_limits or ()),
                   snap.gripper_effort_limit if snap.has_gripper else None)

    def same_device(self, snap):
        # 允许原操作者已断开时取消动作，但绝不向更换过的设备提交停止位置。
        return self == self.capture(self.session, self.owner_epoch, snap)

    def same_session(self, session, owner_epoch):
        return self.session == session and self.owner_epoch == owner_epoch


@dataclass(slots=True)
class EndpointHold:
    """一次按住移动。读文件只是准备，收到同一窗口的新凭据才允许起动。"""
    id: str
    owner: str
    binding: DeviceBinding
    target: tuple[float, ...]
    touch: float
    press: str = field(default_factory=lambda: secrets.token_hex(16))
    pending: bool = True

    @staticmethod
    def read_target(name, snap, expected):
        from robot_station.traj import resolve_traj_path
        from robot_station.trajectory_data import read_trajectory

        data = read_trajectory(resolve_traj_path(name), limits=snap.limits, packed=True)
        data.channel.require_resolved()
        if (data.header or {}).get("model_sha256", snap.model_sha256) != snap.model_sha256:
            raise ValueError("轨迹模型与当前设备不一致")
        if expected is not None and expected != data.sha256:
            raise ValueError("轨迹内容已变更，请刷新预览")
        return tuple(map(math.degrees, data.frames.values[-7:-1]))

    def problem(self, snap, now, binding, gate, program_active):
        if (not gate.motion_allowed() or gate.owner != self.owner or self.binding != binding or program_active):
            return "末点移动控制会话或设备来源已变化"
        return device_problem(snap, now) or ("" if snap.command_enabled else "末点移动写入权限失效")

    def reached(self, snap):
        if (snap.joint_path_active or snap.joint_action.get("status") in ("queued", "moving", "confirming")
                or snap.feedback_deg is None):
            return False
        return all(abs(snap.samples[i].degrees - q) <= ENDPOINT_TOLERANCE_DEG
                   and abs(snap.samples[i].deg_s) <= STILL_DEG_S for i, q in enumerate(six(self.target), 1))


class RequestHistory:
    """窗口内近期已受理的运行和末点按压请求。合法的整数 0 也必须去重。"""

    def __init__(self):
        self._seen = {}

    def check(self, client, session, value, *, endpoint=False):
        if value is None and not endpoint:
            return None
        if not valid_request_id(value):
            raise ValueError("操作请求编号无效")
        key = (client, session, "endpoint" if endpoint else "run", str(value))
        if key in self._seen:
            if endpoint:
                raise ValueError("此按住请求已结束，请松开后重试")
            raise ValueError("此运行请求已受理，拒绝重复启动")
        return key

    def remember(self, key):
        if key is None:
            return
        if len(self._seen) >= 512:
            self._seen.pop(next(iter(self._seen)))
        self._seen[key] = True


@dataclass(frozen=True, slots=True)
class ProgramRequest:
    """复制经语法检查的程序和引用。异步阶段不再接触客户端可变请求。"""
    name: str
    nodes: list
    scale: float
    references: ProgramReferences
    expected_sha256: str | None

    @classmethod
    def parse(cls, msg):
        scale = number(msg.get("speed_scale", 1), .1, 1, "速度倍率")
        nodes = validate_tree(msg.get("nodes"))
        if not nodes:
            raise ValueError("程序没有步骤")
        expected = msg.get("expected_sha256")
        if expected is not None and not isinstance(expected, str):
            raise ValueError("回放版本无效")
        return cls(str(msg.get("name") or "未命名程序")[:128], nodes, scale,
                   ProgramReferences.collect(nodes, msg), expected)

    def prepare(self, store, spec, start, cancel):
        plan = prepare_program(self.name, self.nodes, self.references.load_points(store), spec,
                               start_deg=start, scale=self.scale, cancel=cancel)
        self.references.verify(plan)
        if self.expected_sha256 is not None and (
                len(plan.sources) != 1 or plan.sources[0][1] != self.expected_sha256):
            raise ValueError("回放文件已变化，请重新预览")
        return plan


@dataclass(slots=True)
class ProgramSession:
    """作业实例及其准备线程使用相同生命周期。每次运行单独领取取消事件。"""
    runner: ProgramRunner = field(default_factory=ProgramRunner)
    owner: str = ""
    touched_at: float = 0.
    cancel: threading.Event = field(default_factory=threading.Event)
    worker: threading.Thread | None = None

    @classmethod
    def start(cls, request, cid, now, *, single, trace):
        return cls(ProgramRunner(request.name, scale=request.scale, single=single, trace=trace), cid, now)

    @property
    def preparing(self):
        return self.worker is not None and self.worker.is_alive()

    def require_access(self, cid, action, msg, *, strict, owner):
        running = self.runner
        if (strict and running.active and action in ("pause", "resume", "stop", "step")
                and not msg.get("run_id")):
            raise ValueError("请先核对当前程序实例")
        if "run_id" in msg and msg["run_id"] != running.run_id:
            raise ValueError("程序实例已变化，请核对后重新操作")
        if running.active and cid != self.owner:
            raise ValueError("请在启动程序的窗口中操作")
        if owner and owner != cid:
            raise ValueError("其他窗口持有控制权")

    def require_device(self, binding, gate):
        if self.runner.binding != binding or gate.owner != self.owner or not gate.motion_allowed():
            raise ValueError("作业连接、反馈来源、控制权或模型已发生变化")

    def prepare(self, request, store, spec, start, *, accept, fail):
        # 旧实例只持有自己的事件和回调。即便阻塞的文件读取稍后返回，也无法激活新实例。
        def build():
            if self.cancel.is_set():
                return
            try:
                plan = request.prepare(store, spec, start, self.cancel)
                if not self.cancel.is_set():
                    accept(plan)
            except Exception as exc:
                if not self.cancel.is_set():
                    fail(str(exc) or type(exc).__name__)

        if request.references.uses_points or request.references.trajectories:
            self.worker = threading.Thread(target=build, name="station-prepare", daemon=True)
            try:
                self.worker.start()
            except Exception as exc:
                self.worker = None
                fail(str(exc) or type(exc).__name__)
        else:
            build()
        if self.runner.status == "error":
            raise ValueError(self.runner.error)
        return self.runner.snapshot()


def dispatch_node(arm, node, operation, resume):
    """把节点翻译为一次适配器请求。收据用于关联后续实测，不能作为成功依据。"""
    kind = node["type"]
    if kind == "wait":
        return {"seconds": node["seconds"]}
    before = arm.submission_mark() if kind in ("movej", "gripper") else None
    if kind == "movej":
        error = arm.run_path([node["q"]], node["effective_speed"])
    elif kind == "gripper":
        if resume:
            raise ValueError("未经确认的夹爪动作不能重发")
        error = arm.set_gripper_open(node["open"], effort=node["effort"])
    elif kind == "replay":
        path = node["trajectory"]
        error = (arm.resume_replay(operation) if resume else
                 arm.replay_prepared(path, node["effective_rate"], node["effective_speed"], operation))
    else:
        raise ValueError("程序动作类型无效")
    if error:
        raise ValueError(error)
    if kind == "movej":
        return arm.joint_receipt(after=before)
    if kind == "gripper":
        return arm.gripper_receipt(after=before)
    return arm.replay_receipt(path, node["effective_rate"], node["effective_speed"], operation)
