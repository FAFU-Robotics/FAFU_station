"""站控对 SDK 的有限扩展。设备配置和采集集合固定，按动作判断可用性。"""
from __future__ import annotations

import fafu_motor as pm
from fafu_feedback import FeedbackError, change_mode, check_mode_ages, field_problem, mode_errors
from fafu_robot_controller import (
    FEEDBACK_API, FafuRobotController as Controller, RobotState, RobotStateError,
)


class FafuRobotController(Controller):
    feedback_api = FEEDBACK_API

    def _validate_configuration(self, cfg):
        from robot_station.adapters.fafu_arm import FAFU_JOINT_MOTOR_MODELS
        from robot_station.adapters.fafu_kin import GRIPPER_EFFORT_MIN, GRIPPER_EFFORT_MAX

        super()._validate_configuration(cfg)
        if self._joint_motor_ids != list(range(1, 7)) or (self._has_gripper and self._gripper_motor_id != 7):
            raise ValueError("站控需要原始 J1–J6 顺序及独立 M7 配置")
        expected = dict(enumerate(FAFU_JOINT_MOTOR_MODELS, 1))
        if self._has_gripper:
            expected[7] = "M4438_30"
            if not GRIPPER_EFFORT_MIN <= cfg.gripper_max_torque_raw <= GRIPPER_EFFORT_MAX:
                raise ValueError("M7 配置力矩超出站控有效范围")
        for mid, model in expected.items():
            if cfg.motor_types.get(mid) != model or mid not in cfg.limits:
                raise ValueError(f"M{mid} 缺少限位或型号与站控不匹配")

    @property
    def gripper_online(self) -> bool:
        """实时检查缓存，启动时失联的 M7 重新回应后仍需核验模式。"""
        if not self._has_gripper:
            return False
        mid = self._gripper_motor_id
        state = self._ht.get_cached_state(mid)
        return not field_problem(state, mid) and not state.fault

    def _require_gripper_ready(self, action: str) -> None:
        super()._require_gripper_ready(action)
        self.get_gripper_state()

    def verify_brakes(self, write_ids):
        """驱动已撤销运动票据。只重发未确认的轴，其余轴也须重新读回。"""
        epoch = self._ht.write_epoch()
        if not epoch & 1:
            raise RobotStateError("普通运动尚未撤销")
        writes = [mid for mid in self._feedback_ids if mid in write_ids]
        checks = [mid for mid in self._feedback_ids if mid not in writes]
        rows = {}
        for ids, write in ((writes, True), (checks, False)):
            if ids:
                rows.update(change_mode(self._ht, ids, self.MODE_BRAKE, write=write, epoch=epoch))
        if self._ht.write_epoch() != epoch:
            raise RobotStateError("制动回读期间代次已更换")
        self.mode_results = check_mode_ages(rows)
        return rows

    def end_revoked_session(self, *, braked=False):
        """撤销后等待上层旧写者全部退出，仅清会话，不复写位置和看门狗。"""
        if not self._ht.write_epoch() & 1 or self._op_depth or self._gravity_comp_active:
            raise RobotStateError("写者尚未撤销或退出")
        self._servo_active = False
        self._end_control()
        self._last_cmd_turns = None
        if braked:
            self._set_state(RobotState.BRAKED)

    def exit_mit(self):
        epoch = self._ht.write_epoch()
        self._ht.bind_writer(epoch)
        self.mode_results = change_mode(self._ht, self._joint_motor_ids, self.MODE_POSITION,
                                        epoch=epoch)
        if mode_errors(self.mode_results):
            raise FeedbackError(mode_errors(self.mode_results))
        self.joint_snapshot((self.MODE_POSITION,))
        self._mit_epoch = None
        return dict(self.mode_results)

    def hold_position(self):
        states = self.joint_snapshot((self.MODE_POSITION,))
        targets = {m: states[m].position for m in self._joint_motor_ids}
        self._send_positions(self._build_many_cmds_holding_others(targets, vel_rps=0.0))

    def _mode_ids(self):
        # M7 不参加六轴到位判断。回归总线后先显式使能，再接受独立夹爪指令。
        ids = list(self._joint_motor_ids)
        if self.gripper_online:
            ids.append(self._gripper_motor_id)
        return ids

    def _required_enable_ids(self):
        # M7 离线时仅能取得关节控制权，夹爪动作另行准入。
        return self._joint_motor_ids

    @property
    def is_enabled(self):
        # 独立夹爪有独立准入，不使六轴的健康依赖其存在。
        if len(self._joint_motor_ids) != 6:
            return False
        try:
            self.joint_snapshot((self.MODE_POSITION,))
            return True
        except FeedbackError:
            return False

    def _pick_serial_port(self, preferred: str | None) -> str:
        from robot_station.adapters.fafu_arm import resolve_live_serial_port

        pref = (preferred or "").strip()
        if pref and pref.lower() != "auto":
            return resolve_live_serial_port(pref, [])
        try:
            usb_ports = pm.find_likely_debug_boards()
        except Exception as e:
            raise RuntimeError(f"无法枚举串口，请明确选择端口: {e}") from e
        return resolve_live_serial_port(pref, usb_ports)

    def _precheck_communication(self) -> None:
        """仅记录连接诊断。保留原始电机列表和轮询，不向设备写入模式。"""
        # 保留连接时的传输异常。对完整或部分回应，在最后一次查询后核实整组年龄。
        states = {mid: self._ht.read_motor_state(mid, 0.15) for mid in self._feedback_ids}
        self.startup_health = {
            mid: field_problem(state, mid) or (f"故障 {state.fault}" if state.fault else "")
            for mid, state in states.items()
        }
