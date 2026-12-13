/* 跨页面共用的设备状态。只用实测字段做就绪判断，最终授权仍由运动进程负责。 */
((root, build) => {
  const state = build();
  if (typeof module === "object" && module.exports) module.exports = state;
  else root.StationControl = state;
})(globalThis, () => {
  "use strict";
  const protocol = 2;
  const busy = new Set(["preparing", "running", "pausing", "paused", "stopping"]);
  const roles = {owner:"本窗口控制", observer:"只读观察", available:"可申请控制", unknown:"控制权未知"};
  const phases = {idle:"就绪", preparing:"预检中", running:"运行中", pausing:"正在确认暂停",
    paused:"已暂停", stopping:"正在确认停止", stopped:"已停止", error:"执行出错", completed:"已完成"};
  const gripStatus = {queued:"等待发送", sending:"正在发送", sent:"已发送，等待实测", failed:"动作失败", unknown:"结果未知",
    cancelled:"已取消"};
  const gripResult = {contact:"检测到接触", stalled:"夹爪卡滞",
    preloaded:"起始已有载荷", timeout:"确认超时", unknown:"结果未知"};
  const active = program => busy.has(program?.status);
  // 预检受理与状态广播分属两条连接，只允许较新的实例状态解除占用。
  function mergeProgram(previous, incoming) {
    const old=previous?.program, next=incoming?.program;
    if (previous?.connection?.session && previous.connection.session===incoming?.connection?.session &&
        Number.isSafeInteger(old?.state_seq) && (!Number.isSafeInteger(next?.state_seq) || next.state_seq<old.state_seq))
      return {...incoming,program:old};
    return incoming;
  }
  function acceptProgram(previous, ack) {
    const update=ack?.data;
    if (!ack?.ok || ack.op!=="workbench" || !ack.session || ack.session!==previous?.connection?.session ||
        !["run","step","resume","pause","stop","traj_execute"].includes(ack.action) ||
        !active(update) || !update.run_id || !Number.isSafeInteger(update.state_seq) ||
        update.state_seq<=(previous.program?.state_seq??0)) return previous;
    return {...previous,program:update};
  }
  const measured = arm => arm?.feedback_valid !== false && Array.isArray(arm?.feedback_deg) &&
    arm.feedback_deg.length === 6 && arm.feedback_deg.every(Number.isFinite) ? arm.feedback_deg : null;
  const degrees = value => Number.isFinite(value) ? value.toFixed(1)+"°" : "未知";
  const gripLimit = arm => {
    const value=arm?.gripper_effort_limit;
    return Number.isInteger(value) && value>=50 && value<=800 ? value : null;
  };
  const gripText = (arm, current=true, complete=current) => {
    if (!arm?.has_gripper) return "未配置";
    const action = arm.gripper_action;
    // 确认记录属于具体动作。关节仍在线时，M7 已经可能掉线或离开当时的位置。
    const actionId = Number.isSafeInteger(action?.id) ? " #"+action.id : "";
    const confirmation = action?.result==="contact" ? " 检测到接触，确认时 " : " 确认时 ";
    const result = action?.result==="at_angle" || action?.status==="confirmed"
      ? "上次动作"+actionId+confirmation+degrees(action.actual_deg)
      : gripResult[action?.result] || gripStatus[action?.status];
    return ["实测 "+degrees(current ? arm.gripper_deg : null), "目标 "+degrees(arm.gripper_target_deg), result,
      complete ? arm.motors?.find(m=>m.id===7)?.limit_error : "反馈不完整或已过期",
      gripLimit(arm)==null ? "M7 力矩上限未知" : "",
      arm.command_enabled && arm.gripper_authorized!==true ? "M7 未授权，请核实后重新使能" : "",
      action?.reason, action?.cancel_status==="unknown"?"夹爪停止未确认":""].filter(Boolean).join(" · ");
  };
  // 时间戳来自本机运动进程，浏览器积压和上一份完整状态的延迟也计入有效期。
  function deliveryDelay(data, wallMs) {
    if (!Number.isFinite(data?.sample_time)) return Infinity;
    const lag=wallMs-data.sample_time*1000;
    return lag>=-20 ? Math.max(0,lag) : Infinity;
  }
  function fieldCurrent(m,index,age) {
    const ms=m?.field_age_ms?.[index];
    const valid=m?.field_valid ? m.field_valid[index]===true : m?.online===true;
    return valid && Number.isFinite(ms) && ms>=0 && Number.isFinite(age) && age>=0 && ms+age<=250;
  }
  const available=(m,age)=>m?.online===true && Number.isInteger(m.fault) && Number.isInteger(m.mode_code) &&
    !m.reason && Array.isArray(m.field_age_ms) && m.field_age_ms.length===5 &&
    m.field_age_ms.every((_,index)=>fieldCurrent(m,index,age));
  function modeConfirmed(arm, mode, includeGripper=true, age=0) {
    const count = includeGripper && arm?.has_gripper ? 7 : 6;
    for (let id=1; id<=count; id++) {
      const row=arm?.mode_results?.[id];
      const motor=arm?.motors?.find(m=>m.id===id);
      if (row?.target!==mode || row.status!=="confirmed" || row.measured!==mode ||
          !available(motor,age) || motor.mode_code!==mode || motor.fault!==0) return false;
    }
    return true;
  }
  // 只保存回执关联信息，不保存目标值。相同姿态的第二次点击也可能是在撤换第一条路径。
  function manualReceipts(){
    const requests=[];
    let lost=false;
    function sent(msg){
      if(msg.stream || !["arm","home","cart_go"].includes(msg.t) || msg.request_id==null)return;
      if(requests.length>=64){requests.shift();lost=true;}
      requests.push({op:msg.t,key:msg.request_id,session:msg.session,id:null});
    }
    function observe(data){
      const id=data?.arm?.joint_action?.id;
      if(!id)return;
      const i=requests.findIndex(r=>r.id===id && r.session===data.connection?.session);
      if(i<0)return;
      // 同一连接的普通目标按序执行。已观察到的后继目标可取代较早的在途请求。
      requests.splice(0,i+1);
      lost=false;
    }
    function reply(ack,data){
      const i=requests.findIndex(r=>r.key===ack.request_id && r.op===ack.op);
      if(i<0)return;
      if(ack.ok===false){requests.splice(i,1);return;}
      const id=ack.data?.joint_id;
      if(ack.ok!==true || typeof id!=="string" || !id)return;
      requests[i].id=id;
      observe(data);
    }
    return {sent,reply,observe,pending:()=>lost || requests.length>0,
      reset(){requests.length=0;lost=false;}};
  }
  function describe(data, cid, {connected=false, fresh=false, stopPending=false, readOnly=false, hudAge=0, webProtocol=null}={}) {
    const a=data?.arm || {}, c=data?.connection || {};
    const known=Boolean(connected && fresh && c.session && cid &&
      Number.isFinite(hudAge) && hudAge>=0 && hudAge<1000);
    const compatible=webProtocol===protocol && data?.capabilities?.control_protocol===protocol;
    const online=Boolean(known && c.status==="connected" && a.online);
    const role=!known||!compatible?"unknown":!c.owner?"available":c.owner===cid?"owner":"observer";
    const control=known && compatible && role!=="observer";
    const estop=data?.safety==="ESTOP_LATCHED";
    const safetyKnown=["IDLE","OPERATING","WATCHDOG_TRIP","ESTOP_LATCHED"].includes(data?.safety);
    const locked=stopPending || estop || !safetyKnown;
    const busy=active(data?.program);
    // 速度为零时，离散路径仍可能处于排队或末点确认阶段。与手动换目标分开处理。
    const jointPathActive=Boolean(a.joint_path_active || ["queued","moving","confirming"].includes(a.joint_action?.status));
    const feedback=online && measured(a);
    const axes=(a.motors || []).filter(m=>m.id>=1 && m.id<=6);
    const positionsFresh=Boolean(feedback && axes.length===6 &&
      [1,2,3,4,5,6].every(id=>fieldCurrent(axes.find(m=>m.id===id),1,hudAge)));
    const knownAxes=Boolean(positionsFresh &&
      [1,2,3,4,5,6].every(id=>available(axes.find(m=>m.id===id),hudAge)));
    const motorEnabled=Boolean(knownAxes && a.enabled===true && axes.every(m=>m.fault===0&&!m.limit_error&&[10,11].includes(m.mode_code)));
    const enabled=Boolean(motorEnabled && a.command_enabled===true && c.enable_required===false && !locked);
    const stopStatus=a.interruption?.status;
    const stopping=["unknown","stopping"].includes(stopStatus);
    const canMove=Boolean(enabled && control && !readOnly && !a.writer_error && !stopping);
    const m7=a.motors?.find(m=>m.id===7);
    const gripAngleFresh=Boolean(online && a.has_gripper && fieldCurrent(m7,1,hudAge) && Number.isFinite(a.gripper_deg));
    const gripFresh=Boolean(online && a.has_gripper && available(m7,hudAge));
    const gripReady=Boolean(compatible && gripFresh && gripLimit(a)!=null && a.gripper_authorized===true && m7.mode_code===10 &&
      m7.fault===0 && !m7.limit_error && Number.isFinite(a.gripper_deg));
    const powerText=!knownAxes?"使能未知":axes.some(m=>m.limit_error)?"关节位置越界":motorEnabled?"已使能":
      axes.some(m=>m.fault)?"关节故障":axes.every(m=>m.mode_code===0)?"未使能":
      axes.every(m=>m.mode_code===15)?"制动模式":"模式未确认";
    const brakes=knownAxes && estop && (!a.has_gripper || gripFresh) && a.brake_confirmed===true && modeConfirmed(a,15,true,hudAge);
    return {connected, compatible, fresh:known, online, control, role, roleText:roles[role], estop, locked, safetyKnown, stopPending, brakes, busy, jointPathActive,
      canMove, manual:canMove && !busy, knownAxes, positionsFresh, motorEnabled, enabled, powerText, gripAngleFresh, gripFresh, gripReady, stopping, hudAge,
      readOnly, phase:c.status || "disconnected", kind:c.kind, port:c.port || a.serial_port || ""};
  }
  function stopMessage(state, arm) {
    if (state.stopPending) return "已请求软件急停，尚未收到锁存确认。请核查设备状态。";
    if (!state.estop) return !state.safetyKnown && state.fresh?"安全状态未知，普通控制已禁止。":"";
    const result=!state.fresh?"反馈已过期":state.brakes?"各轴已回读制动模式":
      arm?.writer_error || "制动结果未确认";
    return "软件急停已锁存 · "+result+"。请核查现场状态，解除后需要重新使能。";
  }
  return {protocol, manualReceipts, active, mergeProgram, acceptProgram, available, fieldCurrent, phases, measured, gripLimit, gripText, degrees, describe, modeConfirmed, stopMessage, deliveryDelay};
});
