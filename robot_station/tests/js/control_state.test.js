// 用真实快照形状检查权限与反馈判据，不依赖浏览器绘制顺序。
"use strict";
const assert=require("node:assert/strict");
const control=require("../../robot_station/web/static/js/control-state.js");
const sample=()=>({
  capabilities:{control_protocol:2},safety:"OPERATING",connection:{session:"v1",owner:"mine",status:"connected",enable_required:false},
  program:{status:"idle"},arm:{
    online:true,enabled:true,command_enabled:true,has_gripper:true,gripper_authorized:true,gripper_effort_limit:300,
    feedback_deg:[0,40,40,0,0,0],q_deg:[90,40,40,0,0,0],gripper_deg:75,gripper_open:true,
    motors:Array.from({length:7},(_,i)=>({id:i+1,online:true,fault:0,mode_code:10,field_age_ms:[0,1,2,3,4]}))
  }
});
const state=(d,overrides)=>control.describe(d,"mine",{connected:true,fresh:true,webProtocol:2,...overrides});
const healthy=sample();
for(const cap of [null,undefined,49,801,250.1,"300",true]){
  const data=sample();
  data.arm.gripper_effort_limit=cap;
  assert.equal(state(data).gripReady,false);
  assert.equal(state(data).gripAngleFresh,true);
  assert.equal(state(data).canMove,true);
  assert.match(control.gripText(data.arm),/力矩上限未知/);
}
for(const index of [0,1,2,3,4]){
  const mixed=sample();
  mixed.arm.motors[0].field_age_ms[index]=249;
  mixed.arm.motors[6].field_age_ms[index]=249;
  const view=state(mixed,{hudAge:2});
  assert.equal(view.positionsFresh,index!==1);
  assert.equal(view.gripAngleFresh,index!==1);
  assert.ok(!view.knownAxes && !view.gripReady);
}
for (const old of [null, undefined, 1, 3, "2", true]) {
  const stale=sample();
  stale.capabilities.control_protocol=old;
  for(const device of [state(stale),state(healthy,{webProtocol:old})]) {
    assert.ok(!device.control && !device.manual && !device.canMove && !device.gripReady);
  }
}
assert.equal(control.deliveryDelay({sample_time:10},10250),250);
assert.equal(control.deliveryDelay({sample_time:11},10250),Infinity);
assert.equal(control.deliveryDelay({},10250),Infinity);
assert.equal(state(healthy,{hudAge:246}).manual,true);
for (const hudAge of [247,1001,-1,Infinity,NaN]) {
  const expired=state(healthy,{hudAge});
  assert.ok(!expired.canMove && !expired.gripReady);
}
assert.ok(state(healthy).manual && state(healthy).gripReady);
for (const status of ["queued","moving","confirming","confirmed","cancelled"]) {
  const d=sample();
  Object.assign(d.arm,{moving:false,joint_action:{status},joint_path_active:false});
  assert.equal(state(d).jointPathActive,["queued","moving","confirming"].includes(status));
  assert.ok(state(d).manual,"手动替换关节目标与开启跟随有不同准入条件");
  d.arm.joint_path_active=true;
  assert.equal(state(d).jointPathActive,true);
}
assert.deepEqual(control.measured(healthy.arm),[0,40,40,0,0,0]);
for(const overrides of [{connected:false},{fresh:false},{readOnly:true},{stopPending:true}]){
  assert.equal(state(healthy,overrides).manual,false);
}
for (const modify of [
  d=>d.connection.owner="other", d=>d.connection.session="", d=>d.connection.enable_required=true,
  d=>d.safety="ESTOP_LATCHED",d=>d.safety="UNKNOWN",d=>d.arm.feedback_valid=false,
  d=>d.arm.feedback_deg=null,d=>d.arm.feedback_deg[3]=null,d=>d.arm.feedback_deg[2]=Infinity,
  d=>d.arm.motors[1].fault=2,d=>d.arm.motors[1].mode_code=null,d=>d.arm.motors[4].field_age_ms[1]=251,
  d=>d.arm.motors[1].id=1,d=>d.arm.writer_error="未确认",d=>d.arm.interruption={status:"unknown"}
]){
  const d=sample();modify(d);assert.equal(state(d).canMove,false,String(modify));
}
for (const status of ["preparing","running","pausing","paused","stopping"]){
  const d=sample();d.program.status=status;
  assert.equal(state(d).manual,false);assert.equal(state(d).busy,true);
}
for (const allowed of [false, undefined, 1]) {
  const data = sample();
  data.arm.gripper_authorized = allowed;
  assert.ok(state(data).gripFresh && !state(data).gripReady && state(data).manual);
  assert.match(control.gripText(data.arm),/重新使能/);
}
const d=sample();
d.arm.motors[6].online=false;
assert.ok(state(d).manual && !state(d).gripReady,"单独 M7 离线不授权夹爪动作");
d.safety="ESTOP_LATCHED";
d.arm.brake_confirmed=true;
d.arm.mode_results={};
for (const motor of d.arm.motors){
  motor.mode_code=15;
  d.arm.mode_results[motor.id]={status:"confirmed",target:15,measured:15};
}
assert.equal(state(d).brakes,false);
d.arm.motors[6].online=true;
assert.equal(state(d).brakes,true);
d.arm.mode_results[3].status="unknown";
assert.equal(state(d).brakes,false);
assert.match(control.gripText({...d.arm,gripper_target_deg:8,gripper_action:{result:"contact"}}),/实测 75.0° · 目标 8.0° · 检测到接触/);

assert.match(control.gripText({...d.arm,gripper_action:{status:"sending"}}),/正在发送/);
assert.match(control.gripText({...d.arm,gripper_action:{result:"contact",cancel_status:"unknown"}}),
  /检测到接触 · 夹爪停止未确认/);

// 前一开爪已到角，闭合前掉线。保留历史证据，不能把上一次结果显示成本次到位。
const opened={...d.arm,gripper_target_deg:105,gripper_action:{id:1,status:"confirmed",result:"at_angle",actual_deg:104.976}};
for (const angleCurrent of [false,true]){
  const stale=control.gripText(opened,angleCurrent,false);
  assert.match(stale,/反馈不完整或已过期/);
  assert.match(stale,/上次动作 #1 确认时 105\.0°/);
  assert.doesNotMatch(stale,/角度已到位/);
  assert.ok(stale.includes(angleCurrent?"实测 75.0°":"实测 未知"));
}
assert.match(control.gripText(opened,true,true),/实测 75\.0° · 目标 105\.0° · 上次动作 #1 确认时 105\.0°/);

const touched={...d.arm,gripper_action:{id:2,status:"confirmed",result:"contact",actual_deg:54}};
assert.match(control.gripText(touched,true,true),/上次动作 #2 检测到接触.*54\.0°/);

// ACK 可先于旧遥测到达，绝不能把已接受的程序重新放回可手动状态。
const before=sample();
before.program.state_seq=10;
const ack={ok:true,op:"workbench",action:"traj_execute",session:"v1",
  data:{run_id:"task-b",status:"preparing",state_seq:11}};
const accepted=control.acceptProgram(before,ack);
assert.equal(state(accepted).manual,false);
assert.equal(accepted.arm,before.arm);
const lagged=control.mergeProgram(accepted,before);
assert.equal(lagged.program.run_id,"task-b");
const finished={...before,program:{...ack.data,status:"completed",state_seq:14}};
assert.equal(control.mergeProgram(lagged,finished),finished);
assert.equal(control.acceptProgram(finished,ack),finished);
assert.equal(control.acceptProgram(before,{...ack,session:"obsolete"}),before);
assert.equal(control.acceptProgram(before,{...ack,ok:false}),before);
const reboot={...before,connection:{session:"v2"}};
assert.equal(control.mergeProgram(accepted,reboot),reboot);

{
  const receipts=control.manualReceipts();
  const arm=k=>({t:"arm",session:"window",request_id:k});
  const state=id=>({connection:{session:"window"},arm:{joint_action:{id}}});
  const ack=(k,id)=>({op:"arm",request_id:k,ok:true,data:{joint_id:id}});
  receipts.sent({...arm(0),stream:true});
  assert.equal(receipts.pending(),false);
  receipts.sent(arm(1)); receipts.sent(arm(2));
  receipts.reply(ack(1,"a"),state("a"));
  assert.equal(receipts.pending(),true);
  receipts.reply(ack(2,"b"),state("a"));
  receipts.observe({...state("b"),connection:{session:"other"}});
  assert.equal(receipts.pending(),true);
  receipts.observe(state("b"));assert.equal(receipts.pending(),false);
  receipts.sent(arm(3));receipts.sent(arm(4));
  receipts.reply({...ack(4,"bad"),ok:false},state("b"));
  assert.equal(receipts.pending(),true);
  receipts.reply(ack(3,"c"),state("c"));
  assert.equal(receipts.pending(),false);
  for(let i=5;i<=70;++i)receipts.sent(arm(i));
  receipts.reply(ack(70,"d"),state("d"));
  assert.equal(receipts.pending(),false);
  receipts.sent(arm(71));receipts.reset();
  assert.equal(receipts.pending(),false);
}
