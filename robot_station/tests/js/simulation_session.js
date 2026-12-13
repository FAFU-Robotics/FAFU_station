// 端到端测试只允许在回环地址上操控本机仿真，使用与操作员相同的使能入口。
"use strict";
const assert=require("node:assert/strict");

module.exports=async function({evaluate,wait}){
  await wait("window.StationUI?.deviceState?.().online");
  assert.equal(await evaluate('location.hostname==="127.0.0.1"&&StationUI.deviceState().kind==="simulation"&&StationUI.snapshot().arm.backend==="sim"'),true);
  if(!await evaluate("StationUI.deviceState().enabled")){
    await wait('!document.getElementById("btnPowerToggle").disabled');
    await evaluate('document.getElementById("btnPowerToggle").click()');
  }
  await wait('StationUI.deviceState().canMove && !document.getElementById("btnPowerToggle").disabled');
  // 记录短暂失效，避免超时后只看到已恢复的最新一帧。
  await evaluate(`(()=>{
    window.controlLosses=[];
    function note(event){
      const s=StationUI.deviceState();
      if(event.type!=="blur" && s.manual)return;
      controlLosses.push({event:event.type,at:Math.round(performance.now()),age:Math.round(s.hudAge),
        role:s.role,known:s.knownAxes,locked:s.locked,stopping:s.stopping,busy:s.busy});
      if(controlLosses.length>6)controlLosses.shift();
    }
    window.addEventListener("station:feedback-age",note);
    window.addEventListener("station:snapshot",note);
    window.addEventListener("blur",note);
  })()`);
};

// 只轮询准入条件。在同一个页面任务内检查和操作，动作发出后不重试、不重启跟随。
module.exports.manualOnce = (wait, action, pageReady=null) => wait(`(()=>{
  const state=StationUI.deviceState();
  const snapshot=StationUI.snapshot();
  const ready=${pageReady};
  const fresh=state.manual && state.hudAge<100;
  if(ready){
    // 切页后可能仍在编译着色器，页面可见时按钮和反馈未必已经就绪。
    const visible=document.getElementById("page-arm").classList.contains("on") &&
      document.querySelector("#arm3dHost canvas")?.style.visibility==="visible";
    if(!visible || !fresh || !ready(snapshot.arm)){window.manualStart=null;return false;}
    const start=window.manualStart;
    if(!start || start.loss!==controlLosses.at(-1)){
      window.manualStart={stamp:snapshot.hud_seq,at:performance.now(),loss:controlLosses.at(-1)};
      return false;
    }
    if(snapshot.hud_seq===start.stamp || performance.now()-start.at<250)return false;
    window.manualStart=null;
  }
  if(!fresh)return false;
  if(state.kind!=="simulation" || snapshot.arm.backend!=="sim")throw Error("预期本机仿真");
  return {value:(${action})()};
})()`);
