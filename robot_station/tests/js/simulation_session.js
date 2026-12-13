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
module.exports.manualOnce = (wait, action) => wait(`(()=>{
  const state=StationUI.deviceState();
  if(!state.manual || !(state.hudAge<100))return false;
  if(state.kind!=="simulation" || StationUI.snapshot().arm.backend!=="sim")throw Error("预期本机仿真");
  (${action})();
  return true;
})()`);
