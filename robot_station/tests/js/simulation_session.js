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
};
