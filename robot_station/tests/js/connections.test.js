"use strict";
// Exercise the complete page so app.js and connections.js cannot fight over the UI.
// WebSockets and device discovery terminate in this browser fixture, never hardware.
const assert=require("node:assert/strict"),fs=require("node:fs"),http=require("node:http"),path=require("node:path");
const withBrowser = require("./browser_session.js");
const root=path.resolve(__dirname,"../../robot_station/web/static");
const fixture=`
window.fixture={errors:[],sent:[],sockets:[],paused:false,permission:true,
  snap:{seq:1,permissions:{serial:true,motion:true},safety:"OPERATING",clients:1,program:{status:"idle"},capabilities:{control_protocol:2,connection_profiles:1,motor_disable:true,cartesian_follow:true},
    connection:{kind:"simulation",port:"",status:"disconnected",session:"initial",enable_required:true},
    arm:{online:false,enabled:true,backend:"sim",n:6,has_gripper:true,gripper_open:true,gripper_effort:175,gripper_effort_limit:175,ctrl_mode:"Gravity",q_deg:[0,40,40,0,0,0],target_deg:[0,40,40,0,0,0],ok:[true,true,true,true,true,true],motors:[]}}};
fixture.stopRoutes=[];
const copy=value=>JSON.parse(JSON.stringify(value));
fixture.diagnostics=()=>({permissions:{serial:fixture.permission,motion:true},motion:{mode:"in_process",connected:true},checked_at:new Date().toISOString(),serial:{sdk_loaded:true,error:"",configured_port:"COM3",ports:[{port:"COM3",description:"Fixture serial device",candidate:true}]}});
fixture.model={ok:true,files:[{name:"A.urdf",sha256:"a".repeat(64)},{name:"B.urdf",sha256:"b".repeat(64)}],selected:"A.urdf"};
fixture.modelReads=0;
const nativeFetch=fetch;window.fetch=(url,...args)=>{
  if(url==="/api/urdf"){
    fixture.modelReads++;
    return Promise.resolve({ok:true,json:async()=>copy(fixture.model)});
  }
  const data=url==="/api/info"?{arm:"sim",arm_allow_motion:true,live_serial_allowed:true,control_hz:100}:url==="/api/diagnostics"?fixture.diagnostics():url==="/api/workspace"?{waypoints:[],programs:[]}:String(url).startsWith("/api/")?{files:[]}:null;
  return data?Promise.resolve({ok:true,json:async()=>copy(data)}):nativeFetch(url,...args);
};
fixture.publish=(lag=0)=>{fixture.snap.hud_seq=++fixture.snap.seq;fixture.snap.sample_time=(Date.now()-lag)/1000;for(const socket of fixture.sockets)if(socket.readyState===1&&socket.url.endsWith("/ws"))socket.onmessage?.({data:JSON.stringify({t:"hud",d:fixture.snap})});};
fixture.pose=(seq,online)=>{const data=new ArrayBuffer(88),v=new DataView(data);v.setUint32(0,0x314E5453,true);v.setUint32(4,seq>>>0,true);v.setUint16(8,online?3:0,true);v.setUint8(10,1);for(const s of fixture.sockets)if(s.readyState===1&&s.url.endsWith("/ws"))s.onmessage?.({data});};
window.Worker=class{constructor(){throw new Error("Use the fixture RTT socket");}};
window.WebSocket=class{
  constructor(url){this.url=url;this.readyState=0;fixture.sockets.push(this);setTimeout(()=>{if(fixture.commandDown&&url.endsWith("/ws/cmd")){this.readyState=3;this.onclose?.({});return;}this.readyState=1;this.onopen?.({});if(url.endsWith("/ws/cmd"))this.deliver({t:"hello",cid:"fixture",control_protocol:2});fixture.publish();},0);}
  deliver(message){this.onmessage?.({data:JSON.stringify(message)});}
  close(){this.readyState=3;this.onclose?.({});}
  send(raw){const message=JSON.parse(raw);fixture.sent.push(message);
    if(message.t==="e")fixture.stopRoutes.push([new URL(this.url).pathname,message]);
    if(this.url.endsWith("/ws/stop")){
      if(message.t!=="e")fixture.errors.push("normal message on stop route");
      fixture.urgentCount=(fixture.urgentCount||0)+1;
    }
    if(message.t==="ping"){this.deliver({...message,t:"pong"});return;}
    if(message.t==="grav_urdf"){
      fixture.modelAck=(ok=false)=>this.deliver({t:"ack",op:message.t,ok,error:ok?"":"模拟拒绝",request_id:message.request_id});
      return;
    }
    if(message.t!=="link")return;
    const c=fixture.snap.connection,a=fixture.snap.arm;
    c.session="session-"+fixture.snap.seq;c.status=message.action==="connect"?"connecting":"disconnecting";fixture.publish();
    setTimeout(()=>{if(message.action==="connect"){
      c.kind=message.kind;c.port=message.port||"";c.status="connected";
      Object.assign(a,{online:true,enabled:false,backend:message.kind==="serial"?"fafu":"sim",serial_port:c.port,ctrl_mode:"Position"});
    }else{c.status="disconnected";a.online=false;/* Deliberately retain stale motor feedback. */}
      fixture.publish();this.deliver({t:"ack",op:"link",ok:true,request_id:message.request_id});},100);
  }
};
fixture.edit=(id,value)=>{const el=document.getElementById(id);el.value=value;el.dispatchEvent(new Event(el.tagName==="SELECT"?"change":"input",{bubbles:true}));};
addEventListener("error",event=>fixture.errors.push(event.message));addEventListener("unhandledrejection",event=>fixture.errors.push(String(event.reason)));
setInterval(()=>{if(!fixture.paused)fixture.publish();},80);
`;
const html=fs.readFileSync(path.join(root,"index.html"),"utf8").replace("<head>",'<head><script src="/fixture.js"></script>');
const server=http.createServer((req,res)=>{
  if(req.url==="/"||req.url==="/fixture.js"){res.setHeader("Content-Type",req.url==="/"?"text/html; charset=utf-8":"text/javascript; charset=utf-8");res.end(req.url==="/"?html:fixture);return;}
  const file=path.resolve(root,decodeURIComponent(req.url.split("?")[0]).replace(/^\/static\//,""));
  if(!file.startsWith(root+path.sep)||!fs.existsSync(file)||!fs.statSync(file).isFile()){res.writeHead(404);res.end();return;}
  res.setHeader("Content-Type",file.endsWith(".css")?"text/css":file.endsWith(".js")?"text/javascript":"application/octet-stream");res.end(fs.readFileSync(file));
});
const delay=ms=>new Promise(resolve=>setTimeout(resolve,ms));
async function until(fn){const deadline=Date.now()+15000;while(Date.now()<deadline){const value=await fn();if(value)return value;await delay(25);}throw new Error("Timed out waiting for connection UI");}
async function main() {
  await withBrowser(server, "connections", async ({cdp, evaluate}) => {
    const wait=expression=>until(()=>evaluate(expression));
    await cdp("Emulation.setDeviceMetricsOverride",{width:1440,height:1050,deviceScaleFactor:1,mobile:false});
    await cdp("Page.navigate",{url:"http://127.0.0.1:"+server.address().port+"/#/home"});
    await wait('window.StationUI?.connected() && document.getElementById("armModeBadge").textContent==="未连接" && document.getElementById("connectionPort").options.length===3');
    await evaluate('fixture.labels=[];new MutationObserver(()=>fixture.labels.push(document.getElementById("armModeBadge").textContent)).observe(document.getElementById("armModeBadge"),{childList:true,subtree:true,characterData:true})');
    await delay(1250);
    assert.deepEqual(await evaluate('[...new Set(fixture.labels)]'),["未连接"]);
    assert.equal(await evaluate('document.getElementById("armGripTxt").textContent'),"—");
    assert.equal(await evaluate('document.getElementById("armCtrlMode").textContent'),"—");
    assert.equal(await evaluate('document.getElementById("mockTxt").textContent'),"无活动设备");
    console.log("ok - disconnected status stays stable across telemetry and periodic paints; stale feedback is hidden");

    // 不依赖机械臂连接，在真实页面核对回读失败、应答丢失、迟到和会话更换。
    await wait('!document.getElementById("gravUrdf").disabled');
    const changeModel=async()=>{
      await evaluate('fixture.beforeRead=fixture.modelReads;fixture.edit("gravUrdf","B.urdf");document.getElementById("btnArmConnect").click()');
      assert.equal(await evaluate('StationUI.modelSelectionPending() && document.getElementById("btnArmConnect").disabled'),true);
      assert.equal(await evaluate('document.getElementById("gravUrdfHint").textContent.includes("下次连接使用的模型为")'),false);
    };
    const confirmedPrevious=()=>wait('fixture.modelReads>fixture.beforeRead && !StationUI.modelSelectionPending() && !document.getElementById("btnArmConnect").disabled && document.getElementById("gravUrdf").value==="A.urdf"');
    await changeModel();
    await evaluate('fixture.modelAck(false)');
    await confirmedPrevious();
    await changeModel();
    await confirmedPrevious(); // 按页面的实际应答超时执行
    await evaluate('fixture.modelAck(true)');
    assert.equal(await evaluate('document.getElementById("gravUrdf").value'),"A.urdf");
    await changeModel();
    await evaluate('fixture.snap.connection.session="new-session";fixture.publish()');
    await confirmedPrevious();
    assert.equal(await evaluate('fixture.sent.filter(m=>m.t==="grav_urdf").length'),3);
    assert.equal(await evaluate('fixture.sent.some(m=>m.t==="link")'),false);
    console.log("ok - model selection rejects stale acknowledgements and refreshes after failure, timeout or session change");

    await evaluate('fixture.edit("connectionKind","serial");fixture.edit("connectionPort","__manual");fixture.edit("connectionCustomPort","")');
    assert.equal(await evaluate('document.getElementById("btnArmConnect").disabled'),true);
    await evaluate('fixture.edit("connectionCustomPort","COM27")');
    await evaluate('fixture.snap.capabilities.control_protocol=1;fixture.publish()');
    await wait('!StationUI.deviceState().control && document.getElementById("collectBanner").textContent.includes("控制协议不匹配")');
    await evaluate('document.getElementById("btnArmConnect").click()');
    assert.equal(await evaluate('fixture.sent.some(m=>m.t==="link")'),false);
    await evaluate('fixture.snap.capabilities.control_protocol=2;fixture.publish()');
    await wait('StationUI.deviceState().control && !document.getElementById("btnArmConnect").disabled');
    assert.equal(await evaluate('document.getElementById("armServerUrl").textContent'),"COM27（待连接）");
    assert.equal(await evaluate('StationUI.snapshot().arm.backend'),"sim");
    await evaluate('document.getElementById("btnRefreshDiagnostics").click()');
    await wait('!document.getElementById("btnRefreshDiagnostics").disabled');
    assert.equal(await evaluate('document.getElementById("connectionPort").value'),"__manual");
    assert.equal(await evaluate('document.getElementById("connectionCustomPort").value'),"COM27");
    await evaluate('document.getElementById("connectionCustomPort").focus()');
    await cdp("Input.dispatchKeyEvent",{type:"keyDown",key:"Enter",code:"Enter",text:"\r",windowsVirtualKeyCode:13});
    await cdp("Input.dispatchKeyEvent",{type:"keyUp",key:"Enter",code:"Enter",windowsVirtualKeyCode:13});
    await wait('StationUI.snapshot().connection.status==="connected" && !document.getElementById("btnArmDisconnect").disabled');
    assert.equal(await evaluate('document.getElementById("armServerUrl").textContent'),"COM27");
    assert.equal(await evaluate('document.getElementById("connectionCustomPort").disabled'),true);
    assert.equal(await evaluate('fixture.sent.find(m=>m.t==="link").control_protocol'),2);
    assert.deepEqual(await evaluate('fixture.sent.filter(m=>m.t==="link").map(m=>[m.action,m.kind,m.port])'),[["connect","serial","COM27"]]);
    assert.equal(await evaluate('fixture.sent.some(m=>["power","home","arm","cart_go"].includes(m.t))'),false);
    console.log("ok - manual port survives discovery refresh; Enter connects the exact port once without enabling or motion");

    await evaluate('fixture.snap.permissions.motion=false;fixture.publish()');
    await wait('StationUI.deviceState().readOnly===true');
    await evaluate('fixture.snap.permissions.motion=true;fixture.publish()');
    await wait('StationUI.deviceState().readOnly===false');
    await evaluate('fixture.snap.arm.enabled=true;fixture.snap.arm.ctrl_mode="Gravity";document.getElementById("btnArmDisconnect").click()');
    await wait('StationUI.snapshot().connection.status==="disconnected" && !document.getElementById("connectionKind").disabled');
    await delay(650);
    assert.deepEqual(await evaluate('["armEnabled","armGripTxt","armCtrlMode"].map(id=>document.getElementById(id).textContent)'),["—","—","—"]);
    await evaluate('fixture.snap.permissions.serial=false;fixture.publish();document.getElementById("btnRefreshDiagnostics").click()');
    await wait('document.getElementById("connectionTargetHint").textContent.includes("未开放串口访问")');
    await evaluate('fixture.requestsBefore=fixture.sent.filter(m=>m.t==="link").length;document.getElementById("btnArmConnect").click()');
    await wait('document.getElementById("toastMessage").textContent.includes("COM27 尚未连接")');
    assert.equal(await evaluate('fixture.sent.filter(m=>m.t==="link").length===fixture.requestsBefore'),true);
    assert.equal(await evaluate('StationUI.snapshot().connection.status'),"disconnected");
    await evaluate('fixture.edit("connectionPort","__manual");fixture.edit("connectionCustomPort","");document.getElementById("btnRefreshDiagnostics").click()');
    await wait('!document.getElementById("btnRefreshDiagnostics").disabled');
    assert.equal(await evaluate('document.getElementById("connectionPort").value'),"__manual");
    assert.equal(await evaluate('document.getElementById("connectionCustomPort").value'),"");
    console.log("ok - restricted preview explains serial access without sending a connection or changing device type");

    await evaluate('fixture.edit("connectionKind","simulation");document.getElementById("btnArmConnect").click()');
    await wait('StationUI.snapshot().connection.status==="connected" && StationUI.snapshot().connection.kind==="simulation" && !document.getElementById("btnArmDisconnect").disabled');
    assert.equal(await evaluate('document.getElementById("armServerUrl").textContent'),"本机仿真，无需串口");
    // 控制间隔来自运动进程。网页连续收到遥测不能消除先前出现过的延迟。
    const checks='document.getElementById("connectionChecksList").textContent';
    await evaluate('fixture.snap.control={target_hz:100,ticks:240,skipped:2,lock_misses:1,late_intervals:3,interval_ms:10.12,max_interval_ms:47.29};fixture.publish()');
    await wait(checks+'.includes("47.29 ms")');
    assert.match(await evaluate(checks),/已执行 240 次.+跳过 2 次.+锁冲突 1 次/);
    assert.match(await evaluate(checks),/间隔 ≥ 2 个周期.*3 次/);
    await evaluate('fixture.paused=true');
    await wait('document.getElementById("armModeBadge").textContent==="等待设备状态" && document.getElementById("mockTxt").textContent==="设备状态未知"');
    await wait('!'+checks+'.includes("47.29 ms")');
    assert.match(await evaluate(checks),/控制拍等待最新状态/);
    assert.equal(await evaluate('document.getElementById("armEnabled").textContent'),"—");
    assert.equal(await evaluate('document.getElementById("armConnectionKind").textContent'),"本机仿真（状态未更新）");
    assert.equal(await evaluate('document.getElementById("mockTxt").textContent'),"设备状态未知");
    assert.equal(await evaluate('document.getElementById("safeTxt").textContent'),"状态未知");
    assert.equal(await evaluate('document.getElementById("btnCartUseCurrent").disabled'),true);
    await evaluate('fixture.paused=false');
    await wait('document.getElementById("armModeBadge").textContent==="已连接 · 本机仿真"');
    await evaluate('fixture.snap.arm.enabled=true;fixture.snap.arm.command_enabled=true;fixture.snap.connection.enable_required=false;fixture.snap.arm.feedback_deg=[0,40,40,0,0,0];fixture.snap.arm.motors=Array.from({length:7},(_,i)=>({id:i+1,name:i===6?"夹爪":"J"+(i+1),online:true,ok:true,mode:"position",mode_code:10,fault:0,field_age_ms:[10,10,10,10,10]}));fixture.publish()');
    await wait('document.getElementById("powerStatusText").textContent==="已使能"');
    await evaluate('location.hash="#/arm/control"');
    await wait('StationUI.page()==="arm/control"');
    await evaluate('fixture.snap.arm.q_deg[0]=10;fixture.snap.arm.target_deg[0]=20;fixture.snap.arm.feedback_deg=[7.5,40,40,0,0,0];fixture.publish()');
    await wait('document.querySelector("#armKv tr td:nth-child(2)").textContent==="7.50°  /  20.00°"');
    await evaluate('fixture.snap.arm.feedback_deg=null;fixture.publish()');
    await wait('document.querySelector("#armKv tr td:nth-child(2)").textContent==="未知  /  20.00°"');
    await evaluate('fixture.snap.arm.q_deg[0]=0;fixture.snap.arm.target_deg[0]=0;fixture.snap.arm.feedback_deg=fixture.snap.arm.q_deg.slice();fixture.publish()');
    console.log("ok - measured joint table never substitutes a stale display angle for missing feedback");
    await evaluate('Object.assign(fixture.snap.arm,{moving:false,joint_action:{id:"pending",status:"confirming"},joint_path_active:false});fixture.publish()');
    assert.equal(await evaluate('document.getElementById("armFollow").disabled'),true,"关节静止但末帧尚待确认时不可开启关节跟随");
    assert.equal(await evaluate('document.getElementById("btnSendArm").disabled'),false,"仍允许显式替换手动目标");
    await evaluate('fixture.snap.arm.joint_action.status="confirmed";fixture.publish()');
    await wait('!document.getElementById("armFollow").disabled');
    console.log("ok - joint follow waits for endpoint confirmation even when the measured joints are stationary");
    // 两次点击之间不推进遥测。第二个目标等于静止的实测，也是对第一条运动的显式替换。
    await evaluate('fixture.issueJoint=value=>{fixture.snap.arm.feedback_deg.forEach((q,i)=>{const input=document.querySelector("[data-jn=\'"+i+"\']");input.value=i?q:value;input.dispatchEvent(new Event("input",{bubbles:true}));});document.getElementById("btnSendArm").click()};fixture.armRequests=()=>fixture.sent.filter(m=>m.t==="arm"&&!m.stream);fixture.armStart=fixture.armRequests().length;fixture.publish();fixture.issueJoint(15);fixture.issueJoint(0)');
    assert.deepEqual(await evaluate('fixture.armRequests().slice(fixture.armStart).map(m=>m.q[0])'),[15,0],"旧静止帧不能吞掉同拍的当前姿态替换请求");
    await evaluate('fixture.armAck=(index,id)=>fixture.sockets.find(s=>s.readyState===1&&s.url.endsWith("/ws/cmd")).deliver({t:"ack",op:"arm",ok:true,request_id:fixture.armRequests()[fixture.armStart+index].request_id,data:{joint_id:id}});fixture.armAck(0,"first");fixture.armAck(1,"second");fixture.snap.arm.joint_action={id:"first",status:"confirmed"};fixture.publish()');
    assert.equal(await evaluate('document.getElementById("armFollow").disabled'),true,"第一条动作的确认不能解除第二条的在途状态");
    await evaluate('fixture.snap.arm.joint_action={id:"second",status:"confirmed"};fixture.publish()');
    await wait('!document.getElementById("armFollow").disabled');
    await evaluate('fixture.issueJoint(0)');
    assert.equal(await evaluate('fixture.armRequests().length-fixture.armStart'),2,"当前目标已确认后仍保留空操作检查");
    console.log("ok - a same-frame replacement survives stale stationary telemetry, matching confirmation restores no-op checks");
    await evaluate('document.getElementById("armFollow").checked=true;fixture.snap.arm.motors[0].online=false;fixture.publish()');
    await wait('document.getElementById("motorTable").textContent.includes("无有效反馈")');
    assert.equal(await evaluate('document.getElementById("armFollow").checked'),false);
    const released=await evaluate('fixture.sent.filter(x=>x.t==="park").at(-1)');
    assert.equal(released?.session,await evaluate("fixture.snap.connection.session"),"失去单轴反馈必须发出原会话松手请求");
    await evaluate('fixture.snap.arm.motors[0].online=true;fixture.snap.arm.gripper_authorized=false;fixture.snap.arm.gripper_deg=75;fixture.snap.arm.gripper_target_deg=8;fixture.snap.arm.gripper_open=true;fixture.snap.arm.gripper_action={status:"sent"};fixture.publish()');
    await wait('document.getElementById("gripFeedback").textContent.includes("实测 75.0° · 目标 8.0°")');
    assert.equal(await evaluate('document.getElementById("btnGripOpen").classList.contains("is-on")'),false);
    assert.equal(await evaluate('document.getElementById("btnGripClose").disabled'),true);
    assert.equal(await evaluate('document.getElementById("gripFeedback").classList.contains("tone-warn")'),true);
    await evaluate('fixture.snap.arm.gripper_authorized=true;fixture.publish()');
    await wait('document.getElementById("btnGripOpen").classList.contains("is-on") && !document.getElementById("btnGripClose").disabled');
    assert.equal(await evaluate('document.getElementById("gripEffortRange").max'),"175");
    assert.equal(await evaluate('document.getElementById("gripEffort").max'),"175");
    assert.equal(await evaluate('(()=>{const count=fixture.sent.length;document.getElementById("gripEffort").value="176";document.getElementById("btnGripClose").click();return fixture.sent.slice(count).some(m=>m.t==="grip");})()'),false);
    await evaluate('document.getElementById("gripEffort").value="175";fixture.publish()');
    console.log("ok - M7 feedback stays visible but recovered position mode alone cannot restore command authority");
    await evaluate('document.activeElement?.blur();fixture.space=()=>window.dispatchEvent(new KeyboardEvent("keydown",{code:"Space",cancelable:true}));fixture.grips=()=>fixture.sent.filter(m=>m.t==="grip"&&("open" in m||"deg" in m));fixture.initial=fixture.grips().length');
    await evaluate('fixture.publish();fixture.space();fixture.space()');
    assert.deepEqual(await evaluate('fixture.grips().slice(fixture.initial).map(m=>m.open)'),[false,true],
      "空格连续两次应按当前窗口刚发出的开合方向反向操作");
    // 将新鲜与过期两种输入分开注入，避免两次浏览器调试调用间的调度耗时决定反馈年龄。
    await evaluate('fixture.initial=fixture.grips().length;fixture.angle=()=>{fixture.edit("gripDeg","42");document.getElementById("gripDeg").dispatchEvent(new Event("change"));fixture.space()};fixture.publish(300);fixture.angle()');
    assert.deepEqual(await evaluate('fixture.grips().slice(fixture.initial)'),[],"反馈晚到 300 ms 时调角和空格均不可发出动作");
    await evaluate('fixture.publish();fixture.angle()');
    assert.deepEqual(await evaluate('fixture.grips().slice(fixture.initial).map(m=>m.deg??m.open)'),[42],
      "输入中间角度后，空格不能根据行程比例或旧的张开反馈猜测开合方向");
    // 调角回执在途时失去反馈，上一动作的端点随状态恢复而重新出现。
    await evaluate('fixture.angleRequest=fixture.grips().at(-1).request_id;fixture.publish(300);fixture.space();fixture.angleAck=(id,rid=fixture.angleRequest)=>fixture.sockets.find(s=>s.readyState===1&&s.url.endsWith("/ws/cmd")).deliver({t:"ack",op:"grip",ok:true,request_id:rid,grip_id:id});fixture.angleAck(13,"unrelated");fixture.snap.arm.gripper_action={id:13,kind:"open",status:"confirmed",target_deg:75,actual_deg:75};fixture.publish();fixture.space()');
    assert.equal(await evaluate('fixture.grips().length-fixture.initial'),1,"短暂失去反馈后，迟到的旧动作不能确认本次角度指令");
    await evaluate('fixture.angleAck(15);fixture.snap.arm.gripper_action={id:14,kind:"angle",status:"confirmed",result:"at_angle",target_deg:42,actual_deg:42};fixture.publish();fixture.space()');
    assert.equal(await evaluate('fixture.grips().length-fixture.initial'),1,"相同角度但不同编号仍是其他动作");
    await evaluate('fixture.snap.arm.gripper_action={id:15,kind:"angle",status:"confirmed",result:"at_angle",target_deg:75,actual_deg:75};fixture.publish();fixture.space()');
    assert.equal(await evaluate('fixture.grips().length-fixture.initial'),1,"目标不匹配不可恢复快捷键");
    await evaluate('fixture.snap.arm.gripper_action={id:15,kind:"angle",status:"confirmed",result:"contact",target_deg:42,actual_deg:75};fixture.publish();fixture.space()');
    assert.equal(await evaluate('fixture.grips().length-fixture.initial'),1,"接触结果不能确认调角");
    await evaluate('fixture.snap.arm.gripper_deg=42;fixture.snap.arm.gripper_open=null;fixture.snap.arm.gripper_action={id:15,kind:"angle",status:"confirmed",result:"at_angle",target_deg:42,actual_deg:42};fixture.publish();fixture.space()');
    assert.equal(await evaluate('fixture.grips().length-fixture.initial'),1,"中间位置不等于夹爪末点");
    await evaluate('fixture.snap.arm.gripper_deg=75;fixture.snap.arm.gripper_open=true;fixture.snap.arm.gripper_action={id:16,kind:"open",status:"confirmed",actual_deg:75};fixture.publish();fixture.space()');
    assert.equal(await evaluate('fixture.grips().at(-1).open'),false);
    await evaluate('fixture.snap.arm.motors[6].field_age_ms[1]=300;fixture.publish();fixture.snap.arm.motors[6].field_age_ms[1]=10;fixture.publish();fixture.space()');
    assert.equal(await evaluate('fixture.grips().at(-1).open'),false,"失联后的首次切换只用本次实测");
    console.log("ok - rapid gripper toggle never infers an endpoint from an angle or carries intent across lost feedback");
    await evaluate('fixture.initial=fixture.grips().length;fixture.snap.arm.gripper_deg=75.3;fixture.snap.arm.gripper_open=null;Object.assign(fixture.snap.arm.motors[6],{limit_error:"实测 75.3° 超出限位",ok:false});fixture.publish();fixture.space()');
    await wait('document.getElementById("gripFeedback").textContent.includes("75.3° 超出限位") && document.getElementById("motorTable").textContent.includes("位置越界")');
    assert.equal(await evaluate('StationUI.deviceState().gripReady'),false);
    assert.equal(await evaluate('document.getElementById("btnGripClose").disabled'),true);
    assert.equal(await evaluate('fixture.grips().length-fixture.initial'),0);
    assert.equal(await evaluate('StationUI.deviceState().gripAngleFresh'),true);
    await evaluate('fixture.snap.arm.gripper_deg=75;fixture.snap.arm.gripper_open=true;Object.assign(fixture.snap.arm.motors[6],{limit_error:"",ok:true});fixture.publish()');
    console.log("ok - out-of-range M7 angle remains visible and cannot trigger a motion");
    await evaluate('fixture.snap.program={status:"running",phase:"wait_gripper",current_type:"gripper",holding:true};fixture.publish()');
    await wait('document.getElementById("progEvidence").textContent.includes("实测 75.0°")');
    await evaluate('fixture.snap.arm.gripper_action={id:1,status:"confirmed",result:"at_angle",actual_deg:75};fixture.snap.arm.motors[0].field_age_ms[1]=300;fixture.snap.arm.motors[6].field_age_ms[1]=300;fixture.publish()');
    await wait('document.querySelector("#armKv tr td:nth-child(2)").textContent==="未知  /  0.00°" && document.getElementById("gripFeedback").textContent.includes("实测 未知")');
    assert.equal(await evaluate('StationUI.deviceState().positionsFresh'),false);
    assert.equal(await evaluate('document.getElementById("armGripTxt").textContent.includes("实测 未知")'),true);
    assert.equal(await evaluate('document.getElementById("progEvidence").textContent.includes("实测 未知") && document.getElementById("progEvidence").textContent.includes("持物状态未知")'),true);
    for (const id of ["gripFeedback","armGripTxt","progEvidence"]){
      const text=await evaluate('document.getElementById("'+id+'").textContent');
      assert.match(text,/上次动作 #1 确认时 75\.0°/);
      assert.match(text,/反馈不完整或已过期/);
      assert.doesNotMatch(text,/角度已到位/);
    }
    await evaluate('fixture.snap.program={status:"idle"};fixture.snap.arm.gripper_action={};fixture.snap.arm.motors[0].field_age_ms[1]=10;fixture.snap.arm.motors[6].field_age_ms[1]=10;fixture.publish()');
    await wait('StationUI.deviceState().canMove');
    const parkCount=await evaluate('fixture.sent.filter(x=>x.t==="park").length');
    await evaluate('document.getElementById("armFollow").checked=true;fixture.paused=true;const snap=fixture.snap;fixture.pose(snap.seq+1,true)');
    await wait('!StationUI.deviceState().canMove && document.getElementById("powerStatusText").textContent==="使能未知"');
    assert.equal(await evaluate('document.getElementById("btnGripClose").disabled'),true);
    assert.equal(await evaluate('document.querySelector("#armKv tr td:nth-child(2)").textContent.startsWith("未知")'),true);
    assert.equal(await evaluate('document.getElementById("armGripTxt").textContent.includes("实测 未知")'),true);
    assert.equal(await evaluate('fixture.sent.filter(x=>x.t==="park").length'),parkCount+1,"完整状态断流而命令连接仍可写时只松手一次");
    await evaluate('fixture.paused=false;fixture.publish()');
    await wait('StationUI.deviceState().canMove');
    await evaluate('fixture.snap.arm.gripper_deg=null;fixture.snap.arm.gripper_open=null;fixture.snap.arm.motors[6].online=false;fixture.publish()');
    await wait('document.getElementById("btnGripClose").disabled && document.getElementById("gripFeedback").textContent.includes("实测 未知")');
    assert.equal(await evaluate('document.getElementById("btnGripClose").classList.contains("is-on")'),false);
    await evaluate('fixture.snap.connection.owner="other-window";fixture.publish()');
    await wait('document.getElementById("btnPowerToggle").disabled && document.getElementById("btnReleaseControl").textContent==="只读观察"');
    await evaluate('fixture.stopStart=fixture.stopRoutes.length;document.getElementById("btnEstop").click()');
    assert.deepEqual(await evaluate('fixture.stopRoutes.slice(fixture.stopStart)'),[["/ws/stop",{t:"e"}]]);
    assert.equal(await evaluate('document.getElementById("estopBanner").textContent.includes("尚未收到锁存确认")'),true);
    await evaluate('fixture.paused=true;fixture.snap.safety="ESTOP_LATCHED";fixture.publish(2000)');
    assert.equal(await evaluate('StationUI.deviceState().stopPending && document.getElementById("btnClear").disabled'),true);
    await evaluate('fixture.publish(800)');
    assert.equal(await evaluate('StationUI.deviceState().stopPending && document.getElementById("btnClear").disabled'),true,"点击前生成但未过期的锁存帧不能确认本次请求");
    await evaluate('fixture.publish()');
    assert.equal(await evaluate('StationUI.deviceState().stopPending'),true,"原会话继续上报旧锁存不能确认本次请求");
    // 延迟上报可能在备用通道补发后紧接着写入。只统计急停包并逐条核对通道和内容。
    await evaluate('fixture.stops=fixture.sent.filter(m=>m.t==="e").length;fixture.sockets.find(s=>s.readyState===1&&s.url.endsWith("/ws/stop")).close();fixture.sockets.find(s=>s.readyState===1&&s.url.endsWith("/ws/cmd")).send(JSON.stringify({t:"rtt",ms:1}))');
    assert.deepEqual(await evaluate('fixture.stopRoutes.slice(fixture.stopStart)'),[["/ws/stop",{t:"e"}],["/ws/cmd",{t:"e"}]]);
    await evaluate('fixture.paused=false;fixture.snap.connection.session="stopped-1";fixture.snap.safety="ESTOP_LATCHED";fixture.snap.arm.brake_confirmed=false;fixture.snap.arm.writer_error="M3 回读失败";fixture.publish()');
    await wait('document.getElementById("estopBanner").textContent.includes("M3 回读失败")');
    await evaluate('window.dispatchEvent(new Event("focus"))');
    await wait('fixture.sockets.some(s=>s.readyState===1&&s.url.endsWith("/ws/stop"))');
    assert.equal(await evaluate('!StationUI.deviceState().stopPending && fixture.sent.filter(m=>m.t==="e").length===fixture.stops+1'),true);
    console.log("ok - an old latch cannot acknowledge a new stop, and only an unconfirmed stop retries on the command socket");
    assert.equal(await evaluate('document.getElementById("btnClear").disabled'),true);
    await evaluate('fixture.stopStart=fixture.stopRoutes.length;document.getElementById("btnEstop").click();fixture.publish()');
    assert.equal(await evaluate('StationUI.deviceState().stopPending'),true,"重复点击急停后要重新等待锁存");
    await evaluate('fixture.rejectStop=(route)=>fixture.sockets.find(s=>s.readyState===1 && s.url.endsWith(route)).deliver({t:"ack",op:"e",ok:false,error:"模拟急停拒绝"});fixture.rejectStop("/ws/stop");fixture.rejectStop("/ws/stop");fixture.rejectStop("/ws/cmd")');
    assert.deepEqual(await evaluate('fixture.stopRoutes.slice(fixture.stopStart)'),[["/ws/stop",{t:"e"}],["/ws/cmd",{t:"e"}]],"拒绝后只补发到备用通道一次");
    await evaluate('fixture.sockets.find(s=>s.readyState===1 && s.url.endsWith("/ws/cmd")).deliver({t:"ack",op:"e",ok:true,accepted:true});fixture.publish()');
    assert.equal(await evaluate('StationUI.deviceState().stopPending'),true,"受理不确认锁存");
    await evaluate('fixture.snap.connection.session="stopped-2";fixture.publish()');
    await wait('!StationUI.deviceState().stopPending');
    console.log("ok - a rejected stop retries once over the alternate route, and a repeated stop waits for a new latch");
    await evaluate('fixture.snap.connection.owner="";fixture.snap.safety="OPERATING";fixture.snap.arm.writer_error="";fixture.snap.arm.motors[6].online=true;fixture.snap.arm.gripper_deg=75;fixture.snap.arm.gripper_open=true;fixture.publish()');
    console.log("ok - feedback loss stops follow, targets stay distinct, an observer can request an unconfirmed stop");
    await evaluate('document.getElementById("armFollow").checked=true;fixture.snap.connection.status="disconnected";fixture.snap.connection.session="remote-disconnect";fixture.snap.arm.online=false;fixture.publish()');
    await delay(300);
    assert.equal(await evaluate('document.getElementById("mockTxt").textContent'),"无活动设备");
    assert.equal(await evaluate('document.getElementById("armFollow").checked'),false);
    assert.equal(await evaluate('document.getElementById("collectBanner").textContent.includes("本机仿真 · 当前操作")'),false);
    assert.equal(await evaluate('document.getElementById("motorTable").textContent.includes("在线")'),false);
    assert.equal(await evaluate('document.getElementById("armKv").textContent.includes("0.00°")'),false);
    assert.equal(await evaluate('document.getElementById("btnGripOpen").classList.contains("is-on")'),false);
    // A lifecycle disconnect remains authoritative even if an older pose says online.
    await evaluate('fixture.snap.arm.online=true;fixture.publish()');await delay(150);
    assert.equal(await evaluate('document.getElementById("mockTxt").textContent'),"无活动设备");
    assert.equal(await evaluate('document.getElementById("powerStatusText").textContent'),"使能未知");
    assert.equal(await evaluate('document.getElementById("btnPowerToggle").disabled'),true);
    await evaluate('location.hash="#/home"');
    await wait('StationUI.page()==="home"');
    assert.equal(await evaluate('document.querySelector("#homeMetrics .v").textContent'),"未连接");
    console.log("ok - remote disconnect during follow clears the target badge, motor feedback and follow intent; stale online flags cannot revive them");

    await evaluate('fixture.snap.connection.status="connected";fixture.snap.connection.session="restore-simulation";fixture.publish()');
    await wait('document.getElementById("mockTxt").textContent==="本机仿真"');
    await evaluate('fixture.paused=true;fixture.poseSeq=StationUI.snapshot().seq;fixture.pose(fixture.poseSeq-1,false)');
    await delay(180);
    assert.equal(await evaluate('StationUI.snapshot().seq===fixture.poseSeq && StationUI.snapshot().arm.online'),true);
    await evaluate('fixture.pose(fixture.poseSeq,false)');
    await wait('document.getElementById("mockTxt").textContent==="无活动设备"');
    await evaluate('fixture.paused=false');
    await wait('document.getElementById("mockTxt").textContent==="本机仿真"');
    console.log("ok - obsolete binary poses are ignored and current link-loss poses update the header immediately");
    await evaluate('document.getElementById("armFollow").checked=true;fixture.commandDown=true;fixture.sockets.filter(s=>s.url.endsWith("/ws/cmd")&&s.readyState===1).forEach(s=>s.close())');
    await delay(250);
    assert.equal(await evaluate('document.getElementById("mockTxt").textContent'),"设备状态未知");
    assert.equal(await evaluate('document.getElementById("linkTxt").textContent'),"未连接");
    assert.equal(await evaluate('document.getElementById("armFollow").checked'),false);
    assert.equal(await evaluate('document.getElementById("btnPowerToggle").disabled'),true);
    assert.equal(await evaluate('document.getElementById("btnHome").disabled'),true);
    await evaluate('fixture.homesBefore=fixture.sent.filter(m=>m.t==="home").length;document.getElementById("btnHome").click()');
    await evaluate('fixture.beforeStop=fixture.urgentCount||0;document.getElementById("btnEstop").click()');
    assert.equal(await evaluate('(fixture.urgentCount||0)===fixture.beforeStop+1'),true);
    await evaluate('fixture.snap.connection.session="stopped-3";fixture.snap.safety="ESTOP_LATCHED";fixture.publish();fixture.commandDown=false');
    await wait('StationUI.connected() && document.getElementById("mockTxt").textContent==="本机仿真"');
    assert.equal(await evaluate('document.getElementById("armFollow").checked'),false);
    assert.equal(await evaluate('fixture.sent.filter(m=>m.t==="home").length'),await evaluate('fixture.homesBefore'));
    console.log("ok - control-socket loss invalidates status despite continuing telemetry, and reconnection does not resume follow");
    for(const theme of ["light","dark"]){
      await evaluate('StationTheme.set('+JSON.stringify(theme)+');document.querySelector(".connection-details").open=true');
      for(const width of [1440,900,390]){
        await cdp("Emulation.setDeviceMetricsOverride",{width,height:1050,deviceScaleFactor:1,mobile:false});await delay(80);
        assert.equal(await evaluate('document.documentElement.scrollWidth<=innerWidth+1'),true,theme+" "+width);
      }
    }
    assert.deepEqual(await evaluate('fixture.errors'),[]);
    console.log("ok - simulation uses its own endpoint, stale telemetry hides feedback, both themes fit desktop and mobile");
  });
}
main().catch(error=>{console.error(error);process.exitCode=1;});
