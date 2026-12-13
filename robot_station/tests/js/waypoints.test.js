"use strict";

// Exercise the real DOM and native dialog with a mocked station, never hardware.
const assert = require("node:assert/strict");
const fs = require("node:fs");
const http = require("node:http");
const path = require("node:path");
const withBrowser = require("./browser_session.js");
const root = path.resolve(__dirname, "../../robot_station/web/static");

const fixture = `
  const copy = value => JSON.parse(JSON.stringify(value));
  window.testStation = {
    version:1,points:[{name:"取料点",q:[0,40,40,0,0,0],t:2},{name:"放料点",q:[15,40,40,0,0,0],t:5},{name:"路点_3",q:[7.56,40,40,0,0,0],t:2}],
    sent:[], saves:[], waiting:[], holdSaves:false, holdCatalog:false, catalogs:[], errors:[], seq:0, failPath:false, holdPaths:false, waitingPaths:[],
    reply(msg, ok=true) {
      let data = {};
      if (ok && ["points_save","points_import"].includes(msg.action)) {
        ok=msg.points_sha256==="version"+this.version;
        let points=msg.points;
        if(msg.action==="points_import"){
          try{points=JSON.parse(msg.source).waypoints;}catch{ok=false;}
        }
        if(ok){
          this.points=copy(points);
          data={waypoints:copy(points),points_sha256:"version"+(++this.version)};
        }
      }
      if(ok&&msg.t==="path") {
        this.jointId=msg.request_id;
        data={joint_id:this.jointId};
      }
      if(msg.action==="stop"){
        const id=msg.request_id;
        data={interruption:{id,status:"stopping"}};
        setTimeout(()=>feedback([0,40,40,0,0,0],false,{arm:{online:true,interruption:{id,status:"confirmed"}}}),70);
      }
      if (msg.action === "point_capture") data={q:[1,42,43,4,5,6]};
      window.dispatchEvent(new CustomEvent("station:ack",{detail:{request_id:msg.request_id,ok,data,error:"模拟保存失败"}}));
    },
    ack(ok=true) {this.reply(this.waiting.shift(),ok);}
  };
  window.fetch = async url => {
    const data = url === "/api/workspace" ? {waypoints:copy(testStation.points),points_sha256:"version"+testStation.version,programs:["取放"]} : {files:[]};
    if (url === "/api/workspace" && testStation.holdCatalog) await new Promise(resolve => testStation.catalogs.push(resolve));
    return {ok:true,json:async()=>data};
  };
  window.StationUI = {
    page:()=>"work/waypoints",snapshot:()=>null,deviceState:()=>({canMove:!testStation.observer,manual:!testStation.observer,control:!testStation.observer,knownAxes:true,gripReady:true,fresh:true}),releaseManual:()=>{},readTargets:()=>[10,20,30,40,50,60],notice:()=>{},
    sendImmediate(msg) {
      testStation.sent.push(copy(msg));
      if (msg.t === "path") {
        if(testStation.holdPaths) testStation.waitingPaths.push(msg);
        else queueMicrotask(()=>testStation.reply(msg,!testStation.failPath));
        return;
      }
      if (msg.t !== "workbench") return;
      if (msg.action === "points_save") {
        testStation.saves.push(copy(msg.points));
        if(testStation.holdSaves) {testStation.waiting.push(msg);return;}
      }
      queueMicrotask(()=>testStation.reply(msg));
    }
  };
  window.addEventListener("error",ev=>testStation.errors.push(ev.message));
  window.addEventListener("unhandledrejection",ev=>testStation.errors.push(String(ev.reason)));
  document.querySelectorAll(".page").forEach(page=>page.classList.toggle("on",page.id==="page-waypoints"));
  document.getElementById("workNavSelect").value="work/waypoints";
  window.edit = (selector,value) => {const input=document.querySelector(selector);input.value=value;input.dispatchEvent(new Event("change"));};
  window.choose = index => document.querySelector('[data-point-select="'+index+'"]').onclick();
  window.feedback = (q,moving=false,extra={}) => window.dispatchEvent(new CustomEvent("station:snapshot",{detail:{seq:++testStation.seq,program:{status:"idle"},arm:{online:true,q_deg:q,feedback_deg:q,joint_serial:testStation.seq,joint_action:{id:testStation.jointId,status:moving?"moving":"confirmed"},joint_path_active:moving,moving},...extra}}));
  window.click = selector => document.querySelector(selector).click();
`;
const html = fs.readFileSync(path.join(root,"index.html"),"utf8")
  .replace(/<script\b[^>]*>[\s\S]*?<\/script>/g, "")
  .replace("</body>", '<script src="/static/js/control-state.js"></script><script src="/fixture.js"></script><script src="/static/js/numbers.js"></script><script src="/static/js/dialog.js"></script><script src="/static/js/workbench.js"></script></body>');
const server = http.createServer((req,res) => {
  if(req.url === "/") {res.setHeader("Content-Type","text/html; charset=utf-8");res.end(html);return;}
  if(req.url === "/fixture.js") {res.setHeader("Content-Type","text/javascript; charset=utf-8");res.end(fixture);return;}
  const relative = decodeURIComponent(req.url.split("?")[0]).replace(/^\/static\//,"");
  const file = path.resolve(root,relative);
  if(!file.startsWith(root+path.sep)||!fs.existsSync(file)||!fs.statSync(file).isFile()) {res.writeHead(404);res.end();return;}
  res.setHeader("Content-Type",file.endsWith(".css")?"text/css":"text/javascript");res.end(fs.readFileSync(file));
});
const delay = ms => new Promise(resolve=>setTimeout(resolve,ms));
async function until(fn) {
  const end=Date.now()+7000;
  while(Date.now()<end) {const result=await fn();if(result)return result;await delay(20);}
  throw new Error("Timed out waiting for browser state");
}

async function main() {
  await withBrowser(server, "waypoints", async ({cdp, evaluate}) => {
    const wait=async expression=>{
      try{return await until(()=>evaluate(expression));}
      catch(error){
        const context=await evaluate(`({
          losses:window.controlLosses, follow:document.getElementById("armFollow")?.checked,
          commands:window.manualCommands?.slice(-5).map(c=>c.t),
          program:window.StationUI?.snapshot()?.program, arm:window.StationUI?.snapshot()?.arm,
          motion:document.getElementById("wpMotionState")?.textContent, ack:document.getElementById("armAck")?.textContent
        })`);
        throw new Error(error.message+": "+expression+"\n"+JSON.stringify(context));
      }
    };
    const run=async(name,fn)=>{await fn();console.log("ok - "+name);};
    const realStation = process.env.FAFU_REAL_STATION_URL;
    // 无头浏览器用 CPU 绘制 CAD。运动测试保留模型和布局，减少光栅化像素，避免阻塞反馈。
    // 截图、布局检查和独立页面测试仍使用原分辨率。
    const motionTest=realStation && !process.env.FAFU_UI_SCREENSHOTS &&
      !process.env.FAFU_UI_AUDIT && !process.env.FAFU_CARTESIAN_LAYOUT_ONLY;
    await cdp("Emulation.setDeviceMetricsOverride",{width:1440,height:1080,deviceScaleFactor:motionTest?0.5:1,mobile:false});
    await cdp("Page.navigate",{url:realStation ? realStation+"/#/work/waypoints" : "http://127.0.0.1:"+server.address().port+"/"});
    const screenshot=async name=>{
      if(!process.env.FAFU_UI_SCREENSHOTS)return;
      // Explicit bounds avoid Chromium cropping the right edge when it hides
      // the scrollbar and reflows a full-page capture at the wider viewport.
      const size=await evaluate('({width:innerWidth,height:document.documentElement.scrollHeight})');
      const {data}=await cdp("Page.captureScreenshot",{format:"png",captureBeyondViewport:true,clip:{x:0,y:0,...size,scale:1}});
      fs.writeFileSync(path.join(process.env.FAFU_UI_SCREENSHOTS,name+".png"),Buffer.from(data,"base64"));
    };
    if (realStation) {
      await require("./simulation_session.js")({evaluate,wait});
      if(process.env.FAFU_UI_AUDIT){
        await require("./ui_audit_scenarios.js")({evaluate,wait,cdp,screenshot,delay});return;
      }
      if(process.env.FAFU_CARTESIAN_LAYOUT_ONLY){
        await require("./cartesian_scenarios.js").captureLayout({evaluate,wait,run,cdp,screenshot});
        console.log("Cartesian layout review passed");return;
      }
      if(process.env.FAFU_MANUAL_ONLY){
        await require("./manual_scenarios.js")({evaluate,wait,run,delay,cdp,screenshot});
        console.log("manual browser tests passed");return;
      }
      await evaluate('document.getElementById("btnWpAdd").click()');
      await wait('document.querySelectorAll("[data-point-select]").length===1 && document.getElementById("wpSaveState").dataset.state==="saved"');
      const start = await evaluate('StationUI.snapshot().arm.q_deg[0]');
      await evaluate('const input=document.querySelector("[data-point-q=\\"0\\"]");input.value='+JSON.stringify(start+6)+';input.dispatchEvent(new Event("change"))');
      await wait('document.getElementById("wpSaveState").dataset.state==="saved"');
      await evaluate('document.getElementById("btnWpRun").click()');
      await wait('document.getElementById("wpMotionState").dataset.state==="arrived"');
      assert.ok(Math.abs(await evaluate('StationUI.snapshot().arm.q_deg[0]')-start-6)<0.6);
      await screenshot("waypoints-simulation");
      const arrived=await evaluate('StationUI.snapshot().arm.joint_action');
      assert.equal(arrived.status,"confirmed");
      assert.equal(await evaluate('document.getElementById("btnWpStop").disabled'),true);
      // 到位后没有待停目标。另发一段时间足够的路径，确认仍运动时先停止、再等新反馈。
      await evaluate('const otherPoint=document.querySelector("[data-point-q=\\"0\\"]");otherPoint.value='+JSON.stringify(start+24)+';otherPoint.dispatchEvent(new Event("change"))');
      await wait('document.getElementById("wpSaveState").dataset.state==="saved"');
      await evaluate('document.getElementById("wpRunSpeed").value="5";document.getElementById("btnWpRun").click()');
      await wait('StationUI.snapshot().arm.joint_path_active && StationUI.snapshot().arm.q_deg[0]>'+JSON.stringify(start+6.3));
      await evaluate('document.getElementById("btnWpStop").click()');
      await wait('document.getElementById("wpMotionState").textContent.includes("已停止")');
      const stopped=await evaluate('StationUI.snapshot().arm');
      assert.equal(stopped.interruption.status,"confirmed");
      assert.notEqual(stopped.joint_action.id,arrived.id);
      assert.equal(stopped.joint_action.status,"interrupted");
      assert.ok(stopped.feedback_deg[0]<start+24);
      await evaluate('location.hash="#/arm/control"');
      const {manualOnce}=require("./simulation_session.js");
      const {value:beforeInvalid}=await manualOnce(wait,()=>{
        const angle=StationUI.snapshot().arm.feedback_deg[0];
        const input=document.querySelector('[data-jn="0"]');
        input.focus();
        input.value="";
        input.dispatchEvent(new Event("input",{bubbles:true}));
        document.getElementById("btnSendArm").click();
        if(input.getAttribute("aria-invalid")!=="true")throw Error("空白关节目标未被拒绝");
        return angle;
      },arm=>arm.moving===false && document.querySelector('[data-jn="0"]')?.disabled===false &&
        !document.getElementById("btnSendArm").disabled);
      await wait('document.querySelector("[data-jn=\\"0\\"]").getAttribute("aria-invalid")==="true"');
      await delay(200);
      assert.ok(Math.abs(await evaluate('StationUI.snapshot().arm.q_deg[0]')-beforeInvalid)<0.6);
      await evaluate('location.hash="#/work/waypoints"');
      await wait('document.getElementById("page-waypoints").classList.contains("on")');
      await evaluate('document.getElementById("btnWpManual").click()');
      await wait('document.getElementById("btnWpDraftCancel")');
      assert.equal(await evaluate('Array.from(document.querySelectorAll("[data-point-q]")).every(x=>x.value==="")'),true);
      const manualAngles=[beforeInvalid+3,40,40,0,0,0];
      for(let j=0;j<6;j++) {
        await cdp("Input.insertText",{text:String(manualAngles[j])});
        await cdp("Input.dispatchKeyEvent",{type:"keyDown",key:"Tab",code:"Tab",windowsVirtualKeyCode:9});
        await cdp("Input.dispatchKeyEvent",{type:"keyUp",key:"Tab",code:"Tab",windowsVirtualKeyCode:9});
        const library=await evaluate('(async()=>await(await fetch("/api/workspace")).json())()');
        if(j<5)assert.equal(library.waypoints.length,1,"axis "+(j+1)+" must not persist an incomplete point");
      }
      await wait('document.querySelectorAll("[data-point-select]").length===2 && document.getElementById("wpSaveState").dataset.state==="saved"');
      const persisted=await evaluate('(async()=>await(await fetch("/api/workspace")).json())()');
      assert.deepEqual(persisted.waypoints[1].q,manualAngles);
      assert.ok(Math.abs(await evaluate('StationUI.snapshot().arm.q_deg[0]')-beforeInvalid)<0.6);
      await evaluate('window.waypointBeforeReload=true');
      await cdp("Page.reload");
      await wait('!window.waypointBeforeReload && window.StationUI?.connected() && document.querySelectorAll("[data-point-select]").length===2 && !document.getElementById("btnWpManual").disabled');
      await evaluate('document.getElementById("btnWpManual").click()');
      await wait('document.getElementById("btnWpDraftCancel")');
      assert.equal(await evaluate('Array.from(document.querySelectorAll("[data-point-q]")).every(x=>x.value==="")'),true);
      await evaluate('document.getElementById("btnWpDraftCancel").click()');
      assert.equal(await evaluate('document.querySelectorAll("[data-point-select]").length'),2);
      console.log("ok - full station UI records, saves, moves and confirms arrival against the simulated robot");
    } else {
      await wait('document.querySelectorAll("[data-point-select]").length===3');
      await require("./waypoints_scenarios.js")({evaluate,wait,cdp,screenshot,run,delay});
      assert.deepEqual(await evaluate('testStation.errors'),[]);
    }
    console.log("waypoint browser tests passed");
  });
}
main().catch(error=>{console.error(error);process.exitCode=1;});
