"use strict";
// Real DOM, WebGL and native dialogs; all robot commands terminate in this fixture.
const assert=require("node:assert/strict"),fs=require("node:fs"),http=require("node:http"),path=require("node:path");
const withBrowser = require("./browser_session.js");
const root=path.resolve(__dirname,"../../robot_station/web/static");
const fixture=`
  const copy=x=>JSON.parse(JSON.stringify(x));
  const samples=Array.from({length:801},(_,i)=>({t:i/100,pos:[Math.sin(i/150)*0.5,0.7+Math.sin(i/180)*0.3,0.7+Math.cos(i/150)*0.2,Math.sin(i/100)*0.2,0,0],gpos:0.8,vel:[0,0,0,0,0,0]}));
  const persisted=JSON.parse(sessionStorage.getItem("trajectory-fixture")||"null");
  const endpointPose=()=>samples.at(-1).pos.map(q=>q*180/Math.PI);
  window.testStation={files:persisted?.files||[{name:"抓取与放置.jsonl",frames:801,s:8,teach:"drag",mtime:1793260800},{name:"料盘返回.jsonl",frames:801,s:8,teach:"soft"}],histories:persisted?.histories||{},editorVersion:sessionStorage.getItem("old-editor")?1:4,sent:[],errors:[],arm:{online:true,enabled:true,q_deg:endpointPose(),moving:false,gripper_moving:false,gripper_deg:0.8*180/Math.PI,recording:false,replay_active:false},fail:false,hold:false,waiting:[]};
  window.emit=()=>window.dispatchEvent(new CustomEvent("station:snapshot",{detail:{arm:{feedback_deg:copy(testStation.arm.q_deg),...copy(testStation.arm)},program:{status:"idle"},trajectory:{endpoint_hold_id:testStation.endpoint||""}}}));
  window.fetchOriginal=window.fetch;
  window.fetch=async (url,...args)=>url==="/api/traj"?{ok:true,json:async()=>({files:copy(testStation.files)})}:fetchOriginal(url,...args);
  window.StationUI={connected:()=>true,page:()=>location.hash.slice(2),snapshot:()=>({arm:testStation.arm}),deviceState:()=>({canMove:!testStation.observer&&!testStation.expired,manual:!testStation.observer&&!testStation.expired,control:!testStation.observer,knownAxes:!testStation.expired,positionsFresh:!testStation.expired,gripReady:true,gripAngleFresh:true,fresh:true}),releaseManual:()=>{},notice:()=>{},sendImmediate(msg){
    testStation.sent.push(copy(msg));
    const reply=()=>{
      let data={},error="";
      const file=msg.file||"";
      if(testStation.fail){testStation.fail=false;error="模拟操作失败";}
      else if(msg.action==="traj_process"){
        let rows=copy(samples),duration=8,selection={start:0,end:8};
        const history=testStation.histories[file]||{operations:[],future:[]};
        const operations=copy(msg.operations??history.operations),future=msg.future??(msg.operations?[]:history.future);
        for(const op of operations){
          if(op.type==="merge")op.merge_sha256="d".repeat(64);
          const before=duration;
          if(op.type==="trim"){rows=rows.filter(x=>x.t>=op.start&&x.t<=op.end);rows.forEach(x=>x.t-=op.start);duration=op.end-op.start;}
          if(op.type==="speed"){
            if(op.scope==="selection"&&testStation.editorVersion>=3){const delta=(op.end-op.start)/op.factor-(op.end-op.start);rows.forEach(x=>{if(x.t>op.end)x.t+=delta;else if(x.t>=op.start)x.t=op.start+(x.t-op.start)/op.factor;});duration+=delta;}
            else {rows.forEach(x=>x.t/=op.factor);duration/=op.factor;}
          }
          selection=op.type==="select"&&testStation.editorVersion>=3?{start:op.start,end:op.end}:op.scope==="selection"&&testStation.editorVersion>=3?{start:op.start,end:op.end+duration-before}:{start:0,end:duration};
        }
        let name=file;
        if(msg.save){name=(msg.name||"编辑副本")+".jsonl";testStation.files.unshift({name,frames:rows.length,s:duration,teach:"soft"});testStation.histories[name]=copy({operations,future});}
        data={name,channel:testStation.channel||"flat",file_sha256:"f".repeat(64),frames:rows,count:rows.length,duration,max_speed_deg_s:25,preview_stride:1,operations,future,selection,editor_version:testStation.editorVersion,endpoint_hold:true};
      }else if(msg.action==="traj_migrate"){
        if(!msg.confirm_joints_only || msg.source_sha256!=="f".repeat(64))error="缺少迁移依据";
        else{testStation.channel="none";data={name:"迁移_仅关节.jsonl"};testStation.files.unshift({...data,frames:801,s:8,teach:"soft"});}
      }else if(msg.action==="traj_record"){
        const name=(msg.name||"新录制")+".jsonl";
        testStation.arm={online:true,enabled:true,recording:true,traj_file:name,rec_s:1.25,rec_frames:125,q_deg:endpointPose(),moving:false,gripper_moving:false,gripper_deg:0.8*180/Math.PI};
        testStation.files.unshift({name,frames:125,s:1.25,teach:msg.teach});data={name};
      }else if(msg.action==="traj_record_stop"){
        testStation.arm.recording=false;data={name:testStation.arm.traj_file};
      }else if(msg.action==="traj_endpoint"){
        testStation.endpoint=msg.hold_id;data={active:true,pending:true,press:"ready-"+msg.hold_id};
      }else if(msg.action==="traj_endpoint_touch"){
        if(testStation.expireBeforeTouch)testStation.endpoint="";
        data={active:testStation.endpoint===msg.hold_id&&msg.press==="ready-"+msg.hold_id};
        testStation.arm.moving=data.active;
      }else if(msg.action==="traj_endpoint_stop"){
        if(testStation.endpoint===msg.hold_id){testStation.endpoint="";testStation.arm.moving=false;}data={active:false};
      }else if(msg.action==="traj_rename"){
        const name=msg.name+".jsonl";testStation.files.find(x=>x.name===file).name=name;testStation.histories[name]=testStation.histories[file];data={name};
      }else if(msg.action==="traj_delete"){testStation.files=testStation.files.filter(x=>x.name!==file);}
      else if(msg.action==="traj_execute"){testStation.arm.replay_active=true;}
      else if(msg.action==="stop"){testStation.arm.replay_active=false;}
      sessionStorage.setItem("trajectory-fixture",JSON.stringify({files:testStation.files,histories:testStation.histories}));
      window.dispatchEvent(new CustomEvent("station:ack",{detail:{request_id:msg.request_id,ok:!error,data,error}}));
      // 模拟完整状态断流时，旧请求尚未触发的计时器也不能偷发停止后的状态。
      if(!testStation.delayStop)setTimeout(()=>{if(!testStation.delayStop)emit();},10);
    };
    if(testStation.hold)testStation.waiting.push(reply);else queueMicrotask(reply);
  }};
  window.addEventListener("error",ev=>testStation.errors.push(ev.message));
  window.addEventListener("unhandledrejection",ev=>testStation.errors.push(String(ev.reason)));
  window.click=selector=>document.querySelector(selector).click();
  window.edit=(selector,value)=>{const input=document.querySelector(selector);input.value=value;input.dispatchEvent(new Event("change"));};
  window.showPage=()=>{document.querySelectorAll(".page").forEach(x=>x.classList.toggle("on",x.id==="page-"+(location.hash.includes("trajectories")?"trajectories":"arm")));window.Arm3D?.setActive(!location.hash.includes("trajectories"));};
  location.hash="#/work/trajectories";showPage();window.addEventListener("hashchange",showPage);
`;
const metrics=`
  window.renderStats={contexts:0,meshes:0,normals:0,joints:0,segments:0,renders:0,scenes:[],times:[]};
  const nativeRenderer=THREE.WebGLRenderer;
  THREE.WebGLRenderer=function(options){
    const renderer=new nativeRenderer(options);renderStats.contexts++;
    const gl=renderer.getContext();
    if(gl.fenceSync){
      const poll=gl.clientWaitSync.bind(gl);
      gl.clientWaitSync=(f,flags,budget)=>{
        if(budget!==0)throw Error("网页主线程不能阻塞等 GPU");
        if(renderStats.busy){renderStats.polled++;return gl.TIMEOUT_EXPIRED;}
        return poll(f,flags,budget);
      };
      renderStats.canFence=true;
    }
    const render=renderer.render.bind(renderer);
    renderer.render=(scene,camera)=>{renderStats.renders++;renderStats.times.push(performance.now());renderStats.lastScene=scene;renderStats.lastCamera=camera;if(!renderStats.scenes.includes(scene))renderStats.scenes.push(scene);return render(scene,camera);};
    return renderer;
  };
  for(const [type,method,key] of [[THREE.BufferGeometry,"computeVertexNormals","normals"],[THREE.Quaternion,"setFromAxisAngle","joints"],[CanvasRenderingContext2D,"lineTo","segments"]]){
    const original=type.prototype[method];type.prototype[method]=function(...args){renderStats[key]++;return original.apply(this,args);};
  }
  const updateWorld=THREE.Object3D.prototype.updateMatrixWorld;
  renderStats.sceneUpdates=0;
  THREE.Object3D.prototype.updateMatrixWorld=function(...args){
    if(this.isGroup && this.parent?.isScene)renderStats.sceneUpdates++;
    return updateWorld.apply(this,args);
  };
  window.pathError=()=>{
    const scene=renderStats.lastScene;
    const path=scene.children.find(o=>o.type==="Line").geometry.getAttribute("position");
    const root=scene.children.find(o=>o.isGroup);
    const robot=root.clone(false), joints=[];
    let parent=root, group=robot;
    for(let i=0;i<6;i++){
      parent=parent.children.find(child=>child.isGroup);
      const joint=parent.clone(false);group.add(joint);
      group=joint;joints.push(joint);
    }
    const tool=parent.children.find(child=>child.children.some(c=>c.type==="AxesHelper")).clone(false);
    group.add(tool);
    const axes=(testStation.arm.model_sha256?testStation.arm.joint_chain.map(r=>r[1]):
      [[0,0,1],[0,1,0],[0,-1,0],[0,-1,0],[0,0,-1],[1,0,0]]).map(a=>new THREE.Vector3(...a).normalize());
    if(path.count!==samples.length)throw Error("预览轨迹缺帧");
    const point=new THREE.Vector3(),expected=new THREE.Vector3();
    let error=0;
    samples.forEach((frame,i)=>{
      joints.forEach((joint,j)=>joint.quaternion.setFromAxisAngle(axes[j],frame.pos[j]));
      robot.updateMatrixWorld(true);
      error=Math.max(error,point.fromBufferAttribute(path,i).distanceTo(tool.getWorldPosition(expected)));
    });
    return error;
  };
  const nativeFetch=window.fetch;window.fetch=(url,...args)=>{
    if(String(url).endsWith(".bin"))renderStats.meshes++;
    if(String(url).endsWith("link3.bin")&&sessionStorage.getItem("break-part")){
      return Promise.resolve(new Response(new Uint8Array(48)));
    }
    return nativeFetch(url,...args);
  };
  // 夹爪会拆分成三件。逐三角面（含绕序、重复数与浮点位模式）核对拆分后的所有网格。
  window.verifyGeometry=async scene=>{
    const faces=new Map();
    function collect(array,sign){
      const bits=new Uint16Array(array.buffer,array.byteOffset,array.byteLength/2);
      for(let i=0;i<bits.length;i+=18){
        const face=String.fromCharCode(...bits.subarray(i,i+18));
        const count=(faces.get(face)||0)+sign;
        if(count===0)faces.delete(face);else faces.set(face,count);
      }
    }
    for(const name of ["base_link","link1","link2","link3","link4","link5","link6"]){
      const file=await(await nativeFetch("/static/meshes/"+name+".bin")).arrayBuffer();
      collect(new Float32Array(file,12),1);
    }
    let total=0,vertices=0;
    scene.traverse(mesh=>{
      if(!mesh.isMesh)return;
      const g=mesh.geometry,expanded=g.index?g.toNonIndexed():g;
      collect(expanded.attributes.position.array,-1);
      vertices+=g.attributes.position.count;
      total+=expanded.attributes.position.count;
      if(expanded!==g)expanded.dispose();
    });
    return {unmatched:faces.size,vertices,total};
  };
  window.meshIds=scene=>{const ids=[];scene.traverse(object=>{if(object.isMesh)ids.push(object.geometry.uuid);});return ids.sort();};
  window.firstJoint=scene=>scene.children.find(object=>object.isGroup).children.find(object=>object.isGroup).quaternion.toArray();
`;
const html=fs.readFileSync(path.join(root,"index.html"),"utf8").replace(/<script\b[^>]*>[\s\S]*?<\/script>/g,"").replace("</body>",'<script src="/static/js/theme.js"></script><script src="/static/js/control-state.js"></script><script src="/fixture.js"></script><script src="/static/js/dialog.js"></script><script src="/static/vendor/three.min.js"></script><script src="/metrics.js"></script><script src="/static/js/arm3d.js"></script><script src="/static/js/trajectories.js"></script></body>');
const server=http.createServer((req,res)=>{
  if(req.url==="/"){res.setHeader("Content-Type","text/html; charset=utf-8");res.end(html);return;}
  if(req.url==="/fixture.js"){res.setHeader("Content-Type","text/javascript; charset=utf-8");res.end(fixture);return;}
  if(req.url==="/metrics.js"){res.setHeader("Content-Type","text/javascript; charset=utf-8");res.end(metrics);return;}
  const file=path.resolve(root,decodeURIComponent(req.url.split("?")[0]).replace(/^\/static\//,""));
  if(!file.startsWith(root+path.sep)||!fs.existsSync(file)||!fs.statSync(file).isFile()){res.writeHead(404);res.end();return;}
  res.setHeader("Content-Type",file.endsWith(".css")?"text/css":file.endsWith(".bin")?"application/octet-stream":"text/javascript");res.end(fs.readFileSync(file));
});
const delay=ms=>new Promise(resolve=>setTimeout(resolve,ms));
async function until(fn){const end=Date.now()+15000;while(Date.now()<end){const result=await fn();if(result)return result;await delay(25);}throw new Error("Timed out waiting for browser state");}
async function main() {
  await withBrowser(server, "trajectories", async ({cdp, evaluate}) => {
    const wait=async expression=>{
      try{return await until(async()=>{try{return await evaluate(expression);}catch(error){if(/context was destroyed|Cannot find context|Inspected target navigated/.test(error.message))return false;throw error;}});}
      catch(error){
        const context=await evaluate('({ready:document.readyState,fixtureLoaded:!!window.testStation,device:window.StationUI?.deviceState?.(),arm:window.StationUI?.snapshot?.()?.arm,notice:document.getElementById("commandNotice")?.textContent,modelEvents:window.uiModelEvents,modelHint:document.getElementById("gravUrdfHint")?.textContent,errors:window.uiTestErrors,endpoint:window.uiEndpointEvents,record:window.uiRecordingEvent,recDisabled:document.getElementById("btnRecStart")?.disabled,targets:Array.from(document.querySelectorAll("[data-jn]")).map(x=>x.value),sendDisabled:document.getElementById("btnSendArm")?.disabled,draft:document.getElementById("trajDraftState")?.textContent,trajAck:document.getElementById("trajAck")?.textContent,undoDisabled:document.getElementById("btnTrajUndo")?.disabled,sent:window.testStation?.sent?.slice(-5)})');
        const control=await evaluate('({losses:window.controlLosses,teach:window.uiTeach,enabled:document.getElementById("simTeachEnabled")?.checked})');
        throw new Error(error.message+"; condition="+expression+"; control="+JSON.stringify(control)+"; context="+JSON.stringify(context));
      }
    };
    const run=async(name,fn)=>{await fn();console.log("ok - "+name);};
    const screenshot=async(name,selector=null)=>{if(!process.env.FAFU_UI_SCREENSHOTS)return;const clip=selector?await evaluate('(()=>{const r=document.querySelector('+JSON.stringify(selector)+').getBoundingClientRect();return {x:r.x+scrollX,y:r.y+scrollY,width:r.width,height:r.height,scale:1};})()'):null;const {data}=await cdp("Page.captureScreenshot",{format:"png",captureBeyondViewport:true,...(clip?{clip}:{})});fs.writeFileSync(path.join(process.env.FAFU_UI_SCREENSHOTS,name+".png"),Buffer.from(data,"base64"));};
    const drag=async(from,to)=>{
      await cdp("Input.dispatchMouseEvent",{type:"mouseMoved",x:from.x,y:from.y});
      await cdp("Input.dispatchMouseEvent",{type:"mousePressed",x:from.x,y:from.y,button:"left",clickCount:1});
      for(let i=1;i<=8;i++)await cdp("Input.dispatchMouseEvent",{type:"mouseMoved",x:from.x+(to.x-from.x)*i/8,y:from.y+(to.y-from.y)*i/8,button:"left",buttons:1});
      await cdp("Input.dispatchMouseEvent",{type:"mouseReleased",x:to.x,y:to.y,button:"left",clickCount:1});
    };
    // 与路点运动测试一致，给无头软件绘制留出余量。截图和独立绘图测试保留原分辨率。
    const motionTest=process.env.FAFU_REAL_STATION_URL && !process.env.FAFU_UI_SCREENSHOTS;
    await cdp("Emulation.setDeviceMetricsOverride",{width:1600,height:1200,deviceScaleFactor:motionTest?0.5:1,mobile:false});
    if(process.env.FAFU_REAL_STATION_URL){
      await cdp("Page.enable");
      await cdp("Page.addScriptToEvaluateOnNewDocument",{source:'window.uiTestErrors=[];addEventListener("error",e=>uiTestErrors.push(e.message));addEventListener("unhandledrejection",e=>uiTestErrors.push(String(e.reason)));'});
      await cdp("Page.navigate",{url:process.env.FAFU_REAL_STATION_URL+"/#/work/trajectories"});
      await wait('window.StationUI?.connected() && document.getElementById("trajMeta").textContent.includes("201 帧")');
      await wait('document.querySelector("#traj3dHost canvas") && document.getElementById("traj3dOverlay").textContent.includes("CAD")');
      await require("./simulation_session.js")({evaluate,wait});
      const initial=await evaluate('StationUI.snapshot().arm.q_deg');
      await evaluate('document.getElementById("btnTrajPreview").click()');await delay(200);
      await evaluate('document.getElementById("btnTrajPreview").click()');
      assert.deepEqual(await evaluate('StationUI.snapshot().arm.q_deg'),initial);
      await screenshot("trajectories-station");
      await evaluate('document.getElementById("trajIn").value="0.2";document.getElementById("trajOut").value="1.8";document.getElementById("btnTrajTrim").click()');
      await wait('document.getElementById("trajDraftState").dataset.editCount==="1"');
      await evaluate('document.getElementById("trajSaveName").value="integration-edited";document.getElementById("btnTrajSave").click()');
      await wait('document.getElementById("trajSelectedTitle").textContent==="integration-edited"');
      await wait('!document.getElementById("btnTrajExport").disabled');
      // 用实际导出请求和 Blob 校验结果，避免自动化测试写入用户下载目录。
      await evaluate(`(()=>{
        const click=HTMLAnchorElement.prototype.click;
        const fetchOriginal=window.fetch;
        window.fetch=(url,...args)=>{
          if(String(url).startsWith("/api/traj/download?"))window.exportVersion=new URL(url,location.origin).searchParams.get("sha256");
          return fetchOriginal(url,...args);
        };
        HTMLAnchorElement.prototype.click=async function(){
          HTMLAnchorElement.prototype.click=click;window.fetch=fetchOriginal;
          const bytes=await (await fetchOriginal(this.href)).arrayBuffer();
          const digest=await crypto.subtle.digest("SHA-256",bytes);
          window.exportedFile=[this.download,Array.from(new Uint8Array(digest),n=>n.toString(16).padStart(2,"0")).join("")];
        };
        document.getElementById("btnTrajExport").click();
      })()`);
      await wait('window.exportedFile && !document.getElementById("btnTrajApply").disabled');
      assert.deepEqual(await evaluate('window.exportedFile'),["integration-edited.jsonl",await evaluate('window.exportVersion')]);
      await screenshot("trajectories-history");
      await evaluate('document.getElementById("trajIn").value="0.3";document.getElementById("trajOut").value="0.8";document.getElementById("trajIn").dispatchEvent(new Event("change"));document.getElementById("trajEditTool").value="smooth";document.getElementById("trajEditTool").dispatchEvent(new Event("change"));document.getElementById("btnTrajApply").click()');
      await wait('document.getElementById("trajDraftState").dataset.editCount==="2" && !document.getElementById("btnTrajSave").disabled');
      assert.match(await evaluate('document.getElementById("trajHistory").textContent'),/选区 0.300–0.800/);
      await screenshot("trajectories-selection");
      await evaluate('document.getElementById("trajSaveName").value="integration-scoped";document.getElementById("btnTrajSave").click()');
      await wait('document.getElementById("trajSelectedTitle").textContent==="integration-scoped" && !document.getElementById("btnTrajNew").disabled');
      await wait('!document.getElementById("btnTrajEndpoint").disabled');
      await evaluate(`(()=>{
        const b=document.getElementById("btnTrajEndpoint");
        window.uiEndpointEvents=[];
        const record=(type,target)=>uiEndpointEvents.push([Math.round(performance.now()),type,target,b.disabled,b.getAttribute("aria-pressed"),StationUI.deviceState().hudAge]);
        for(const type of ["pointerdown","pointercancel","lostpointercapture","pointerup","blur"])
          window.addEventListener(type,e=>record(type,e.target.id||e.target.parentElement?.id),true);
        window.addEventListener("station:ack",e=>{if(e.detail.action?.startsWith("traj_endpoint"))
          record(e.detail.action,e.detail.error||String(e.detail.data?.active));});
        b.scrollIntoView({block:"center",behavior:"instant"});
      })()`);
      // 等待选中文件和滚动引起的重绘完成，在同一轮检查坐标、反馈与可用性。
      const buttonCenter=async()=>{
        await evaluate('new Promise(resolve=>requestAnimationFrame(()=>requestAnimationFrame(()=>resolve(true))))');
        return wait(`(()=>{
          const b=document.getElementById("btnTrajEndpoint"),r=b.getBoundingClientRect(),x=r.x+r.width/2,y=r.y+r.height/2;
          if(!b.contains(document.elementFromPoint(x,y)))throw Error("末点按钮被遮挡");
          const d=StationUI.deviceState();
          return d.manual && d.hudAge<100 && !b.disabled && {x,y};
        })()`);
      };
      const clickFresh = (id,fields={}) => wait(`(()=>{
        const button=document.getElementById(${JSON.stringify(id)});
        const d=StationUI.deviceState();
        if(button.disabled||!d.manual||!(d.hudAge<100))return false;
        for(const [name,value] of Object.entries(${JSON.stringify(fields)}))document.getElementById(name).value=value;
        // 在同一个浏览器任务内判断和点击。只等待点击条件，点击后绝不补发。
        window.uiRecordingEvent={button:button.id,device:d,mode:document.getElementById("trajInputMode").value};
        button.click();
        return true;
      })()`);
      const startRecording=(mode,name)=>clickFresh("btnRecStart",{trajInputMode:mode,trajRecordName:name});
      let holdButton=await buttonCenter();
      await cdp("Input.dispatchMouseEvent",{type:"mousePressed",...holdButton,button:"left",clickCount:1});
      await wait('StationUI.snapshot().arm.moving');await delay(150);
      await cdp("Input.dispatchMouseEvent",{type:"mouseReleased",...holdButton,button:"left",clickCount:1});
      await wait('!StationUI.snapshot().arm.moving && document.getElementById("btnTrajEndpoint").getAttribute("aria-pressed")==="false"');
      const stopped=await evaluate('StationUI.snapshot().arm.q_deg');await delay(300);
      assert.ok((await evaluate('StationUI.snapshot().arm.q_deg')).every((q,i)=>Math.abs(q-stopped[i])<0.2),"松开移动按钮后仿真姿态应保持");
      holdButton=await buttonCenter();
      await cdp("Input.dispatchMouseEvent",{type:"mousePressed",...holdButton,button:"left",clickCount:1});
      await wait('document.getElementById("trajEndpointLabel").textContent.includes("已到末点") && document.getElementById("btnTrajEndpoint").disabled');
      await cdp("Input.dispatchMouseEvent",{type:"mouseReleased",...holdButton,button:"left",clickCount:1});
      await evaluate('document.getElementById("btnTrajNew").click()');
      await wait('document.getElementById("trajSelectedTitle").textContent.includes("选择轨迹")');
      await startRecording("soft","integration-recorded");
      await wait('StationUI.snapshot().arm.recording');await delay(200);
      await wait('!document.getElementById("btnRecStart").disabled');
      await evaluate('document.getElementById("btnRecStart").click()');
      await wait('document.getElementById("trajSelectedTitle").textContent==="integration-recorded"');
      await clickFresh("btnTrajContinue");
      await wait('StationUI.snapshot().arm.recording');await delay(150);
      await wait('!document.getElementById("btnRecStart").disabled');
      await evaluate('document.getElementById("btnRecStart").click()');
      await wait('!StationUI.snapshot().arm.recording && document.getElementById("trajSelectedTitle").textContent.includes("续录")');
      await clickFresh("btnTrajExecute");
      await wait('StationUI.snapshot().arm.replay_active');
      await evaluate('document.getElementById("btnTrajStop").click()');
      await wait('!StationUI.snapshot().arm.replay_active');
      await evaluate('location.hash="#/arm/control"');
      const {manualOnce}=require("./simulation_session.js");
      await manualOnce(wait,()=>{
        window.beforeHomeId=StationUI.snapshot().arm.joint_action?.id;
        document.getElementById("armSpeed").value="40";
        document.getElementById("btnHome").click();
      },()=>!document.getElementById("btnHome").disabled);
      // 显示角接近零时，回零可能还未确认。核对实测值和准入后只点击一次。
      await manualOnce(wait,()=>{
        document.getElementById("armSpeed").value="10";
        const inputs=document.querySelectorAll("[data-jn]");
        for(const [j,q] of [[0,30],[1,40],[2,40]]){
          inputs[j].value=q;
          inputs[j].dispatchEvent(new Event("input",{bubbles:true}));
        }
        document.getElementById("btnSendArm").click();
      },arm=>arm.joint_action?.status==="confirmed" && arm.joint_action.id &&
        arm.joint_action.id!==window.beforeHomeId && arm.moving===false &&
        arm.feedback_deg?.length===6 && arm.feedback_deg.every(q=>Number.isFinite(q) && Math.abs(q)<0.3) &&
        !document.getElementById("btnSendArm").disabled);
      await wait('StationUI.snapshot().arm.moving && Math.abs(StationUI.snapshot().arm.target_deg[0]-30)<0.2');
      await delay(150);
      const afterHome=await evaluate('StationUI.snapshot().arm.q_deg');
      assert.ok(afterHome[1]<8,"发送位置必须按速度插值，不能回到复位前的旧目标");
      await evaluate('StationUI.sendImmediate({t:"workbench",action:"stop",request_id:"test-stop"})');
      await wait('!StationUI.snapshot().arm.moving');
      await evaluate('location.hash="#/work/trajectories"');
      await wait('!document.getElementById("btnTrajNew").disabled');
      await evaluate('document.getElementById("btnTrajNew").click()');
      await wait('document.getElementById("trajSelectedTitle").textContent.includes("选择轨迹")');
      await startRecording("drag","integration-drag");
      await wait('StationUI.snapshot().arm.recording && StationUI.snapshot().arm.ctrl_mode==="Gravity"');
      await evaluate('location.hash="#/arm/control"');
      await wait('document.querySelectorAll("[data-jn]")[0].disabled');
      assert.equal(await evaluate('document.querySelector("[data-mode=Position]").disabled'),true);
      assert.equal(await evaluate('document.getElementById("simTeachEnabled").checked'),false);
      const beforeDrag=await evaluate('StationUI.snapshot().arm.q_deg[0]');
      await evaluate('{const target=document.querySelectorAll("[data-jn]")[0];target.value=50;target.dispatchEvent(new Event("input",{bubbles:true}));}');
      await delay(100);
      assert.ok(Math.abs((await evaluate('StationUI.snapshot().arm.q_deg[0]'))-beforeDrag)<1e-4,"未启用仿真拖动时姿态应保持；允许 JSON 与 float32 遥测的舍入差异");
      await manualOnce(wait,()=>document.getElementById("simTeachEnabled").click(),
        arm=>arm.recording && arm.ctrl_mode==="Gravity" && !document.getElementById("simTeachEnabled").disabled);
      await wait('!document.querySelectorAll("[data-jn]")[0].disabled');
      await evaluate(`(()=>{
        const send=WebSocket.prototype.send;
        window.uiTeach=[];
        WebSocket.prototype.send=function(payload){
          if(typeof payload==="string"){
            const msg=JSON.parse(payload);
            if(msg.t==="teach")uiTeach.push(msg.q[0]);
          }
          return send.call(this,payload);
        };
        document.querySelector("[data-jn]").focus();
      })()`);
      await delay(130);
      assert.deepEqual(await evaluate("uiTeach"),[],"只聚焦关节输入框不能重发旧示教目标");
      await manualOnce(wait,()=>{
        const target=document.querySelector("[data-jn]");
        if(target.disabled || !document.getElementById("simTeachEnabled").checked)
          throw Error("输入前仿真拖动已关闭");
        target.value=15;
        target.dispatchEvent(new Event("input",{bubbles:true}));
      });
      assert.deepEqual(await evaluate("uiTeach"),[15],"本次编辑必须发送一次新示教目标");
      await wait('Math.abs(StationUI.snapshot().arm.q_deg[0]-15)<0.2');
      assert.equal(await evaluate('StationUI.snapshot().arm.ctrl_mode'),"Gravity");
      await delay(100);
      assert.deepEqual(await evaluate("uiTeach"),[15],"单次编辑只能发送新目标，不能由反馈或定时器重复触发");
      await screenshot("manual-teach-simulation");
      await evaluate('window.dispatchEvent(new Event("blur"))');
      await wait('!document.getElementById("simTeachEnabled").checked && document.querySelector("[data-jn]").disabled');
      await evaluate('location.hash="#/work/trajectories"');
      await wait('document.getElementById("btnRecStart").textContent.includes("停止并保存")');
      await evaluate('document.getElementById("btnRecStart").click()');
      await wait('!StationUI.snapshot().arm.recording && StationUI.snapshot().arm.ctrl_mode==="Position"');
      const models=await evaluate('fetch("/api/urdf").then(r=>r.json())');
      assert.deepEqual(models.files.map(m=>m.name),["fixture-A.urdf","fixture-B.urdf"]);
      assert.equal(await evaluate('StationUI.snapshot().permissions.serial'),false);
      await evaluate(`(()=>{
        window.uiModelEvents=[];
        // 让设备快照和模型目录的回读分开到达，旧目录不得继续宣称已确认。
        const original=window.fetch;
        window.fetch=async(...args)=>{
          const response=await original(...args);
          if(args[0]==="/api/urdf")await new Promise(resolve=>{window.uiModelRelease=()=>{
            delete window.uiModelRelease;resolve();
          };});
          return response;
        };
        window.addEventListener("station:ack",({detail:msg})=>{
          if(["grav_urdf","link"].includes(msg.op))uiModelEvents.push(
            [msg.op,msg.request_id,msg.ok,msg.error,StationUI.deviceState().phase,StationUI.snapshot().arm.urdf]);
        });
      })()`);
      const pickModel=async(name)=>{
        await evaluate('location.hash="#/arm/control"');
        await wait('!document.getElementById("gravUrdf").disabled');
        await evaluate('(()=>{const sel=document.getElementById("gravUrdf");sel.value='+JSON.stringify(name)+';uiModelEvents.push(["change",sel.value,StationUI.deviceState().phase]);sel.dispatchEvent(new Event("change"));})()');
      };
      await pickModel("fixture-B.urdf");
      await wait('StationUI.snapshot().arm.urdf==="fixture-B.urdf" && document.getElementById("gravUrdfHint").textContent.includes("设备使用的模型为 fixture-B.urdf")');
      assert.equal(await evaluate('StationUI.snapshot().arm.model_sha256'),models.files[1].sha256);
      await wait('!!window.uiModelRelease');
      await evaluate('location.hash="#/home"');
      assert.equal(await evaluate('document.getElementById("btnArmDisconnect").disabled'),true);
      await evaluate('uiModelRelease()');
      await wait('!document.getElementById("btnArmDisconnect").disabled');
      await evaluate('document.getElementById("btnArmDisconnect").click()');
      await wait('StationUI.deviceState().phase==="disconnected"');
      await evaluate('location.hash="#/arm/control"');
      await wait('document.getElementById("gravUrdfHint").textContent.includes("下次连接使用的模型为 fixture-B.urdf")');
      await pickModel("fixture-A.urdf");
      await wait('!!window.uiModelRelease');
      assert.equal(await evaluate('document.getElementById("btnArmConnect").disabled && document.getElementById("gravUrdf").disabled'),true);
      assert.equal(await evaluate('document.getElementById("gravUrdfHint").textContent.includes("下次连接使用的模型为")'),false);
      await evaluate('uiModelRelease()');
      await wait('document.getElementById("gravUrdfHint").textContent.includes("下次连接使用的模型为 fixture-A.urdf")');
      assert.equal(await evaluate('StationUI.deviceState().online'),false);
      await evaluate('location.hash="#/home";{const kind=document.getElementById("connectionKind");kind.value="simulation";kind.dispatchEvent(new Event("change"));}');
      await wait('!document.getElementById("btnArmConnect").disabled && document.getElementById("connectionKind").value==="simulation"');
      await evaluate('document.getElementById("btnArmConnect").click()');
      await wait('StationUI.deviceState().online && StationUI.snapshot().arm.urdf==="fixture-A.urdf"');
      assert.deepEqual(await evaluate('uiModelEvents.filter(r=>r[0]==="grav_urdf").map(r=>r[2])'),[true,true]);
      assert.equal(await evaluate('StationUI.snapshot().arm.model_sha256'),models.files[0].sha256);
      assert.equal(await evaluate('StationUI.deviceState().enabled'),false);
      assert.deepEqual(await evaluate('uiTestErrors'),[]);
      console.log("ok - station UI: edit/save, recording, continuation, execution, home/send speed, and explicit simulated drag");
      return;
    }
    await cdp("Page.navigate",{url:"http://127.0.0.1:"+server.address().port+"/"});
    // 导航返回时文档可能只到了一部分。等本页夹具和 DOM 准备好后再校验具体控件。
    // 刷新仍检查旧窗口标记，不能用上一个页面的内容满足断言。
    const waitFixture = expression => wait(
      'document.readyState!=="loading" && !!window.testStation && (' + expression + ')'
    );
    await waitFixture('document.getElementById("trajMeta").textContent.includes("801")');
    await run("offline Chinese font loads and light-mode secondary and disabled text meet contrast targets",async()=>{
      await evaluate('document.fonts.load(\'14px "Noto Sans SC"\',"机械臂 Aa 12")');
      assert.equal(await evaluate('document.fonts.check(\'14px "Noto Sans SC"\',"机械臂 Aa 12")'),true);
      await evaluate('StationTheme.set("light")');await delay(250);
      const contrasts=await evaluate(`(()=>{
        const css=getComputedStyle(document.documentElement),rgb=name=>{let h=css.getPropertyValue(name).trim().replace('#','');if(h.length===3)h=[...h].map(c=>c+c).join('');return h.match(/../g).map(n=>parseInt(n,16)/255);},lum=name=>rgb(name).map(v=>v<=.04045?v/12.92:((v+.055)/1.055)**2.4).reduce((sum,v,i)=>sum+v*[.2126,.7152,.0722][i],0),ratio=(a,b)=>{const x=lum(a),y=lum(b);return (Math.max(x,y)+.05)/(Math.min(x,y)+.05);};
        return [['--text','--card'],['--muted','--card'],['--dim','--bg'],['--disabled-text','--disabled-bg']].map(([a,b])=>({pair:a+'/'+b,ratio:ratio(a,b)}));
      })()`);
      for(const result of contrasts)assert.ok(result.ratio>=4.5,JSON.stringify(result));
      assert.equal(await evaluate('getComputedStyle(document.getElementById("btnTrajEndpoint")).opacity'),"1");
      await screenshot("trajectories-light");
      await evaluate('StationTheme.set("dark")');await delay(250);
    });
    await run("real 3D canvas and independent playback never command hardware",async()=>{
      await wait('document.querySelector("#traj3dHost canvas") && document.getElementById("traj3dOverlay").textContent.includes("CAD") && renderStats.renders>0');
      assert.equal(await evaluate('document.querySelectorAll("#btnRecStop").length'),0);
      const count=await evaluate('testStation.sent.length');
      const geometry=await evaluate("verifyGeometry(renderStats.lastScene)");
      assert.equal(geometry.unmatched,0,"CAD 外形与原始网格不符");
      assert.ok(geometry.vertices<geometry.total/3,"共用顶点，减少绘制时的缓冲区开销 "+JSON.stringify(geometry));
      assert.ok(await evaluate('pathError()')<1e-6,"逐帧比对参考模型工具原点与路径");
      assert.ok(await evaluate('renderStats.sceneUpdates')<100,"预览不应逐帧刷新整套 CAD 场景");
      await evaluate('click("#btnTrajPreview")');
      await wait('!document.getElementById("trajClock").textContent.startsWith("0.00")');
      await evaluate('click("#btnTrajPreview")');
      assert.equal(await evaluate('testStation.sent.length'),count);
      assert.equal(await evaluate('document.getElementById("trajClock").textContent.startsWith("0.00")'),false);
      await screenshot("trajectories-desktop");
    });
    await run("idle views stop drawing and playback reuses the cached joint curves",async()=>{
      await delay(650);
      const idle=await evaluate('renderStats.renders');
      await delay(250);
      assert.equal(await evaluate('renderStats.renders'),idle,"静止视图不应持续渲染");
      const segments=await evaluate('renderStats.segments');
      await evaluate('click("#btnTrajPreview")');await delay(450);await evaluate('click("#btnTrajPreview")');
      const drawn=await evaluate('renderStats.segments');
      assert.ok(drawn-segments<60,"播放时应复用曲线底图，只更新播放头");
      assert.equal(await evaluate('renderStats.contexts'),1,"首次打开轨迹页不应初始化隐藏的主视图");
      console.log("metrics - idle renders: 0; curve segments during playback: "+(drawn-segments));
    });
    await run("page switches share one context and CAD buffers while preserving independent poses",async()=>{
      await delay(650);
      await evaluate('window.previewScene=renderStats.lastScene;window.previewPose=firstJoint(previewScene);window.previewCamera=renderStats.lastCamera.position.toArray()');
      const normals=await evaluate('renderStats.normals');
      const hidden=await evaluate('({renders:renderStats.renders,joints:renderStats.joints})');
      await evaluate('for(let i=0;i<100;i++)Arm3D.setPose([i,40,40,0,0,0],50)');
      await delay(150);
      assert.deepEqual(await evaluate('({renders:renderStats.renders,joints:renderStats.joints})'),hidden,"隐藏主视图应只保存最新状态");
      await evaluate('location.hash="#/arm/control"');
      await wait('document.querySelector("#arm3dHost canvas") && renderStats.scenes.length===2');
      assert.equal(await evaluate('renderStats.contexts'),1);
      assert.equal(await evaluate('renderStats.meshes'),7);
      assert.equal(await evaluate('renderStats.normals'),normals,"第二个视图不应重复解析网格或拆分夹爪");
      assert.deepEqual(await evaluate('meshIds(renderStats.lastScene)'),await evaluate('meshIds(previewScene)'),"两个场景应引用同一套 CAD 几何体");
      assert.ok(Math.abs((await evaluate('firstJoint(renderStats.lastScene)'))[2]-Math.sin(99*Math.PI/360))<1e-6,"重新显示主视图应使用最新姿态");
      await evaluate('location.hash="#/work/trajectories"');
      await wait('document.querySelector("#traj3dHost canvas") && renderStats.lastScene===previewScene');
      assert.deepEqual(await evaluate('firstJoint(previewScene)'),await evaluate('previewPose'));
      assert.deepEqual(await evaluate('renderStats.lastCamera.position.toArray()'),await evaluate('previewCamera'));
      assert.equal(await evaluate('document.querySelectorAll("#arm3dHost canvas,#traj3dHost canvas").length'),1);
      await evaluate('window.pathMaterial=previewScene.children.find(o=>o.type==="Line").material;window.prevDraws=renderStats.renders;renderStats.busy=true');
      const afterSwitch=await evaluate('testStation.arm.joint_chain=Array.from({length:6},()=>[[0.01,0,0],[0,0,1]]);Object.assign(testStation.arm,{urdf:"验证模型",model_sha256:"a".repeat(64),end_frame:"tool_link",tool_xyz:[0.18,0,0],tool_rpy:[0,0,0]});emit();document.querySelector("#traj3dHost canvas").style.visibility');
      assert.equal(afterSwitch,"hidden","新模型不能配旧画面");
      await evaluate('renderStats.busy=false');
      await wait('renderStats.renders>prevDraws && document.querySelector("#traj3dHost canvas").style.visibility==="visible" && document.getElementById("traj3dOverlay").textContent.includes("验证模型")');
      assert.ok(await evaluate('previewScene.children.find(o=>o.type==="Line").material===pathMaterial'),"更新路径无需重编译材质");
      const geometry=await evaluate('(()=>{let p=previewScene.children.find(o=>o.isGroup);for(let i=0;i<6;i++)p=p.children.find(o=>o.isGroup);return [p.position.x,p.children.find(x=>x.children.some(c=>c.type==="AxesHelper")).position.x];})()');
      assert.deepEqual(geometry,[0.01,0.18],"关节偏置与工具同时使用所选模型");
      assert.ok(await evaluate('pathError()')<1e-6,"逐帧比对新模型工具原点与路径");
      await evaluate('testStation.arm.model_sha256="";emit()');
      console.log("metrics - WebGL contexts: 1; CAD fetches: 7; CAD geometries shared across both views");
    });
    await run("high-rate feedback is coalesced and hidden windows suspend all pose work",async()=>{
      await evaluate('location.hash="#/arm/control"');
      await wait('document.querySelector("#arm3dHost canvas") && renderStats.lastScene!==previewScene');
      // 同一静止姿态的 JSON 和二进制反馈精度不同，来回切换不能引起持续重绘。
      await evaluate('window.stillPose=[3.8586185925,5.14482479,5.14482479,0,0,0];Arm3D.setPose(stillPose,43.12)');
      await wait('Math.abs(firstJoint(renderStats.lastScene)[2]-Math.sin(stillPose[0]*Math.PI/360))<1e-6');
      const still=await evaluate('renderStats.renders');
      await evaluate('Arm3D.setPose(stillPose.map(Math.fround),Math.fround(43.12))');
      await delay(250);
      assert.equal(await evaluate('renderStats.renders'),still,"遥测舍入差异不应触发绘制");
      // 慢帧导致失效，再收到完全相同的实测值，不能反复提交同一幅 CAD。
      await evaluate('Arm3D.setPose(null,null)');
      await delay(150);
      assert.equal(await evaluate('document.querySelector("#arm3dHost canvas").style.visibility'),"hidden");
      assert.match(await evaluate('document.getElementById("arm3dOverlay").textContent'),/姿态未知/);
      await evaluate('Arm3D.setPose(stillPose,43.12)');
      await wait('document.querySelector("#arm3dHost canvas").style.visibility==="visible"');
      await delay(150);
      assert.equal(await evaluate('renderStats.renders'),still,"相同姿态恢复不应触发重复绘制");
      await evaluate('Arm3D.setPose(null,null);Arm3D.setPose(stillPose,null)');
      await wait('renderStats.renders>='+String(still+1)+' && document.getElementById("arm3dOverlay").textContent.includes("无夹爪角度")');
      if(await evaluate('renderStats.canFence')){
        // 模拟上一帧长时间未完成。状态照收，只能画最终姿态，丢反馈当下必须遮掉旧画面。
        const before=await evaluate('renderStats.busy=true;renderStats.polled=0;renderStats.renders');
        await evaluate('for(let i=1;i<=20;i++)Arm3D.setPose([i,40,40,0,0,0],50)');
        await delay(250);
        assert.equal(await evaluate('renderStats.renders'),before,"上一帧尚未完成，不得积压绘制");
        assert.ok(await evaluate('renderStats.polled>0'));
        assert.equal(await evaluate('Arm3D.setPose(null,null);document.querySelector("#arm3dHost canvas").style.visibility'),"hidden");
        await evaluate('Arm3D.setPose([37,40,40,0,0,0],50);renderStats.busy=false');
        await wait('document.querySelector("#arm3dHost canvas").style.visibility==="visible" && Math.abs(firstJoint(renderStats.lastScene)[2]-Math.sin(37*Math.PI/360))<1e-6');
        assert.equal(await evaluate('renderStats.renders'),before+1);
      }
      await evaluate('window.feed={start:performance.now(),renders:renderStats.renders,n:0};window.feedTimer=setInterval(()=>Arm3D.setPose([++feed.n%60,40,40,0,0,0],50),2)');
      await delay(650);
      const rate=await evaluate('clearInterval(feedTimer);({elapsed:performance.now()-feed.start,renders:renderStats.renders-feed.renders})');
      assert.ok(rate.renders>0);
      assert.ok(rate.renders<=Math.ceil(rate.elapsed*30/1000)+2,"高频反馈不能突破显示帧率上限");
      await delay(150);
      await evaluate('Object.defineProperty(document,"hidden",{configurable:true,value:true});document.dispatchEvent(new Event("visibilitychange"))');
      const hidden=await evaluate('({renders:renderStats.renders,joints:renderStats.joints})');
      await evaluate('for(let i=0;i<100;i++)Arm3D.setPose([i+24,40,40,0,0,0],50)');
      await delay(150);
      assert.deepEqual(await evaluate('({renders:renderStats.renders,joints:renderStats.joints})'),hidden);
      await evaluate('delete document.hidden;document.dispatchEvent(new Event("visibilitychange"))');
      await wait('Math.abs(firstJoint(renderStats.lastScene)[2]-Math.sin(123*Math.PI/360))<1e-6');
      await evaluate('location.hash="#/work/trajectories"');
      await wait('document.querySelector("#traj3dHost canvas") && renderStats.lastScene===previewScene');
      console.log("metrics - high-rate feedback: "+rate.renders+" draws / "+Math.round(rate.elapsed)+" ms; hidden window draws and joint updates: 0");
    });
    await run("video-style selection supports drag creation, trim handles, movement, keys and touch",async()=>{
      const historyBefore=await evaluate('Number(document.getElementById("trajDraftState").dataset.historyCount)');
      const plot=await evaluate('(()=>{const r=document.getElementById("trajChart").getBoundingClientRect();return {x:r.x+28,y:r.y+r.height/2,width:r.width-36};})()');
      await drag({x:plot.x+plot.width/8,y:plot.y},{x:plot.x+plot.width*5/8,y:plot.y});
      assert.equal(await evaluate('Number(document.getElementById("trajDraftState").dataset.historyCount)'),historyBefore+1,"完整拖动只记录一步，不能把每次 pointermove 都存入历史");
      assert.ok(Math.abs(await evaluate('Number(document.getElementById("trajIn").value)')-1)<0.03);
      assert.ok(Math.abs(await evaluate('Number(document.getElementById("trajOut").value)')-5)<0.03);
      const edge=await evaluate('(()=>{const r=document.getElementById("trajRangeEnd").getBoundingClientRect();return {x:r.x+r.width/2,y:r.y+r.height/2};})()');
      await drag(edge,{x:plot.x+plot.width*6/8,y:edge.y});
      assert.ok(Math.abs(await evaluate('Number(document.getElementById("trajOut").value)')-6)<0.04);
      const middle=await evaluate('(()=>{const r=document.getElementById("trajRange").getBoundingClientRect();return {x:r.x+r.width/2,y:r.y+r.height/2};})()');
      await drag(middle,{x:middle.x+plot.width*0.5/8,y:middle.y});
      assert.ok(Math.abs(await evaluate('Number(document.getElementById("trajIn").value)')-1.5)<0.04);
      assert.ok(Math.abs(await evaluate('Number(document.getElementById("trajOut").value)')-6.5)<0.04);
      await evaluate('document.getElementById("trajRangeStart").focus()');
      const before=await evaluate('Number(document.getElementById("trajIn").value)');
      await cdp("Input.dispatchKeyEvent",{type:"keyDown",key:"ArrowRight",code:"ArrowRight"});
      await cdp("Input.dispatchKeyEvent",{type:"keyUp",key:"ArrowRight",code:"ArrowRight"});
      assert.ok(await evaluate('Number(document.getElementById("trajIn").value)')>before);
      await evaluate('document.getElementById("trajScrub").value=2;document.getElementById("trajScrub").dispatchEvent(new Event("input"));window.dispatchEvent(new KeyboardEvent("keydown",{code:"KeyI"}));document.getElementById("trajScrub").value=3.5;document.getElementById("trajScrub").dispatchEvent(new Event("input"));window.dispatchEvent(new KeyboardEvent("keydown",{code:"KeyO"}));');
      assert.deepEqual(await evaluate('[Number(document.getElementById("trajIn").value),Number(document.getElementById("trajOut").value)]'),[2,3.5]);
      await cdp("Emulation.setTouchEmulationEnabled",{enabled:true});
      await cdp("Input.dispatchTouchEvent",{type:"touchStart",touchPoints:[{x:plot.x+plot.width*0.25,y:plot.y}]});
      await cdp("Input.dispatchTouchEvent",{type:"touchMove",touchPoints:[{x:plot.x+plot.width*0.5,y:plot.y}]});
      await cdp("Input.dispatchTouchEvent",{type:"touchEnd",touchPoints:[]});
      await cdp("Emulation.setTouchEmulationEnabled",{enabled:false});
      assert.ok(Math.abs(await evaluate('Number(document.getElementById("trajOut").value)')-4)<0.04);
      await evaluate('document.getElementById("trajRangeEnd").dispatchEvent(new MouseEvent("dblclick",{bubbles:true}))');
      assert.ok(Math.abs(await evaluate('Number(document.getElementById("trajOut").value)')-4)<0.04,"双击手柄不能意外全选");
      await evaluate('click("#btnTrajSelectAll")');
      assert.equal(await evaluate('document.getElementById("btnTrajExecute").disabled'),false,"仅改变选区不应要求重新保存运动数据才能执行");
      await evaluate('window.dispatchEvent(new KeyboardEvent("keydown",{code:"KeyZ",ctrlKey:true}))');
      await wait('!document.getElementById("btnTrajRedo").disabled');
      assert.ok(Math.abs(await evaluate('Number(document.getElementById("trajOut").value)')-4)<0.04);
      await evaluate('window.dispatchEvent(new KeyboardEvent("keydown",{code:"KeyZ",ctrlKey:true,shiftKey:true}))');
      await wait('Number(document.getElementById("trajOut").value)===8 && !document.getElementById("btnTrajUndo").disabled');
      await evaluate('document.querySelectorAll("[data-traj-restore]")[1].click()');
      await wait('document.getElementById("trajDraftState").dataset.historyCount==="1" && !document.getElementById("btnTrajRestoreSaved").disabled');
      assert.ok(Math.abs(await evaluate('Number(document.getElementById("trajOut").value)')-5)<0.04);
      await evaluate('click("#btnTrajRestoreSaved")');
      await wait('document.getElementById("trajDraftState").dataset.historyCount==="0" && !document.getElementById("btnTrajApply").disabled');
    });
    await run("native numeric input commits one history entry even after a drag keeps the input focused",async()=>{
      await evaluate('const input=document.getElementById("trajOut");input.closest("details").open=true;input.focus()');
      const plot=await evaluate('(()=>{const r=document.getElementById("trajChart").getBoundingClientRect();return {x:r.x+28,y:r.y+r.height/2,width:r.width-36};})()');
      await drag({x:plot.x,y:plot.y},{x:plot.x+plot.width/2,y:plot.y});
      assert.equal(await evaluate('document.activeElement.id'),"trajOut");
      assert.equal(await evaluate('document.getElementById("trajDraftState").dataset.historyCount'),"1");
      await evaluate('document.getElementById("trajOut").select()');
      await cdp("Input.insertText",{text:"8"});
      assert.equal(await evaluate('document.getElementById("trajDraftState").dataset.historyCount'),"1","输入中间状态不能逐字进入历史");
      await evaluate('document.getElementById("btnTrajSelectAll").focus()');
      assert.equal(await evaluate('document.getElementById("trajDraftState").dataset.historyCount'),"2");
      await evaluate('click("#btnTrajUndo")');
      await wait('document.getElementById("trajDraftState").dataset.historyCount==="1" && !document.getElementById("btnTrajApply").disabled');
      assert.ok(Math.abs(await evaluate('Number(document.getElementById("trajOut").value)')-4)<0.04);
      await evaluate('click("#btnTrajRedo")');
      await wait('document.getElementById("trajDraftState").dataset.historyCount==="2" && !document.getElementById("btnTrajApply").disabled');
      assert.equal(await evaluate('Number(document.getElementById("trajOut").value)'),8);
      await evaluate('click("#btnTrajRestoreSaved");document.getElementById("trajOut").closest("details").open=false');
      await wait('document.getElementById("trajDraftState").dataset.historyCount==="0" && !document.getElementById("btnTrajApply").disabled');
    });
    await run("selection preview is local; all processing uses the visible range and full range means select all",async()=>{
      assert.equal(await evaluate('document.getElementById("trajEditScope")'),null);
      const commands=await evaluate('testStation.sent.length');
      await evaluate('edit("#trajIn",0.05);edit("#trajOut",0.15);click("#btnTrajPreviewSelection")');
      await wait('document.getElementById("trajClock").textContent.startsWith("0.15") && document.getElementById("btnTrajPreviewSelection").textContent.includes("预览选区")');
      assert.equal(await evaluate('testStation.sent.length'),commands);
      for(const type of ["idle","smooth","speed","resample","reverse"]){
        await evaluate('edit("#trajIn",1);edit("#trajOut",2);edit("#trajEditTool",'+JSON.stringify(type)+');click("#btnTrajApply")');
        await wait('document.getElementById("trajDraftState").dataset.editCount==="1" && !document.getElementById("btnTrajUndo").disabled');
        const op=await evaluate('testStation.sent.filter(x=>x.action==="traj_process").at(-1).operations.at(-1)');
        assert.equal(op.type,type);assert.equal(op.scope,"selection");assert.equal(op.start,1);assert.equal(op.end,2);
        assert.deepEqual(await evaluate('[Number(document.getElementById("trajIn").value),Number(document.getElementById("trajOut").value)]'),[1,2]);
        await evaluate('click("#btnTrajUndo")');await wait('document.getElementById("trajDraftState").dataset.editCount==="0" && !document.getElementById("btnTrajApply").disabled');
      }
      await evaluate('click("#btnTrajSelectAll");edit("#trajEditTool","smooth");click("#btnTrajApply")');
      await wait('document.getElementById("trajDraftState").dataset.editCount==="1" && !document.getElementById("btnTrajUndo").disabled');
      const all=await evaluate('testStation.sent.filter(x=>x.action==="traj_process").at(-1).operations.at(-1)');
      assert.equal(all.scope,"selection");assert.equal(all.start,0);assert.equal(all.end,8);
      await evaluate('click("#btnTrajUndo")');await wait('!document.getElementById("btnTrajApply").disabled');
      await evaluate('edit("#trajEditTool","merge")');
      assert.match(await evaluate('document.getElementById("btnTrajApply").textContent'),/末尾/);
      await evaluate('click("#btnTrajApply")');
      await wait('document.getElementById("trajDraftState").dataset.editCount==="1" && !document.getElementById("btnTrajUndo").disabled');
      await evaluate('click("#btnTrajUndo")');
      await wait('!document.getElementById("btnTrajRedo").disabled');
      await evaluate('click("#btnTrajRedo")');
      await wait('!document.getElementById("btnTrajUndo").disabled');
      assert.equal(await evaluate('testStation.sent.filter(x=>x.action==="traj_process").at(-1).operations.at(-1).merge_sha256'),"d".repeat(64));
      await evaluate('click("#btnTrajUndo")');
      await wait('!document.getElementById("btnTrajApply").disabled');
      await evaluate('edit("#trajEditTool","idle");click("#btnTrajSelectAll")');
      await screenshot("trajectories-timeline");
    });
    await run("trim, undo, redo, failed operation recovery, and save a copy",async()=>{
      await evaluate('edit("#trajIn",1);edit("#trajOut",6);click("#btnTrajTrim")');
      await wait('document.getElementById("trajDraftState").dataset.editCount==="1"');
      assert.equal(await evaluate('document.getElementById("btnTrajExecute").disabled'),true);
      await evaluate('click("#btnTrajUndo")');await wait('document.getElementById("trajDraftState").dataset.editCount==="0"');
      await evaluate('click("#btnTrajRedo")');await wait('document.getElementById("trajDraftState").dataset.editCount==="1"');
      await evaluate('testStation.fail=true;click("#btnTrajApply")');await wait('document.getElementById("trajAck").textContent.includes("模拟操作失败")');
      assert.equal(await evaluate('document.getElementById("btnTrajApply").disabled'),false);
      assert.equal(await evaluate('document.querySelectorAll("#trajHistory [data-history-kind=edit]").length'),1);
      await evaluate('edit("#trajSaveName","裁剪结果");click("#btnTrajSave")');
      await wait('document.getElementById("trajSelectedTitle").textContent==="裁剪结果"');
      assert.equal(await evaluate('testStation.files.some(x=>x.name==="抓取与放置.jsonl")'),true);
    });
    await run("saved history survives reload and restores any earlier step",async()=>{
      await evaluate('window.trajectoryBeforeReload=true');
      await cdp("Page.reload");
      await waitFixture('!window.trajectoryBeforeReload && typeof window.click==="function" && document.getElementById("trajSelectedTitle").textContent==="裁剪结果"');
      assert.equal(await evaluate('document.getElementById("btnTrajUndo").disabled'),false);
      await evaluate('click("#btnTrajUndo")');await wait('document.getElementById("trajDraftState").dataset.editCount==="0"');
      assert.equal(await evaluate('document.querySelectorAll("#trajHistory [data-history-kind=edit].undone").length'),1);
      await evaluate('click("#btnTrajRestoreSaved")');await wait('document.getElementById("trajDraftState").textContent.includes("已保存")');
      await evaluate('edit("#trajEditTool","smooth");click("#btnTrajApply")');await wait('document.querySelectorAll("#trajHistory [data-history-kind=edit]").length===2');
      await evaluate('document.querySelectorAll("[data-traj-restore]")[0].click()');await wait('document.querySelectorAll("#trajHistory [data-history-kind=edit].undone").length===2');
      await evaluate('click("#btnTrajRestoreSaved")');await wait('document.getElementById("btnRecRename").disabled===false');
    });
    await run("file management lives in library and deletion defaults to cancel",async()=>{
      await evaluate('edit("#trajLibraryName","重命名结果");click("#btnRecRename")');await wait('document.getElementById("trajSelectedTitle").textContent==="重命名结果"');
      await evaluate('click("#btnRecDelete")');await wait('document.getElementById("confirmDialog").open');
      assert.equal(await evaluate('document.activeElement.id'),"confirmCancel");
      await evaluate('click("#confirmCancel")');await wait('!document.getElementById("confirmDialog").open');
      assert.equal(await evaluate('testStation.files.some(x=>x.name==="重命名结果.jsonl")'),true);
    });
    await run("legacy ambiguous gripper requires an explicit migration and keeps the original",async()=>{
      await evaluate('testStation.channel="ambiguous";document.querySelectorAll("[data-file]")[1].click()');
      await wait('!document.getElementById("btnTrajMigrate").hidden && !document.getElementById("btnTrajMigrate").disabled');
      assert.equal(await evaluate('["btnTrajExecute","btnTrajContinue","btnTrajEndpoint","btnTrajSave","btnTrajCopy"].every(id=>document.getElementById(id).disabled)'),true);
      await evaluate('click("#btnTrajMigrate")');await wait('document.getElementById("confirmDialog").open');
      await evaluate('click("#confirmCancel")');await wait('!document.getElementById("btnTrajMigrate").disabled');
      assert.equal(await evaluate('testStation.sent.some(m=>m.action==="traj_migrate")'),false);
      await evaluate('click("#btnTrajMigrate")');await wait('document.getElementById("confirmDialog").open');
      await evaluate('click("#confirmAccept")');await wait('document.getElementById("trajSelectedTitle").textContent==="迁移_仅关节"');
      assert.equal(await evaluate('testStation.files.length>=3 && document.getElementById("trajChannel").textContent==="仅关节"'),true);
      await evaluate('testStation.channel="flat"');
    });
    await run("one record toggle, live library item, page changes and stop-save",async()=>{
      await evaluate('click("#btnTrajNew")');await wait('document.getElementById("trajSelectedTitle").textContent.includes("选择轨迹")');
      await evaluate('edit("#trajRecordName","现场录制");edit("#trajInputMode","soft");click("#btnRecStart")');
      await wait('document.getElementById("btnRecStart").textContent.includes("停止并保存")');
      assert.match(await evaluate('document.querySelector(".traj-file.recording").textContent'),/现场录制/);
      await evaluate('location.hash="#/arm/control"');await delay(50);await evaluate('location.hash="#/work/trajectories"');
      await wait('document.getElementById("page-trajectories").classList.contains("on")');
      assert.equal(await evaluate('testStation.arm.recording'),true);
      await evaluate('click("#btnRecStart")');await wait('document.getElementById("trajSelectedTitle").textContent==="现场录制"');
      assert.equal(await evaluate('testStation.arm.recording'),false);
    });
    await run("endpoint motion requires holding, stops on release/blur, and disables at arrival",async()=>{
      assert.equal(await evaluate('document.getElementById("btnTrajEndpoint").disabled'),true);
      assert.match(await evaluate('document.getElementById("btnTrajContinue").textContent'),/继续录制轨迹/);
      assert.equal(await evaluate('document.querySelectorAll("#btnTrajEndpoint svg,#btnTrajContinue svg").length'),2);
      await evaluate('testStation.arm.q_deg[0]-=10');await delay(220);await evaluate('emit()');
      await wait('!document.getElementById("btnTrajEndpoint").disabled');
      const before=await evaluate('testStation.sent.length');
      await evaluate('StationTheme.set("light")');await delay(250);
      await screenshot("trajectories-continuation-light",".traj-continuation");
      await evaluate('StationTheme.set("dark")');await delay(250);
      await evaluate('click("#btnTrajEndpoint")');
      assert.equal(await evaluate('testStation.sent.length'),before,"普通 click 不能启动机械臂运动");
      const button=await evaluate('(()=>{const b=document.getElementById("btnTrajEndpoint");b.scrollIntoView({block:"center"});const r=b.getBoundingClientRect();return {x:r.x+r.width/2,y:r.y+r.height/2};})()');
      const press=()=>cdp("Input.dispatchMouseEvent",{type:"mousePressed",...button,button:"left",clickCount:1});
      const release=()=>cdp("Input.dispatchMouseEvent",{type:"mouseReleased",...button,button:"left",clickCount:1});
      // 两份快照落在同一个重绘周期，撤销和恢复都必须同步生效。
      assert.deepEqual(await evaluate(`(()=>{
        const disabled=()=>document.getElementById("btnRecStart").disabled;
        const changes=[];
        for(const value of [true,false,true,false]){
          testStation.expired=value;emit();changes.push(disabled());
        }
        return changes;
      })()`),[true,false,true,false]);
      // 按钮上次绘制时状态新鲜，按下时已经过期，不能发起准备请求。
      await evaluate('testStation.expired=true');
      await press();await release();
      assert.equal(await evaluate('testStation.sent.length'),before,"过期点击不可创建按住凭据");
      await evaluate('testStation.expired=false;emit()');
      await wait('!document.getElementById("btnTrajEndpoint").disabled');
      await press();await wait('testStation.sent.some(x=>x.action==="traj_endpoint_touch")');
      const hold=await evaluate('testStation.endpoint');assert.ok(hold);
      assert.equal(await evaluate('document.getElementById("btnRecStart").disabled'),true,"按住移动时不允许另起录制");
      // 松开时即使轨迹库很大，也得先提交停止，再刷新列表。
      await evaluate(`window.addEventListener("pointerup",()=>{
        const search=document.getElementById("trajSearch");
        Object.defineProperty(search,"value",{configurable:true,get(){
          delete search.value;
          window.stopBeforePaint=testStation.sent.at(-1)?.action;
          return search.value;
        }});
      },{once:true,capture:true})`);
      await release();await wait('!testStation.endpoint');
      assert.equal(await evaluate('testStation.sent.filter(x=>x.action==="traj_endpoint_stop").at(-1).hold_id'),hold);
      assert.equal(await evaluate("window.stopBeforePaint"),"traj_endpoint_stop");
      await evaluate("testStation.expireBeforeTouch=true");
      await press();await wait('document.getElementById("trajAck").textContent.includes("按住确认已失效")');
      const expired=await evaluate('testStation.sent.length');
      await evaluate("testStation.expireBeforeTouch=false;emit()");await delay(240);
      assert.equal(await evaluate('testStation.sent.length'),expired,"准备过期后仍按着按钮也不能偷偷开始");
      assert.equal(await evaluate('testStation.arm.moving'),false);
      await release();
      await press();await wait('testStation.endpoint');
      await evaluate('window.dispatchEvent(new Event("blur"))');await wait('!testStation.endpoint');await release();
      await evaluate('testStation.hold=true');await press();await release();
      await evaluate('testStation.hold=false;testStation.waiting.splice(0).forEach(reply=>reply())');
      await wait('!testStation.endpoint && !testStation.arm.moving');
      await evaluate('document.getElementById("btnTrajEndpoint").focus()');
      await cdp("Input.dispatchKeyEvent",{type:"keyDown",key:" ",code:"Space"});await wait('testStation.endpoint');
      await cdp("Input.dispatchKeyEvent",{type:"keyUp",key:" ",code:"Space"});await wait('!testStation.endpoint');
      await press();await wait('testStation.endpoint && testStation.arm.moving');
      await evaluate('testStation.arm.q_deg[0]+=10;emit()');
      assert.ok(await evaluate('testStation.endpoint'),"途经末点但仍在运动时不能判为到位");
      assert.equal(await evaluate('document.getElementById("btnTrajContinue").disabled'),true);
      await evaluate('testStation.arm.moving=false;emit()');
      await wait('!testStation.endpoint && document.getElementById("btnTrajEndpoint").disabled');await release();
      assert.match(await evaluate('document.getElementById("trajEndpointLabel").textContent'),/已到末点/);
      assert.equal(await evaluate('document.getElementById("btnTrajContinue").disabled'),false);
    });
    await run("a stale click cannot request continuation or execution, even before repaint",async()=>{
      for(const id of ["btnTrajContinue","btnTrajExecute"]){
        await wait(`!document.getElementById(${JSON.stringify(id)}).disabled`);
        const sent=await evaluate("testStation.sent.length");
        await evaluate(`testStation.expired=true;click("#${id}")`);
        assert.equal(await evaluate("testStation.sent.length"),sent,id+" 不能沿用已过期的权限");
        await evaluate("testStation.expired=false;emit()");
        assert.equal(await evaluate("testStation.sent.length"),sent,id+" 不能在反馈恢复后补发");
      }
    });
    await run("continuation and hardware playback send only explicit commands",async()=>{
      await evaluate('click("#btnTrajContinue")');await wait('testStation.arm.recording');
      assert.match(await evaluate('testStation.sent.filter(x=>x.action==="traj_record").at(-1).file'),/现场录制/);
      await evaluate('click("#btnRecStart")');await wait('!testStation.arm.recording && !document.getElementById("btnTrajExecute").disabled');
      await evaluate('click("#btnTrajExecute")');await wait('!document.getElementById("btnTrajStop").hidden');
      assert.equal(await evaluate('testStation.sent.at(-1).rate'),0.5);
      await evaluate('testStation.delayStop=true;click("#btnTrajStop")');
      await wait('!testStation.arm.replay_active');
      assert.equal(await evaluate('document.getElementById("btnTrajNew").disabled'),true,"受理应答不能提前解锁");
      await evaluate('testStation.delayStop=false;emit()');
      await wait('!document.getElementById("btnTrajNew").disabled');
    });
    await run("dirty selection requires confirmation and mobile fits viewport",async()=>{
      await evaluate('edit("#trajIn",1);edit("#trajOut",2)');
      assert.equal(await evaluate('document.getElementById("trajDraftState").dataset.editCount'),"0");
      await evaluate('click("#btnTrajNew")');await wait('document.getElementById("confirmDialog").open');
      await evaluate('click("#confirmCancel")');await wait('!document.getElementById("confirmDialog").open');
      assert.ok(await evaluate('document.querySelectorAll("#trajHistory [data-history-kind=selection]").length')>0);
      await cdp("Emulation.setDeviceMetricsOverride",{width:390,height:844,deviceScaleFactor:1,mobile:true});
      await delay(100);assert.equal(await evaluate('document.documentElement.scrollWidth<=innerWidth'),true);
      await screenshot("trajectories-mobile");
    });
    await run("old motion services cannot silently process a selected range as the whole trajectory",async()=>{
      await evaluate('edit("#trajEditTool","speed");edit("#trajFactor",2);testStation.editorVersion=1;click("#btnTrajApply")');
      await wait('document.getElementById("trajAck").textContent.includes("旧版") && !document.getElementById("btnTrajApply").disabled');
      assert.match(await evaluate('document.getElementById("trajMeta").textContent'),/8.00 s/);
      assert.deepEqual(await evaluate('[Number(document.getElementById("trajIn").value),Number(document.getElementById("trajOut").value)]'),[1,2]);
      assert.equal(await evaluate('document.getElementById("trajDraftState").dataset.editCount'),"0");
      await evaluate('testStation.editorVersion=4;click("#btnTrajRestoreSaved")');
      await wait('document.getElementById("trajDraftState").dataset.historyCount==="0"');
      await evaluate('sessionStorage.setItem("old-editor","1");window.trajectoryBeforeReload=true');
      await cdp("Page.reload");
      await waitFixture('!window.trajectoryBeforeReload && document.getElementById("trajAck").textContent.includes("旧版")');
      assert.equal(await evaluate('document.getElementById("btnTrajApply").disabled'),true);
      const before=await evaluate('testStation.sent.length');
      await evaluate('click("#btnTrajApply");click("#btnTrajSave")');
      assert.equal(await evaluate('testStation.sent.length'),before);
    });
    assert.deepEqual(await evaluate('testStation.errors'),[]);
    await run("partial CAD cannot masquerade as a complete arm",async()=>{
      await evaluate('sessionStorage.setItem("break-part","1");window.beforeMissingMesh=true');
      await cdp("Page.reload");
      await waitFixture('!window.beforeMissingMesh && window.renderStats?.renders>0');
      assert.match(await evaluate('document.getElementById("traj3dOverlay").textContent'),/简化外形/);
      assert.deepEqual(await evaluate('testStation.errors'),[]);
    });
    console.log("trajectory browser tests passed");
  });
}
main().catch(error=>{console.error(error);process.exitCode=1;});
