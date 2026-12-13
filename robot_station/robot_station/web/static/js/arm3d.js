/* 当前模型给出关节链和工具变换。V1 CAD 网格只作形状参考，离线预览明确标出参考坐标。 */
(function (global) {
  "use strict";

  var REFERENCE = [
    { xyz: [0, 0, 0.0584], axis: [0, 0, 1], r: 0.028, color: 0x8b9aab },
    { xyz: [0.018199, 0, 0.053], axis: [0, 1, 0], r: 0.022, color: 0x5ec8ff },
    { xyz: [-0.26, 0, 0], axis: [0, -1, 0], r: 0.020, color: 0x9aa8b8 },
    { xyz: [0.23, 0, 0.06], axis: [0, -1, 0], r: 0.018, color: 0x5ec8ff },
    { xyz: [0.07, 0, 0.036319], axis: [0, 0, -1], r: 0.014, color: 0x9aa8b8 },
    { xyz: [0.02345, 0, -0.039], axis: [1, 0, 0], r: 0.012, color: 0x5ec8ff },
  ];
  var MESH_NAMES = ["base_link", "link1", "link2", "link3", "link4", "link5", "link6"];
  /* First CAD palette: segmented light greys (not URDF 0.75 wash, not black joints). */
  var MESH_COLORS = [0x8a9199, 0x9aa3ad, 0xb8c0c8, 0x9aa3ad, 0xb8c0c8, 0x9aa3ad, 0xc5cdd4];
  // One context and one set of immutable CAD buffers for every workspace.
  // Views own only their transforms, camera, gripper state and path line.
  var sharedRenderer = null, frameFence = null;
  var activeView = null;
  var meshPromise = null;
  var cadMaterials = Object.create(null);
  var renderWidth = 0, renderHeight = 0, renderDpr = 0;
  var FRAME_MS = 1000 / 30;

  function themeColor(name, fallback) {
    return getComputedStyle(document.documentElement).getPropertyValue(name).trim() || fallback;
  }

  // 无 WebGL 时仍按同一关节链、工具偏移和透视相机投影。此视图只读场景矩阵。
  function projectedRenderer() {
    const canvas=document.createElement("canvas"), ctx=canvas.getContext("2d",{alpha:false});
    if(!ctx) throw new Error("Canvas 2D 不可用");
    canvas.dataset.renderer="projected";
    let scale=1;
    function render(scene,camera,view) {
      scene.updateMatrixWorld();
      camera.updateMatrixWorld();
      const w=canvas.width/scale,h=canvas.height/scale;
      ctx.setTransform(scale,0,0,scale,0,0);
      ctx.fillStyle=scene.background.getStyle();
      ctx.fillRect(0,0,w,h);
      ctx.lineCap="round";ctx.lineJoin="round";
      const factor=h/(2*Math.tan(camera.fov*Math.PI/360));
      const vec=new THREE.Vector3();
      function project(x,y,z,node) {
        vec.set(x,y,z);
        if(node) vec.applyMatrix4(node.matrixWorld);
        vec.applyMatrix4(camera.matrixWorldInverse);
        const depth=-vec.z;
        if(!(depth>camera.near && depth<camera.far))return null;
        const k=factor/depth;
        return {x:w/2+vec.x*k,y:h/2-vec.y*k,k,depth};
      }
      function segment(a,b,color,width) {
        if(!a||!b)return;
        ctx.strokeStyle=color;ctx.lineWidth=width;
        ctx.beginPath();ctx.moveTo(a.x,a.y);ctx.lineTo(b.x,b.y);ctx.stroke();
      }
      for(let i=-7;i<=7;i++){
        const n=i/10, color=i?view.gridMinor:view.gridMajor;
        segment(project(n,0,-.7),project(n,0,.7),color,1);
        segment(project(-.7,0,n),project(.7,0,n),color,1);
      }
      if(view.path){
        const points=view.path.geometry.getAttribute("position");
        // 超长轨迹仅在屏幕投影抽点，保留两端，原始轨迹和执行数据不变。
        const max=Math.min(points.count,1800);
        ctx.strokeStyle=view.path.material.color.getStyle();
        ctx.lineWidth=2;ctx.beginPath();
        let connected=false;
        for(let j=0;j<max;j++){
          const p=Math.round(j*(points.count-1)/(max-1));
          const q=project(points.getX(p),points.getY(p),points.getZ(p));
          if(q) {
            if(connected)ctx.lineTo(q.x,q.y);else ctx.moveTo(q.x,q.y);
          }
          connected=!!q;
        }
        ctx.stroke();
      }
      if(!view.robot.visible)return;
      const layers=[];
      function link(a,b,r,color) {
        if(!a||!b)return;
        const width=Math.max(2,r*(a.k+b.k));
        layers.push({depth:(a.depth+b.depth)/2,paint(){
          segment(a,b,"#243749",width+2);
          segment(a,b,color,width);
          segment(a,b,"rgba(255,255,255,.17)",width*.36);
        }});
      }
      function hubAt(a,r) {
        if(!a)return;
        const size=Math.max(3,r*a.k);
        layers.push({depth:a.depth,paint(){
          const light=ctx.createRadialGradient(a.x-size*.3,a.y-size*.32,0,a.x,a.y,size);
          light.addColorStop(0,"#f5faff");light.addColorStop(.55,"#b0c2d3");light.addColorStop(1,"#4c657a");
          ctx.fillStyle=light;ctx.beginPath();ctx.arc(a.x,a.y,size,0,Math.PI*2);ctx.fill();
        }});
      }
      let last=project(0,0,0,view.robot);
      link(last,project(0,0,.022,view.robot),.038,"#536d85");
      view.nodes.forEach((node,i)=>{
        const p=project(0,0,0,node),r=view.joints[i].r;
        link(last,p,r,i%2?"#389cc5":"#94a8bc");
        hubAt(p,r*1.16);last=p;
      });
      const tool=project(0,0,0,view.tip);
      link(last,tool,.012,"#43afd9");
      for(const jaw of view.jaws)if(jaw?.visible){
        const start=project(-.028,0,0,jaw);
        link(tool,start,.008,"#849bad");
        link(start,project(.028,0,0,jaw),.006,"#c5d0db");
      }
      layers.sort((a,b)=>b.depth-a.depth).forEach(layer=>layer.paint());
      segment(tool,project(.07,0,0,view.tip),view.axes[0],2);
      segment(tool,project(0,.07,0,view.tip),view.axes[1],2);
      segment(tool,project(0,0,.07,view.tip),view.axes[2],2);
    }
    return {
      projected:true,domElement:canvas,render,
      setPixelRatio(dpr){scale=dpr;},
      setSize(w,h){canvas.width=Math.round(w*scale);canvas.height=Math.round(h*scale);}
    };
  }

  function getRenderer() {
    if (!sharedRenderer) {
      try {
        sharedRenderer = new THREE.WebGLRenderer({ antialias: true, alpha: false });
        sharedRenderer.setClearColor(themeColor("--view-bg", 0x070b10), 1);
        const canvas = sharedRenderer.domElement;
        canvas.addEventListener("webglcontextlost", () => {
          frameFence = null;
          canvas.style.visibility = "hidden";
        });
        canvas.addEventListener("webglcontextrestored", () => activeView?.setActive(true));
      } catch (error) {
        sharedRenderer = projectedRenderer();
      }
      sharedRenderer.domElement.style.display = "block";
      sharedRenderer.domElement.style.width = "100%";
      sharedRenderer.domElement.style.height = "100%";
    }
    return sharedRenderer;
  }

  // 两个视图共用同一个上下文。慢显卡和软件渲染时，上一帧没有完成就不继续排队。
  // 查询等待时间始终为零。下一次绘制直接取最新数据，让出主线程处理松手和反馈。
  function framePending(gl) {
    if (!frameFence) return false;
    if (gl.clientWaitSync(frameFence, 0, 0) === gl.TIMEOUT_EXPIRED) return true;
    gl.deleteSync(frameFence);
    frameFence = null;
    return false;
  }

  function cadMaterial(color) {
    if (!cadMaterials[color]) cadMaterials[color] = new THREE.MeshPhongMaterial({
      color: color,
      specular: 0x2a3038,
      shininess: 48,
      side: THREE.DoubleSide,
      flatShading: true,
    });
    return cadMaterials[color];
  }

  function cadGeometry(tris) {
    // FARM 仅包含三角面坐标，使用面法线着色。只共享位模式完全相同的顶点，
    // 保留全部三角面与绕序。夹指先分组，避免不同部件共用同一个变换。
    const src = tris instanceof Float32Array ? tris : new Float32Array(tris);
    const bits = new Uint16Array(src.buffer, src.byteOffset, src.length * 2);
    const count = src.length / 3;
    const indices = count < 65536 ? new Uint16Array(count) : new Uint32Array(count);
    const positions = new Float32Array(src.length);
    const vertices = new Map();
    for (let i = 0; i < count; i++) {
      const p = i * 6;
      const key = String.fromCharCode(bits[p], bits[p+1], bits[p+2], bits[p+3], bits[p+4], bits[p+5]);
      let index = vertices.get(key);
      if (index === undefined) {
        index = vertices.size;
        vertices.set(key, index);
        positions[3*index] = src[3*i];
        positions[3*index+1] = src[3*i+1];
        positions[3*index+2] = src[3*i+2];
      }
      indices[i] = index;
    }
    const geo = new THREE.BufferGeometry();
    geo.setAttribute("position", new THREE.BufferAttribute(positions.slice(0, vertices.size * 3), 3));
    geo.setIndex(new THREE.BufferAttribute(indices, 1));
    geo.computeVertexNormals();
    geo.computeBoundingSphere();
    return geo;
  }

  function splitLink6(pos) {
    var body = [];
    var left = [];
    var right = [];
    var tipInner = 1e9;
    var i;
    for (i = 0; i + 8 < pos.length; i += 9) {
      var y0 = pos[i + 1], y1 = pos[i + 4], y2 = pos[i + 7];
      var x0 = pos[i], x1 = pos[i + 3], x2 = pos[i + 6];
      var maxX = Math.max(x0, x1, x2);
      var dest = body;
      if (maxX > 0.04 && y0 > 0.016 && y1 > 0.016 && y2 > 0.016) dest = left;
      else if (maxX > 0.04 && y0 < -0.016 && y1 < -0.016 && y2 < -0.016) dest = right;
      dest.push(x0, y0, pos[i + 2], x1, y1, pos[i + 5], x2, y2, pos[i + 8]);
      if (dest === left && maxX > 0.10) {
        tipInner = Math.min(tipInner, y0, y1, y2);
      }
    }
    if (body.length < 9 || left.length < 90 || right.length < 90) return null;
    var travel = 0.042;
    if (tipInner < 1e8) travel = Math.max(0.028, Math.min(0.07, tipInner - 0.003));
    return {
      body: cadGeometry(body),
      left: cadGeometry(left),
      right: cadGeometry(right),
      travel: travel,
    };
  }

  function parseFarm(buf) {
    if (!buf || buf.byteLength < 12) return null;
    var v = new DataView(buf);
    if (v.getUint8(0) !== 0x46 || v.getUint8(1) !== 0x41 || v.getUint8(2) !== 0x52 || v.getUint8(3) !== 0x4d) {
      return null;
    }
    const n = v.getUint32(8, true);
    if (v.getUint32(4, true) !== 1 || !n || buf.byteLength !== 12 + n * 36) return null;
    const triangles = new Float32Array(buf, 12, n * 9);
    return triangles.every(Number.isFinite) ? triangles : null;
  }

  function loadMeshes() {
    if (!meshPromise) meshPromise = Promise.all(MESH_NAMES.map(async (name, i) => {
      const response = await fetch("/static/meshes/" + name + ".bin", {cache:"force-cache"});
      const triangles = response.ok && parseFarm(await response.arrayBuffer());
      if (!triangles) return null;
      return i === 6 ? splitLink6(triangles) : cadGeometry(triangles);
    })).then(parts => {
      // 缺件会误导操作者对连杆、工具或夹爪位置的判断。整套退回同一关节链的简化外形。
      if (!parts.every(Boolean)) return null;
      const geos = parts.slice(0, 6);
      geos.gripper = parts[6];
      geos.push(geos.gripper.body);
      return geos;
    }).catch(() => null);
    return meshPromise;
  }

  function createArm3D(hostId, overlayId) {
  var GRIP_LO = 0;
  var GRIP_HI = 105;
  var JAW_TRAVEL = 0.042;
  var JOINTS=REFERENCE, TOOL=[0.165,0,0], rpy=[0,0,0];
  var modelKey="", modelName="参考坐标", toolNode=null, bones=[];
  var poseKnown=false;
  var host = null, overlay = null, renderer = null, scene = null, camera = null;
  var robot = null, nodes = [], jointAxes = [];
  var jawL = null, jawR = null, jawLCad = null, jawRCad = null;
  var lastGrip = null;
  var raf = 0, timer = 0, lastRender = -Infinity;
  var active = false, ready = false, dirty = true, poseDirty = true, pathDirty = false, inTick = false;
  var az = 0.95, el = 0.38, dist = 1.15;
  var lookX = 0.04, lookY = 0.16, lookZ = 0;
  var dragging = false, lastX = 0, lastY = 0;
  var lastQ = [0, 0, 0, 0, 0, 0];
  // 只用于手动页的显示。更换视图、模型、相机或画布后旧画面不可复用。
  var liveFrame = null;
  var needsFit = true, cadOk = false, pathLine = null, pathFrames = [];
  var grid = null, palette = null, pathMaterial = null;

  function $(id) { return document.getElementById(id); }
  function setOverlay(text) {
    overlay = overlay || $(overlayId);
    if (overlay && overlay.textContent !== text) overlay.textContent = text;
  }

  function placeBone(mesh,to){
    var dir=new THREE.Vector3().fromArray(to), len=dir.length();
    mesh.visible=len>=1e-5;
    if(!mesh.visible)return;
    mesh.scale.y=len;
    mesh.position.copy(dir).multiplyScalar(0.5);
    mesh.quaternion.setFromUnitVectors(new THREE.Vector3(0,1,0),dir.normalize());
  }

  function bone(parent,to,radius,color) {
    var mesh=new THREE.Mesh(new THREE.CylinderGeometry(radius*0.88,radius,1,14),
                            new THREE.MeshLambertMaterial({color:color}));
    placeBone(mesh,to);bones.push(mesh);parent.add(mesh);
  }

  function hub(parent, radius, color) {
    var mesh = new THREE.Mesh(
      new THREE.SphereGeometry(radius * 1.15, 16, 12),
      new THREE.MeshLambertMaterial({ color: color })
    );
    parent.add(mesh);
  }

  function triad(size) {
    var axes = new THREE.AxesHelper(size);
    colorTriad(axes);
    var mats = axes.material;
    if (Array.isArray(mats)) {
      mats.forEach(function (m) {
        if (m) m.depthTest = false;
      });
    } else if (mats) {
      mats.depthTest = false;
    }
    axes.renderOrder = 2;
    return axes;
  }
  function colorTriad(axes) {
    if (axes.setColors) axes.setColors(
      new THREE.Color(themeColor("--axis-x", 0xff8a96)),
      new THREE.Color(themeColor("--axis-y", 0x5dd59c)),
      new THREE.Color(themeColor("--axis-z", 0x70bcff)));
  }

  function lookAtTarget() {
    return new THREE.Vector3(lookX, lookY, lookZ);
  }

  function placeCamera() {
    if (!camera) return;
    var e = Math.max(-1.15, Math.min(1.25, el));
    var target = lookAtTarget();
    camera.position.set(
      target.x + dist * Math.cos(e) * Math.sin(az),
      target.y + dist * Math.sin(e),
      target.z + dist * Math.cos(e) * Math.cos(az)
    );
    camera.lookAt(target);
    invalidate();
  }

  function updateCameraFit() {
    if (!robot || !camera || !host) return;
    robot.updateMatrixWorld(true);
    var box = new THREE.Box3().setFromObject(robot);
    if (pathLine) box.union(new THREE.Box3().setFromObject(pathLine));
    if (!box.isEmpty()) {
      var sphere = box.getBoundingSphere(new THREE.Sphere());
      lookX = sphere.center.x;
      lookY = sphere.center.y;
      lookZ = sphere.center.z;
      var vFov = (camera.fov * Math.PI) / 180;
      var aspect = Math.max(0.35, camera.aspect || (host.clientWidth / Math.max(1, host.clientHeight)));
      var hFov = 2 * Math.atan(Math.tan(vFov / 2) * aspect);
      var fit = sphere.radius / Math.sin(Math.min(vFov, hFov) / 2);
      dist = Math.max(0.55, Math.min(2.8, fit * 1.38));
    }
    placeCamera();
    needsFit = false;
  }

  function fitCamera() {
    needsFit = true;
    invalidate();
  }

  function applyGripVisual() {
    // 无开度采样时隐藏夹指，不按目标角或开合布尔值补动画。
    for (var jaw of [jawLCad,jawRCad,jawL,jawR]) if(jaw)jaw.visible=lastGrip!==null;
    if(lastGrip===null)return;
    var t=Math.max(0,Math.min(1,(lastGrip-GRIP_LO)/(GRIP_HI-GRIP_LO)));
    var close = 1 - t;
    if (jawLCad) jawLCad.position.y = -close * JAW_TRAVEL;
    if (jawRCad) jawRCad.position.y = close * JAW_TRAVEL;
    var spread = 0.005 + t * 0.02;
    if (jawL) jawL.position.y = spread;
    if (jawR) jawR.position.y = -spread;
  }

  function applyJoints(qDeg) {
    var i;
    for (i = 0; i < nodes.length; i += 1) {
      var q = qDeg[i] * Math.PI / 180;
      nodes[i].quaternion.setFromAxisAngle(jointAxes[i], q);
    }
  }

  function buildRobot(geos) {
    if (robot && scene) scene.remove(robot);
    robot = new THREE.Group();
    robot.rotation.x = -Math.PI / 2;
    var useCad = !!(geos && geos[0]);
    cadOk = useCad;
    jawLCad = null;
    jawRCad = null;
    jawL = null;
    jawR = null;

    if (useCad) {
      robot.add(new THREE.Mesh(geos[0], cadMaterial(MESH_COLORS[0])));
    } else {
      var base = new THREE.Mesh(
        new THREE.CylinderGeometry(0.055, 0.062, 0.036, 24),
        new THREE.MeshLambertMaterial({ color: 0x3a4654 })
      );
      base.rotation.x = Math.PI / 2;
      base.position.z = 0.018;
      robot.add(base);
    }
    robot.add(triad(0.08));

    var parent = robot;
    nodes = []; bones = [];
    var i;
    for (i = 0; i < JOINTS.length; i += 1) {
      var spec = JOINTS[i];
      if (!useCad) bone(parent, spec.xyz, spec.r, spec.color);
      var node = new THREE.Group();
      node.position.set(spec.xyz[0], spec.xyz[1], spec.xyz[2]);
      parent.add(node);
      if (useCad && i === 5 && geos[6]) {
        var parts = geos.gripper;
        if (parts && parts.left && parts.right) {
          node.add(new THREE.Mesh(parts.body, cadMaterial(MESH_COLORS[6])));
          jawLCad = new THREE.Group();
          jawRCad = new THREE.Group();
          jawLCad.add(new THREE.Mesh(parts.left, cadMaterial(MESH_COLORS[6])));
          jawRCad.add(new THREE.Mesh(parts.right, cadMaterial(MESH_COLORS[6])));
          if (parts.travel) JAW_TRAVEL = parts.travel;
          node.add(jawLCad);
          node.add(jawRCad);
        } else {
          node.add(new THREE.Mesh(geos[6], cadMaterial(MESH_COLORS[6])));
        }
      } else if (useCad && geos[i + 1] && i !== 5) {
        node.add(new THREE.Mesh(geos[i + 1], cadMaterial(MESH_COLORS[i + 1])));
      } else if (!useCad) {
        hub(node, spec.r, i % 2 ? 0xd7f3ff : 0xc5d0db);
      }
      nodes.push(node);
      parent = node;
    }
    if (!useCad) bone(parent, TOOL, 0.011, 0x5ec8ff);

    var tool = toolNode = new THREE.Group();
    tool.rotation.set(rpy[0],rpy[1],rpy[2],"ZYX");
    tool.position.set(TOOL[0], TOOL[1], TOOL[2]);
    parent.add(tool);
    tool.add(triad(0.07));

    jawL = null;
    jawR = null;
    if (!jawLCad || !jawRCad) {
      var jawMat = new THREE.MeshLambertMaterial({ color: MESH_COLORS[6] });
      var padMat = new THREE.MeshLambertMaterial({ color: 0xa8a8a8 });
      var jawGeo = new THREE.BoxGeometry(0.055, 0.01, 0.018);
      var padGeo = new THREE.BoxGeometry(0.042, 0.004, 0.016);
      jawL = new THREE.Group();
      jawR = new THREE.Group();
      var mL = new THREE.Mesh(jawGeo, jawMat);
      var mR = new THREE.Mesh(jawGeo, jawMat);
      var pL = new THREE.Mesh(padGeo, padMat);
      var pR = new THREE.Mesh(padGeo, padMat);
      pL.position.set(0.004, -0.007, 0);
      pR.position.set(0.004, 0.007, 0);
      jawL.add(mL);
      jawL.add(pL);
      jawR.add(mR);
      jawR.add(pR);
      jawL.position.set(0.04, 0.02, 0);
      jawR.position.set(0.04, -0.02, 0);
      tool.add(jawL);
      tool.add(jawR);
    }

    scene.add(robot);
  }

  function hintText() {
    return (cadOk?"CAD 网格（V1 外形参考）":(renderer?.projected?"简化外形（软件绘制）":"简化外形"))+" · "+modelName+
      (poseKnown?"":" · 姿态未知")+(lastGrip===null?" · 无夹爪角度":"");
  }
  function finiteVector(v,n){
    return Array.isArray(v)&&v.length===n&&v.every(Number.isFinite);
  }
  function setModel(arm) {
    if(arm?.model_sha256 && modelKey===arm.model_sha256 && !arm.model_error)return;
    var chain=arm?.joint_chain;
    var valid=arm?.model_sha256 && !arm.model_error && finiteVector(arm.tool_xyz,3) &&
      finiteVector(arm.tool_rpy,3) && Array.isArray(chain) && chain.length===6 &&
      chain.every(row=>Array.isArray(row) && row.length===2 && finiteVector(row[0],3) &&
        finiteVector(row[1],3) && Math.abs(Math.hypot(...row[1])-1)<1e-5);
    var key=valid?arm.model_sha256:"reference";
    if(modelKey===key)return;
    modelKey=key;
    modelName=valid?(arm.urdf||key.slice(0,10))+" · "+arm.end_frame:"参考坐标，当前模型未确认";
    JOINTS=valid?chain.map(([xyz,axis],i)=>({...REFERENCE[i],xyz,axis})):REFERENCE;
    TOOL=valid?arm.tool_xyz:[0.165,0,0];rpy=valid?arm.tool_rpy:[0,0,0];
    // 更换模型只重置变换，保留视角、场景及各页共用的几何缓冲区。
    JOINTS.forEach((spec,i)=>{
      if(jointAxes[i])jointAxes[i].fromArray(spec.axis).normalize();
      if(nodes[i])nodes[i].position.fromArray(spec.xyz);
      if(bones[i])placeBone(bones[i],spec.xyz);
    });
    if(toolNode){
      toolNode.position.fromArray(TOOL);
      toolNode.rotation.set(rpy[0],rpy[1],rpy[2],"ZYX");
    }
    if(bones[6])placeBone(bones[6],TOOL);
    poseDirty=needsFit=true;
    invalidatePath();
  }

  function onPointerDown(ev) {
    dragging = true;
    lastX = ev.clientX;
    lastY = ev.clientY;
    if (host) host.setPointerCapture(ev.pointerId);
  }
  function onPointerMove(ev) {
    if (!dragging) return;
    var dx = ev.clientX - lastX;
    var dy = ev.clientY - lastY;
    lastX = ev.clientX;
    lastY = ev.clientY;
    az -= dx * 0.008;
    el += dy * 0.008;
    placeCamera();
  }
  function onPointerUp(ev) {
    dragging = false;
    try {
      if (host) host.releasePointerCapture(ev.pointerId);
    } catch (e) {}
  }
  function onWheel(ev) {
    ev.preventDefault();
    dist = Math.max(0.4, Math.min(3.2, dist * (ev.deltaY > 0 ? 1.08 : 0.92)));
    placeCamera();
  }
  function onDblClick(ev) {
    ev.preventDefault();
    fitCamera();
  }

  function resize() {
    if (!active || activeView !== api || document.hidden || !host || !renderer || !camera) return;
    var w = host.clientWidth;
    var h = host.clientHeight;
    if (w < 8 || h < 8) return;
    var dpr = Math.min(window.devicePixelRatio || 1, 1.5);
    if (renderWidth !== w || renderHeight !== h || renderDpr !== dpr) {
      renderer.setPixelRatio(dpr);
      renderer.setSize(w, h, false);
      renderWidth = w; renderHeight = h; renderDpr = dpr;
      invalidate();
    }
    if (camera.aspect !== w / h) {
      camera.aspect = w / h;
      camera.updateProjectionMatrix();
      invalidate();
    }
  }

  function drawable() {
    return active && activeView === api && ready && !document.hidden &&
      host && host.clientWidth > 8 && host.clientHeight > 8;
  }

  function cancelPending() {
    if (raf) cancelAnimationFrame(raf);
    if (timer) clearTimeout(timer);
    raf = 0; timer = 0;
  }

  function schedule() {
    if (inTick || raf || timer || !drawable()) return;
    var wait = FRAME_MS - (performance.now() - lastRender);
    if (wait > 0) {
      timer = setTimeout(function () { timer = 0; schedule(); }, wait);
    } else raf = requestAnimationFrame(tick);
  }

  function invalidate() {
    liveFrame = null;
    dirty = true;
    schedule();
  }

  function applyTheme() {
    if (!scene) return;
    scene.traverse(function (object) { if (object.type === "AxesHelper") colorTriad(object); });
    scene.background.set(themeColor("--view-bg", 0x070b10));
    palette={
      gridMajor:themeColor("--view-grid-major","#334556"),gridMinor:themeColor("--view-grid-minor","#1b2733"),
      axes:[themeColor("--axis-x","#ff8a96"),themeColor("--axis-y","#5dd59c"),themeColor("--axis-z","#70bcff")]
    };
    if (grid) {
      scene.remove(grid);
      grid.geometry.dispose();
      (Array.isArray(grid.material) ? grid.material : [grid.material]).forEach(function (material) { material.dispose(); });
    }
    grid = new THREE.GridHelper(1.4, 14,
      themeColor("--view-grid-major", 0x334556), themeColor("--view-grid-minor", 0x1b2733));
    scene.add(grid);
    if (pathMaterial) pathMaterial.color.set(themeColor("--cyan", 0x5ec8ff));
    invalidate();
  }

  function tick() {
    raf = 0;
    if (!drawable()) return;
    const gl = renderer.projected ? null : renderer.getContext();
    if (gl?.isContextLost()) return;
    const liveCanvas = gl && hostId==="arm3dHost" && !pathFrames.length;
    if (liveCanvas && !poseKnown) {
      renderer.domElement.style.visibility="hidden";
      setOverlay(hintText());
      return;
    }
    if (gl && framePending(gl)) {
      raf = requestAnimationFrame(tick);
      return;
    }
    inTick = true;
    if (pathDirty) updatePath();
    if (poseDirty) { applyJoints(lastQ); poseDirty = false; }
    applyGripVisual();
    if (needsFit) updateCameraFit();
    if (dirty) {
      // 反馈丢失时隐藏姿态，不能把默认零角或上一帧当作当前实测。
      robot.visible=poseKnown;
      if(renderer.projected){
        renderer.render(scene,camera,{...palette,path:pathLine,robot,nodes,joints:JOINTS,
          tip:toolNode,jaws:[jawL,jawR]});
      } else {
        renderer.render(scene, camera);
        if (liveCanvas) liveFrame={joints:lastQ.slice(),grip:lastGrip};
        if (gl.fenceSync) frameFence = gl.fenceSync(gl.SYNC_GPU_COMMANDS_COMPLETE, 0);
      }
      setOverlay(hintText());
      renderer.domElement.style.visibility="visible";
      lastRender = performance.now();
    }
    dirty = false;
    inTick = false;
  }

  function setActive(on) {
    if (!on) {
      active = false;
      if (activeView === api) activeView = null;
      cancelPending();
      return;
    }
    if (activeView && activeView !== api) activeView.setActive(false);
    activeView = api;
    active = true;
    if (!init()) return;
    if (renderer.domElement.parentNode !== host) {
      renderer.domElement.style.visibility="hidden";
      host.appendChild(renderer.domElement);
    }
    resize();
    invalidate();
  }

  function init() {
    if (scene) return true;
    host = $(hostId);
    overlay = $(overlayId);
    if (!host || !active) return false;
    host.title = "拖拽旋转 · 滚轮缩放 · 双击框选";
    if (typeof THREE === "undefined") {
      setOverlay("未加载 Three.js");
      return false;
    }
    try {
      renderer = getRenderer();
    } catch (err) {
      setOverlay("本机无法创建三维视图");
      return false;
    }
    scene = new THREE.Scene();
    scene.background = new THREE.Color(themeColor("--view-bg", 0x070b10));
    camera = new THREE.PerspectiveCamera(46, 1, 0.02, 20);
    jointAxes = JOINTS.map(function (spec) {
      return new THREE.Vector3(spec.axis[0], spec.axis[1], spec.axis[2]).normalize();
    });

    scene.add(new THREE.AmbientLight(0xffffff, 0.42));
    var key = new THREE.DirectionalLight(0xffffff, 0.95);
    key.position.set(0.6, 1.2, 0.8);
    scene.add(key);
    var fill = new THREE.DirectionalLight(0x8ab4c8, 0.4);
    fill.position.set(-0.8, 0.4, -0.5);
    scene.add(fill);
    var rim = new THREE.DirectionalLight(0xffffff, 0.22);
    rim.position.set(0.1, 0.2, -1.0);
    scene.add(rim);

    applyTheme();

    setOverlay(renderer.projected?"准备简化视图…":"加载 CAD 网格…");
    (renderer.projected ? Promise.resolve(null) : loadMeshes()).then(function (geos) {
      buildRobot(geos);
      applyGripVisual();
      ready = true;
      // A view may have been hidden while loading. Do not steal the canvas
      // back or compute its latest pose/path until it is visible again.
      resize();
      invalidate();
    });

    host.addEventListener("pointerdown", onPointerDown);
    host.addEventListener("pointermove", onPointerMove);
    host.addEventListener("pointerup", onPointerUp);
    host.addEventListener("pointerleave", onPointerUp);
    host.addEventListener("wheel", onWheel, { passive: false });
    host.addEventListener("dblclick", onDblClick);
    window.addEventListener("resize", resize);
    if (typeof ResizeObserver !== "undefined") {
      new ResizeObserver(resize).observe(host);
    }
    document.addEventListener("visibilitychange", function () {
      if (document.hidden) cancelPending();
      else if (active) { resize(); invalidate(); }
    });
    return true;
  }

  function setGripRange(lo, hi) {
    var a=lo,b=hi;
    if(!Number.isFinite(a)||!Number.isFinite(b)||b<=a)return;
    if (a === GRIP_LO && b === GRIP_HI) return;
    GRIP_LO = a;
    GRIP_HI = b;
    invalidate();
  }

  function sameAngle(a,b) {
    if (a===null || b===null) return a===b;
    return Math.fround(a)===Math.fround(b);
  }

  function setPose(qDeg,gripDeg) {
    var known=finiteVector(qDeg,6);
    var grip=Number.isFinite(gripDeg)?gripDeg:null;
    var labelChanged=known!==poseKnown || (grip===null)!==(lastGrip===null);
    // 仅判断是否重绘时对齐二进制遥测的精度。有效性单独判断，反馈丢失仍立即遮挡。
    var changed=labelChanged || !sameAngle(lastGrip,grip);
    lastGrip=grip;poseKnown=known;
    if(known)for(var i=0;i<6;i+=1){
      if(!sameAngle(lastQ[i],qDeg[i]))changed=poseDirty=true;
      lastQ[i]=qDeg[i];
    }
    if(ready && labelChanged){
      if (activeView === api && (!known || grip === null)) renderer.domElement.style.visibility="hidden";
      if (!pathDirty) setOverlay(hintText());
    }
    if(!changed)return;
    // 慢帧可能导致反馈过期。丢失时只遮挡，不再排队绘制空场景和同一套网格。
    // 必须等到新的完整姿态，且夹爪有效性和角度也一致，才能重新显示。
    if(liveFrame && activeView===api){
      if(!known)return;
      if(sameAngle(liveFrame.grip,grip) && liveFrame.joints.every((v,i)=>sameAngle(v,qDeg[i])) &&
         !renderer.getContext().isContextLost()){
        renderer.domElement.style.visibility="visible";
        return;
      }
    }
    invalidate();
  }

  function setPath(frames) {
    if (frames === pathFrames) return;
    pathFrames = Array.isArray(frames) && frames.every(f=>finiteVector(f?.pos,6)) ? frames : [];
    invalidatePath();
  }

  function invalidatePath() {
    pathDirty = true;
    // 新模型或路径还在等绘制，旧画面不能继续配合新名称显示。
    if (activeView === api && ready) {
      renderer.domElement.style.visibility = "hidden";
      setOverlay("正在更新三维视图…");
    }
    invalidate();
  }

  function updatePath() {
    pathDirty = false;
    if (pathLine) {
      scene.remove(pathLine);
      pathLine.geometry.dispose();
      pathLine = null;
    }
    needsFit = true;
    if (pathFrames.length < 2) return;
    // 只沿六轴链回推工具原点。不要为每个样本改写显示姿态或刷新整棵 CAD 场景。
    robot.updateMatrix();
    var points = new Float32Array(3 * pathFrames.length);
    var tip = new THREE.Vector3();
    pathFrames.forEach(function (frame, index) {
      tip.copy(toolNode.position);
      for (var i = nodes.length - 1; i >= 0; i--) {
        tip.applyAxisAngle(jointAxes[i], frame.pos[i]).add(nodes[i].position);
      }
      tip.applyMatrix4(robot.matrix).toArray(points, 3 * index);
    });
    var geometry = new THREE.BufferGeometry();
    geometry.setAttribute("position", new THREE.BufferAttribute(points, 3));
    // 只替换坐标，保留该视图的材质和已编译的着色器。
    if (!pathMaterial) pathMaterial = new THREE.LineBasicMaterial({
      color: themeColor("--cyan", 0x5ec8ff), transparent: true, opacity: 0.7
    });
    pathLine = new THREE.Line(geometry, pathMaterial);
    scene.add(pathLine);
  }

  window.addEventListener("station:theme", applyTheme);
  var api = {
    init: init,
    setPose: setPose,
    setModel: setModel,
    setGripRange: setGripRange,
    resize: resize,
    setActive: setActive,
    fitCamera: fitCamera,
    setPath: setPath,
  };
  return api;
  }

  global.Arm3D = createArm3D("arm3dHost", "arm3dOverlay");
  global.Arm3D.create = createArm3D;
  // Navigation activates a view on demand; hidden workspaces allocate no GL resources.
})(window);
