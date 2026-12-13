/* FAFU_station · 重构预览版 · 浏览器端：控制 JSON WebSocket + 实时关节状态
 * 客户 PC 本机直连机械臂。
 */
(() => {
  const PAGES = ["home", "arm/control", "work/waypoints", "work/trajectories", "work/program"];
  const PAGE_ID = {"home":"home", "arm/control":"arm", "work/waypoints":"waypoints", "work/trajectories":"trajectories", "work/program":"program"};
  let shownPage = "";
  let lastWorkPage = "work/program";
  const DEFAULT_PAGE = "arm/control";
  const PAGE_TITLE = {"home":"总览与连接", "arm/control":"手动控制", "work/waypoints":"路点", "work/trajectories":"示教轨迹", "work/program":"程序"};
  const DEFAULT_LIMITS = [
    [-140.688, 148.140],
    [0.0, 180.0],
    [-0.036, 205.0],
    [-124.956, 90.972],
    [-87.228, 72.972],
    [-95.004, 90.540],
  ];
  let limits = DEFAULT_LIMITS.map((p) => p.slice());
  let gripLimits = [8, 75];
  const GRIP_EFFORT_MIN = 50;
  let ws = null;
  let last = null;
  let lastPowerSeq = null;
  let lastPowerFeedbackAt = 0;
  let lastPowerDelay = Infinity;
  let info = null;
  let hz = 0;
  let nCmd = 0;
  let hzT0 = performance.now();
  let rtt = null;
  let pingId = 0;
  let pingAt = 0;
  let lastEchoT0 = null;
  let lastRttNote = 0;
  let rttWs = null;
  let rttWorker = null;
  let rttBlobUrl = "";
  let telemWs = null;
  let pendingTelem = null;
  let snapRaf = 0;
  let lastTelemAt = 0;
  const TELEM_MAGIC = 0x314E5453;
  const TELEM_SIZE = 88;
  let live = false;
  let myCid = "", webProtocol = null;
  const Control = window.StationControl;
  let commandSerial = 0;
  let stopWs = null;
  const issued = new Map();
  const manualOps = new Set(["arm","cart","cart_go","home","grip","teach","path","mode","script"]);
  const benchMotion = new Set(["run","step","resume","pause","stop","traj_record","traj_record_stop",
    "traj_execute","traj_endpoint","traj_endpoint_touch","traj_endpoint_stop","traj_rename","traj_delete"]);
  let ctrlMode = "Position";
  let teachContext = "";
  let spaceMode = "joint";
  let teachSent = false;
  let jointDirty = false;
  let controlTimer = 0;
  let controlRaf = 0;
  let controlHz = 100;
  let lastCtrl = 0;
  let lastDom = 0;
  const CART_KEYS = {
    KeyW: [0.005, 0, 0, 0, 0, 0],
    KeyS: [-0.005, 0, 0, 0, 0, 0],
    KeyA: [0, 0.005, 0, 0, 0, 0],
    KeyD: [0, -0.005, 0, 0, 0, 0],
    KeyQ: [0, 0, 0.005, 0, 0, 0],
    KeyE: [0, 0, -0.005, 0, 0, 0],
    Digit1: [0, 0, 0, 1.7, 0, 0],
    Digit2: [0, 0, 0, -1.7, 0, 0],
    Digit3: [0, 0, 0, 0, 1.7, 0],
    Digit4: [0, 0, 0, 0, -1.7, 0],
    Digit5: [0, 0, 0, 0, 0, 1.7],
    Digit6: [0, 0, 0, 0, 0, -1.7],
  };
  const cartHeld = new Set();
  const CMD_KEYS = {
    KeyH: "home",
    KeyU: "clear",
    Enter: "send",
    NumpadEnter: "send",
    KeyP: "enable",
    KeyL: "disable",
    Space: "grip-toggle",
    KeyF: "follow",
    KeyJ: "joint",
    KeyT: "cartspace",
  };
  const CMD_LABEL = {
    estop: "急停",
    clear: "解除急停",
    home: "复位回零",
    send: "发送位置",
    enable: "使能",
    disable: "去使能",
    "grip-toggle": "夹爪开/合",
    "grip-open": "夹爪打开",
    "grip-close": "夹爪闭合",
    follow: "实时跟随",
    joint: "关节空间",
    cartspace: "笛卡尔空间",
    "cart-move": "笛卡尔遥操作",
    connect: "Connect",
    disconnect: "Disconnect",
  };
  const CART_AXES = [
    { label: "X", unit: "m", min: -0.30, max: 0.75, step: 0.001, digits: 3, def: 0.247 },
    { label: "Y", unit: "m", min: -0.55, max: 0.55, step: 0.001, digits: 3, def: 0.0 },
    { label: "Z", unit: "m", min: -0.20, max: 0.70, step: 0.001, digits: 3, def: 0.169 },
    { label: "R", unit: "°", min: -180, max: 180, step: 0.1, digits: 1, def: 0 },
    { label: "P", unit: "°", min: -180, max: 180, step: 0.1, digits: 1, def: 0 },
    { label: "Y", unit: "°", min: -180, max: 180, step: 0.1, digits: 1, def: 0 },
  ];
  let cartDirty = false;
  let cartPrimed = false;
  const cartFollow = {timer:0, pending:null, dirty:false, lastSent:0, serial:0};
  const CART_HINT = "目标值独立保留，实时位姿显示在 3D 下方。键盘仍用于增量控制。";

  const $ = (id) => document.getElementById(id);

  function syncGripLimit(arm) {
    const limit=Control.gripLimit(arm);
    for(const id of ["gripEffort","gripEffortRange"]){
      const input=$(id);
      input.max=String(limit ?? GRIP_EFFORT_MIN);
      input.title=limit==null?"M7 力矩上限未知":("当前设备允许 "+GRIP_EFFORT_MIN+"–"+limit+" raw");
    }
  }
  function readControl(id, label, min, max, integer=false) {
    try {
      return window.StationNumbers.read($(id), {label, min, max, integer});
    } catch (error) {
      setAck(error.message, false);
      return null;
    }
  }
  function currentGripEffort() {
    const limit=Control.gripLimit(last?.arm);
    if(limit==null){setAck("夹爪力矩上限未知，未发送",false);return null;}
    return readControl("gripEffort", "夹爪力矩上限", GRIP_EFFORT_MIN, limit, true);
  }
  function paintGripEffortNm() {
    const raw = $("gripEffort").valueAsNumber;
    const factor = last?.arm?.gripper_nm_per_raw;
    $("gripEffortUnit").textContent = factor && Number.isFinite(raw) ? "raw ≈ " + (raw * factor).toFixed(2) + " Nm" : "raw";
  }
  function sendGripEffort() {
    paintGripEffortNm();
    const effort = currentGripEffort();
    if (effort!=null && deviceState().gripReady) send({t:"grip", effort});
  }

  // 只用于空格键的下一次切换。实测角、动作结果和三维显示均不读取本地意图。
  let gripOpenCmd = null;
  let pendingGripAngle = null;
  let gripToggleAt = 0;
  const GRIP_CMD_HOLD_MS = 800;

  function clearGripToggle() {
    // 旧开合方向不能跨越反馈中断。调角回执可能仍在途，不能据此重新允许空格切换。
    gripOpenCmd=null;
    gripToggleAt=0;
  }

  function updateGripIntent(state) {
    const arm=last?.arm, action=arm?.gripper_action;
    if (!state.manual || !state.gripReady || arm?.grav_active) {
      clearGripToggle();
      return;
    }
    // 上一动作的端点可能仍在显示。只接受本窗口请求对应的服务端编号、类型与角度。
    if (pendingGripAngle) {
      if (!Number.isSafeInteger(pendingGripAngle.id) || action?.id!==pendingGripAngle.id ||
          action.kind!=="angle" || action.target_deg!==pendingGripAngle.target) return;
      if (action.status==="confirmed" && action.result==="at_angle" &&
          Number.isFinite(action.actual_deg)) pendingGripAngle=null;
    }
    if (["failed","cancelled","unknown"].includes(action?.status)) {
      clearGripToggle();
      return;
    }
    if (gripOpenCmd!=null && arm.gripper_open===gripOpenCmd) gripOpenCmd=null;
  }

  function gripperIsOpen() {
    const measured = last?.arm?.gripper_open;
    if (typeof measured !== "boolean" && !Number.isFinite(last?.arm?.gripper_deg)) return null;
    if (gripOpenCmd != null && gripOpenCmd !== measured &&
        performance.now() - gripToggleAt < GRIP_CMD_HOLD_MS) return gripOpenCmd;
    gripOpenCmd = null;
    return typeof measured==="boolean" ? measured : null;
  }

  function sendGripOpen(open) {
    const state = deviceState();
    if (!state.manual || !state.gripReady || $(open ? "btnGripOpen" : "btnGripClose").disabled) return;
    const effort=currentGripEffort();
    if (effort==null || !send({t:"grip", open, effort})) return;
    pendingGripAngle=null;
    gripOpenCmd=open;
    gripToggleAt=performance.now();
    pulseBtn(open ? $("btnGripOpen") : $("btnGripClose"));
    flashHot("grip-toggle", open ? "请求打开" : "请求闭合");
    setAck("夹爪请求已发出，等待设备反馈", true, {tone:"info"});
  }

  function toggleGripper() {
    const state=deviceState();
    if (!state.manual || !state.gripReady) {
      clearGripToggle();
      setAck("夹爪未就绪，未发送开合指令", false);
      return;
    }
    if (pendingGripAngle) {
      setAck("上次调角尚未确认，请等待回读或明确选择打开、闭合", false);
      return;
    }
    const open=gripperIsOpen();
    if (open==null) {
      setAck("夹爪未确认处于开合端点，请明确选择打开或闭合", false);
      return;
    }
    sendGripOpen(!open);
  }

  function setWorkMenu(open, restoreFocus = false) {
    $("workNavMenu").hidden = !open;
    $("workNavSelect").setAttribute("aria-expanded", String(open));
    if (restoreFocus) $("workNavSelect").focus();
  }
  function currentPage() {
    const raw = (location.hash || "#/" + DEFAULT_PAGE).replace(/^#\/?/, "").split("?")[0];
    if (raw === "arm/connection") return "home";
    return raw === "arm" ? "arm/control" : (PAGES.indexOf(raw) >= 0 ? raw : DEFAULT_PAGE);
  }
  function ensureDefaultHash() {
    const raw = (location.hash || "").replace(/^#\/?/, "").split("?")[0];
    if (raw === "arm/connection") { location.hash = "#/home"; return true; }
    if (!raw || raw === "arm" || PAGES.indexOf(raw) < 0) {
      location.hash = "#/" + DEFAULT_PAGE;
      return true;
    }
    return false;
  }
  function releaseManual(park = true) {
    const had = cartHeld.size || teachSent || cartFollow.pending || cartFollow.dirty || $("armFollow")?.checked;
    cancelCartFollow();
    cartHeld.clear();
    if ($("simTeachEnabled")) $("simTeachEnabled").checked = false;
    if (teachSent) jointDirty = false;
    teachSent = false;
    if ($("armFollow")) $("armFollow").checked = false;
    $("armFollow")?.closest(".follow-row")?.classList.remove("is-on");
    if (park && had && canReleaseManual()) send({t:"park"});
  }
  function showPage() {
    if (ensureDefaultHash()) return;
    const page = currentPage();
    if (page !== shownPage && $("simTeachEnabled")) $("simTeachEnabled").checked = false;
    if (shownPage === "arm/control" && page !== shownPage) releaseManual();
    shownPage = page;
    setWorkMenu(false);
    const group = page.split("/")[0];
    document.querySelectorAll(".page").forEach(el => el.classList.toggle("on", el.id === "page-" + PAGE_ID[page]));
    document.querySelectorAll("#navTabs > a").forEach(a => a.classList.toggle("on", a.dataset.group === group));
    $("workNav").classList.toggle("on", group === "work");
    if (group === "work") lastWorkPage = page;
    $("workNavSelect").value = lastWorkPage;
    $("workNavLabel").textContent = PAGE_TITLE[lastWorkPage];
    $("workNavEntry").href = "#/" + lastWorkPage;
    $("workNavEntry").title = "打开" + PAGE_TITLE[lastWorkPage];
    document.querySelectorAll("#workNavMenu a").forEach(a => {
      if (a.dataset.workPage === page) a.setAttribute("aria-current", "page");
      else a.removeAttribute("aria-current");
    });
    document.title = "FAFU_station · 重构预览版 · " + PAGE_TITLE[page];
    syncStage();
    window.dispatchEvent(new CustomEvent("station:page", {detail:page}));
  }

  function syncStage() {
    const twin = $("panel-twin");
    const stage = $("panel-stage");
    const twinOn = !!(twin && !twin.classList.contains("off"));
    if (stage) stage.classList.toggle("off", !twinOn);
    if (window.Arm3D) {
      Arm3D.setActive(twinOn && currentPage() === "arm/control");
    }
  }

  function typing() {
    if (!$("workNavMenu").hidden) return true;
    const el = document.activeElement;
    if (!el) return false;
    if (el.closest("#workNav, #commandNotice, #hotkeyBar, #btnTheme")) return true;
    if (el.isContentEditable) return true;
    const tag = (el.tagName || "").toLowerCase();
    if (tag === "textarea" || tag === "select") return true;
    if (tag !== "input") return false;
    const typ = (el.type || "text").toLowerCase();
    return typ !== "range" && typ !== "checkbox" && typ !== "button" && typ !== "radio";
  }
  function noteHz() {
    nCmd += 1;
    flushHz();
  }
  function flushHz() {
    const now = performance.now();
    if (now - hzT0 < 1000) return;
    hz = nCmd;
    nCmd = 0;
    hzT0 = now;
    if ($("hzTxt")) $("hzTxt").textContent = hz + " Hz";
  }
  function teleopHot() {
    if (cartHeld.size) return true;
    return spaceMode === "joint" && !!$("armFollow")?.checked;
  }
  const stopDelivery = window.CmdQueue.createStopDelivery(()=>[stopWs,ws]);
  const manualPaths=Control.manualReceipts();
  const NOTICE_OPS = new Set([
    "arm", "cart_go", "home", "power", "link", "arm_src", "clear", "path",
    "replay", "rec_start", "rec_stop", "rec_delete", "rec_rename", "script",
    "grip", "mode", "grav_urdf",
  ]);

  function reportRejected(obj, reason) {
    const op = obj && obj.t;
    if (!op) return;
    // 失败后清除待发送目标，重连不会重新发出。
    if (op === "arm") jointDirty = false;
    if (op === "cart_go") cartDirty = false;
    if (pendingCmd[op]) {
      endCmd(op, false, reason);
      return;
    }
    if (NOTICE_OPS.has(op)) setAck(reason, false);
  }

  function withSession(obj) {
    const msg = {...obj, control_protocol:Control.protocol, session:last?.connection?.session};
    if (!["touch","park","e"].includes(obj.t) && !obj.request_id) {
      msg.request_id="ui-"+(++commandSerial);
      issued.set(obj.t,msg.request_id);
      if (pendingCmd[obj.t]) pendingCmd[obj.t].request_id=msg.request_id;
    }
    return msg;
  }
  function canReleaseManual() {
    const c=last?.connection;
    return ws?.readyState===1 && myCid && c?.session && (!c.owner || c.owner===myCid);
  }
  function ensureAllowed(obj) {
    if (obj.t==="e") return;
    // 反馈过期只阻止动作准入。松手沿原命令连接发出，仍由服务端核对会话和所有者。
    if ((obj.t==="park" || (obj.t==="workbench" && obj.action==="traj_endpoint_stop"))
        && canReleaseManual()) return;
    const state = deviceState();
    if (obj.t==="workbench" && !benchMotion.has(obj.action)) return;
    if (!state.fresh) throw new Error("请等待最新连接状态");
    if (!state.compatible) throw new Error("控制协议不匹配，请重启站控并刷新页面");
    if (!state.control) throw new Error("其他窗口持有控制权，本窗口仅可观察或请求急停");
    if (obj.t==="release" || obj.t==="touch" || obj.t==="park") return;
    if (obj.t==="link" && modelSelectionPending()) throw new Error("请等待模型选择回读完成");
    if (obj.t==="clear") {
      if (!state.estop || state.stopPending) throw new Error("请等待急停状态确认");
      return;
    }
    if (state.locked) throw new Error("已请求急停，普通运动已禁止");
    if (obj.t==="arm" && obj.stream && (state.jointPathActive || manualPaths.pending()))
      throw new Error("关节路径尚未确认完成，暂不能跟随");
    if (manualOps.has(obj.t) && !state.manual)
      throw new Error("请确认控制权、使能、各轴反馈和当前作业状态");
    if (obj.t==="grip" && !state.gripReady) throw new Error("夹爪 M7 未就绪");
    if (obj.t==="workbench" && ["run","step","resume","traj_record","traj_execute","traj_endpoint","traj_endpoint_touch"].includes(obj.action)
        && !state.canMove) {
      const reason=state.stopping?"前一动作停止结果待确认":!state.knownAxes?
        "六轴反馈无效或已过期（状态延迟 "+Math.ceil(state.hudAge)+" ms）":
        !state.enabled?"使能未确认":state.readOnly?"当前连接为只读":last?.arm?.writer_error || "请检查设备状态";
      throw new Error("运动未获授权，"+reason);
    }
  }
  function sendImmediate(obj) {
    if (!ws || ws.readyState!==1) throw new Error("站控连接尚未就绪，请稍后重试");
    ensureAllowed(obj);
    if (["home","cart","cart_go","arm"].includes(obj.t) && obj.speed==null) {
      obj.speed=window.StationNumbers.read($("armSpeed"), {label:"运动速度",min:5,max:80});
    }
    const message=withSession(obj);
    ws.send(JSON.stringify(message));
    manualPaths.sent(message);
    if (manualPaths.pending()) paintFollowControl(deviceState(),["Gravity","Gra+Fri"].includes(ctrlMode) || last?.arm?.grav_active);
  }
  function send(obj) {
    if(obj?.t==="e")return stopDelivery.send(last?.connection?.session);
    if (obj && (obj.t === "arm" || obj.t === "cart" || obj.t === "teach" || obj.t === "cart_go")) {
      obj.t0 = performance.now();
    }
    try {
      sendImmediate(obj);
      return true;
    } catch (error) {
      reportRejected(obj, error.message);
      return false;
    }
  }

  function noteRtt(ms) {
    if (!Number.isFinite(ms) || ms < 0 || ms > 250) return;
    rtt = ms;
    if ($("rttTxt")) $("rttTxt").textContent = Number(ms).toFixed(1) + " ms";
    const now = performance.now();
    if (now - lastRttNote < 200) return;
    lastRttNote = now;
    if (ws && ws.readyState === 1) ws.send(JSON.stringify({ t: "rtt", ms: ms }));
  }
  function applyEchoRtt(t0) {
    const stamp = Number(t0);
    if (!Number.isFinite(stamp) || stamp === lastEchoT0) return;
    const ms = performance.now() - stamp;
    if (ms < 0 || ms > 100) return;
    lastEchoT0 = stamp;
    noteRtt(ms);
  }
  function onPong(msg) {
    if (msg && msg.id != null && Number(msg.id) !== pingId) return;
    noteRtt(performance.now() - pingAt);
  }
  function sendPing() {
    if (!live || rttWorker) return;
    pingId += 1;
    pingAt = performance.now();
    const payload = JSON.stringify({ t: "ping", id: pingId, t_us: Math.floor(pingAt * 1000) });
    if (rttWs && rttWs.readyState === 1) {
      rttWs.send(payload);
      return;
    }
    if (ws && ws.readyState === 1) ws.send(payload);
  }
  function sendTouch() {
    if (!live || deviceState().role!=="owner") return;
    send({ t: "touch" });
  }
  function telemFresh() {
    return lastTelemAt && (performance.now() - lastTelemAt) < 220;
  }
  function deviceState() {
    const connected = ws?.readyState===1 && !!myCid;
    const hudAge=lastPowerDelay+performance.now()-lastPowerFeedbackAt;
    const fresh = !!(connected && telemWs?.readyState===1 && lastPowerFeedbackAt && hudAge<1000);
    const readOnly = last?.connection?.kind==="serial" &&
      (last.permissions?.serial!==true || last.permissions?.motion!==true);
    return Control.describe(last, myCid, {connected, fresh, stopPending:stopDelivery.pending(), readOnly, hudAge, webProtocol});
  }
  function clearLocalControl() {
    releaseManual(false);
    clearGripToggle();
    jointDirty=cartDirty=cartPrimed=false;
    pendingTelem=null;
    lastTelemAt=0;
    for (const op of Object.keys(pendingCmd)) endCmd(op,false,"");
    issued.clear();
    manualPaths.reset();
    if ($("simTeachEnabled")) $("simTeachEnabled").checked=false;
    window.dispatchEvent(new CustomEvent("station:reset"));
  }
  function setLink(ok, extra) {
    const cls="dot "+(ok?"on":"off"),text=(ok?"已连接":"未连接")+(extra?" · "+extra:"");
    if ($("dotLink").className!==cls) $("dotLink").className=cls;
    if ($("linkTxt").textContent!==text) $("linkTxt").textContent=text;
  }
  function paintGlobalStatus() {
    const s=deviceState(),a=last?.arm || {};
    // These indicators must update even when teleoperation skips the heavy DOM render.
    if (!s.manual) releaseManual(!s.locked && !s.busy);
    const lease = $("btnReleaseControl");
    lease.dataset.role=s.role;
    lease.disabled=s.role!=="owner" || s.busy || !!a.recording || !!a.grav_active || s.stopping;
    lease.textContent=s.role==="owner" && !lease.disabled?"释放控制权":s.roleText;
    lease.title=s.role==="owner"?"先结束作业、录制或力矩模式，再释放给其他窗口":"首个有效控制操作申请控制权";
    setLink(s.online);
    const switching=["connecting","disconnecting"].includes(s.phase);
    const label=!s.fresh?"设备状态未知":switching?(s.phase==="connecting"?"正在连接设备":"正在断开设备"):
      !s.online?"无活动设备":s.kind==="simulation"?"本机仿真":s.port?"串口 · "+s.port:"串口机械臂";
    if ($("mockTxt").textContent!==label) $("mockTxt").textContent=label;
    $("mockDot").className="dot "+(!s.fresh || switching?"warn":!s.online?"":s.kind==="simulation"?"warn":"on");
    const readonly=s.readOnly;
    const banner=!s.fresh?(s.connected?"设备状态未更新 · 暂停控制，等待最新反馈。":"站控通信已断开 · 正在重新连接。"):
      !s.compatible?"网页和运动服务控制协议不匹配。请核对版本，重启站控并刷新页面。":
      switching?"设备正在切换连接，请等待完成。":!s.online?"设备未连接 · 在「总览与连接」选择串口机械臂或本机仿真。":
      s.role==="observer"?"其他窗口持有控制权。本窗口可以查看状态或请求软件急停。":
      a.writer_error || a.interruption?.status==="unknown" ? a.writer_error || "停止未确认，请核查设备。":
      s.kind==="simulation"?"本机仿真 · 当前操作仅作用于模拟机械臂。":readonly?"串口已连接 · 当前为只读连接，不接受使能与运动。":"";
    $("collectBanner").classList.toggle("on",!!banner);
    if ($("collectBanner").textContent!==banner) $("collectBanner").textContent=banner;
    paintSafety(last);
  }
  function setAck(text, ok, options = {}) {
    if (text) window.StationToast?.show(text, {tone:ok ? "success" : "error", ...options});
    const cls = "hint " + (ok ? "tone-ok" : "tone-bad");
    ["armAck"].forEach((id) => {
      const el = $(id);
      if (!el) return;
      el.textContent = text || "";
      el.className = cls;
    });
  }
  let shownError = "";
  function paintCmdErr(d,a) {
    const err=a?.writer_error || a?.rec_error || d?.cmd_err || "";
    if (err && pendingCmd.power && a?.writer_error) endCmd("power",false,err);
    if (err && err!==shownError) setAck(err,false);
    shownError=err;
  }

  const pendingCmd = Object.create(null);
  const pulseTimers = new WeakMap();

  function pendingMs(op) {
    if (op === "power" || op === "link" || op === "arm_src" || op === "clear") return 25000;
    if (op === "home" || op === "path" || op === "replay") return 20000;
    return 8000;
  }
  function pulseBtn(el) {
    if (!el) return;
    el.classList.add("flash-press");
    const prev = pulseTimers.get(el);
    if (prev) clearTimeout(prev);
    pulseTimers.set(el, setTimeout(() => {
      el.classList.remove("flash-press");
    }, 280));
  }
  function setBtnOn(id, on) {
    const el = $(id);
    if (!el) return;
    el.classList.toggle("is-on", !!on);
    el.classList.toggle("active", !!on);
    el.setAttribute("aria-pressed", on ? "true" : "false");
  }
  function setBusy(el, on, busyText) {
    if (!el) return;
    el.classList.toggle("busy", !!on);
    el.setAttribute("aria-busy", on ? "true" : "false");
    const idle = el.getAttribute("data-idle");
    if (on && busyText) el.textContent = busyText;
    else if (!on && idle) el.textContent = idle;
  }
  function beginCmd(op, spec) {
    if (pendingCmd[op]) {
      setAck("上一条指令还在等待应答", false);
      return false;
    }
    const id = spec.id;
    const pair = spec.pair || [id];
    pair.forEach((bid) => {
      const el = $(bid);
      if (!el) return;
      pulseBtn(el);
      const mine = bid === id;
      el.classList.toggle("is-on", mine);
      el.classList.toggle("active", mine);
      el.setAttribute("aria-pressed", mine ? "true" : "false");
      if (!mine) el.disabled = true;
    });
    setBusy($(id), true, spec.busy);
    pendingCmd[op] = { id: id, pair: pair, want: spec.want, pick: spec.pick, t0: performance.now() };
    if (spec.hot) flashHot(spec.hot, spec.ack);
    if (spec.ack) setAck(spec.ack, spec.okTone !== false, {tone:"info", pending:true, force:true});
    return true;
  }
  function endCmd(op, ok, text) {
    const p = pendingCmd[op];
    if (p) {
      delete pendingCmd[op];
      (p.pair || [p.id]).forEach((bid) => {
        const el = $(bid);
        if (!el) return;
        el.disabled = false;
        setBusy(el, false);
      });
    }
    // 命令返回、超时或被撤销时均重新核对持久化选择，旧目录不能代替回读。
    if (op==="grav_urdf" && p) loadUrdfList(true);
    if (!text) return;
    if (p || !ok) setAck(text, ok);
  }
  function sweepPending() {
    const now = performance.now();
    Object.keys(pendingCmd).forEach((op) => {
      const p = pendingCmd[op];
      if (p && now - p.t0 > pendingMs(op)) {
        issued.delete(op);
        endCmd(op, false, "应答超时，执行结果未知，请先核查设备状态");
      }
    });
  }
  function ackText(op, ok, error, want) {
    if (!ok) return error || "操作未获受理";
    if (op==="power") return want?"六轴位置模式已确认":"各轴 STOP 模式已回读";
    return ({link:"连接请求已受理", home:"已受理回零请求", arm:"已受理关节目标",
      cart_go:"已受理笛卡尔目标", path:"已受理路径", rec_start:"录制已开始",
      rec_stop:"录制结束请求已受理", rec_delete:"轨迹已删除", rec_rename:"轨迹已重命名",
      replay:"回放进入预检", grip:"夹爪请求已受理", clear:"已解除急停，请重新使能",
      mode:"控制模式请求已受理，当前模式见回读", grav_urdf:deviceState().online?"重力模型已更新，当前模型见回读":"已保存模型选择，下次连接生效",
      script:"映射请求已受理", release:"控制权已释放"})[op] || "操作已受理";
  }
  function paintPowerButton() {
    const s=deviceState(), a=last?.arm || {}, button=$("btnPowerToggle");
    const pending=pendingCmd.power;
    const motorEnabled=s.motorEnabled;
    const canDisable=s.enabled || (s.online && motorEnabled && !!a.writer_error && !last?.connection?.enable_required);
    const state=!s.knownAxes?"unknown":motorEnabled?"on":"off";
    $("powerStatus").dataset.state=state;
    $("powerStatusText").textContent=s.powerText;
    $("powerStatus").title=s.enabled?"本会话已确认使能":"请查看各轴模式和控制权限";
    button.dataset.powerState=pending?"pending":!s.knownAxes?"unknown":canDisable?"on":"off";
    button.dataset.idle=canDisable?"去使能":motorEnabled?"确认使能":"使能";
    const blocked=!s.online?"等待设备连接与反馈":!s.control?"其他窗口持有控制权":s.readOnly?"当前为只读连接":
      s.locked?"请先确认急停状态":s.busy || a.recording?"请先结束作业或录制":
      !canDisable && (s.stopping || !s.knownAxes)?"请核查停止状态和六轴反馈":"";
    button.disabled=!!(pending || blocked);
    button.textContent=pending?(pending.want?"确认使能中…":"确认 STOP 中…"):button.dataset.idle;
    button.setAttribute("data-hot",canDisable?"disable":"enable");
    setBtnOn("btnPowerToggle",canDisable);
    button.title=blocked || (canDisable?"请求各轴切入 STOP，操作前请核查现场负载":"按当前实测姿态请求使能");
  }
  function paintCmdButtons(a, estop) {
    sweepPending();
    const s=deviceState(), p=pendingCmd.power;
    if (p?.accepted && s.online && (p.want ? s.enabled : Control.modeConfirmed(a,0,true,s.hudAge))) {
      endCmd("power", true, ackText("power", true, "", p.want));
    }
    paintPowerButton();
    setBtnOn("btnGripOpen", s.gripReady && a.gripper_open===true);
    setBtnOn("btnGripClose", s.gripReady && a.gripper_open===false);
    const feedback=$("gripFeedback");
    const text=s.online ? Control.gripText(a,s.gripAngleFresh,s.gripFresh) : "等待夹爪反馈";
    if (feedback.textContent!==text) feedback.textContent=text;
    feedback.classList.toggle("tone-warn", !s.gripReady || !!a.gripper_action?.reason);
    if ($("btnEstop")) $("btnEstop").classList.toggle("is-on", s.locked);
    $("btnClear").disabled=!!pendingCmd.clear || s.stopPending || !s.estop || !s.control ||
      (s.online && !s.readOnly && !s.brakes);
    $("btnClear").title=s.estop && !s.brakes?"制动结果待核查":"解除后需要重新使能";
    const follow=$("armFollow");
    follow?.closest(".follow-row")?.classList.toggle("is-on", !!follow.checked);
  }

  let hotFlashTimer = 0;
  function flashHot(id, text) {
    document.querySelectorAll("[data-hot]").forEach((el) => {
      el.classList.toggle("hot", el.getAttribute("data-hot") === id);
    });
    const flash = $("hotkeyFlash");
    if (flash) {
      flash.hidden = false;
      flash.textContent = text || CMD_LABEL[id] || id;
      flash.classList.add("on");
    }
    clearTimeout(hotFlashTimer);
    hotFlashTimer = setTimeout(() => {
      document.querySelectorAll("[data-hot].hot").forEach((el) => el.classList.remove("hot"));
      if (flash) { flash.classList.remove("on"); flash.hidden = true; flash.textContent = ""; }
    }, 1400);
  }

  function layoutHotkeyPop() {
    const pop = $("hotkeyPop"), bar = $("hotkeyBar");
    if (!pop || pop.hidden || !bar) return;
    const anchor = bar.getBoundingClientRect();
    const width = pop.getBoundingClientRect().width;
    const left = Math.max(12, Math.min(anchor.right - width, document.documentElement.clientWidth - width - 12));
    const top = document.querySelector(".top").getBoundingClientRect().bottom + 8;
    pop.style.left = (left - anchor.left) + "px";
    pop.style.top = (top - anchor.top) + "px";
    pop.style.maxHeight = Math.max(0, innerHeight - top - 12) + "px";
  }

  function setHotkeyPop(open) {
    const pop = $("hotkeyPop");
    const btn = $("btnHotkeys");
    if (!pop || !btn) return;
    pop.hidden = !open;
    btn.classList.toggle("open", open);
    btn.setAttribute("aria-expanded", open ? "true" : "false");
    if (open) layoutHotkeyPop();
  }

  function buildJoints() {
    const box = $("jointList");
    box.innerHTML = "";
    for (let i = 0; i < 6; i++) {
      const [lo, hi] = limits[i] || DEFAULT_LIMITS[i];
      const row = document.createElement("div");
      row.className = "joint";
      row.innerHTML =
        "<label>J" + (i + 1) + "</label>" +
        "<input type='range' min='" + lo + "' max='" + hi + "' step='0.1' value='0' data-j='" + i + "'/>" +
        "<input type='number' step='0.1' value='0' data-jn='" + i + "'/>";
      box.appendChild(row);
    }
    box.oninput = (ev) => {
      const el = ev.target;
      if (el.dataset.j != null) {
        const i = Number(el.dataset.j);
        box.querySelector("[data-jn='" + i + "']").value = Number(el.value).toFixed(1);
      }
      if (el.dataset.jn != null) {
        const i = Number(el.dataset.jn);
        const range = box.querySelector("[data-j='" + i + "']");
        range.value = el.value;
      }
      maybeFollow();
    };
  }
  function readJoints() {
    try {
      return limits.map(([min,max],i) => window.StationNumbers.read($("jointList").querySelector("[data-jn='"+i+"']"),{label:"J"+(i+1)+" 目标角度",min,max}));
    } catch (_) {return null;}
  }
  function applyLimits(arm) {
    if (!arm) return;
    if (Array.isArray(arm.limits) && arm.limits.length >= 6) {
      const next = arm.limits.slice(0, 6).map((p) => [Number(p[0]), Number(p[1])]);
      const changed = JSON.stringify(next) !== JSON.stringify(limits);
      limits = next;
      if (changed) buildJoints();
    }
    if (Array.isArray(arm.gripper_limits) && arm.gripper_limits.length === 2) {
      gripLimits = [Number(arm.gripper_limits[0]), Number(arm.gripper_limits[1])];
      const range = $("gripRange");
      const num = $("gripDeg");
      if (range) {
        range.min = gripLimits[0];
        range.max = gripLimits[1];
      }
      if (num) {
        num.min = gripLimits[0];
        num.max = gripLimits[1];
      }
      if (window.Arm3D && Arm3D.setGripRange) Arm3D.setGripRange(gripLimits[0], gripLimits[1]);
    }
  }
  function writeJointInputs(q) {
    (q || []).forEach((val, i) => {
      const r = $("jointList") && $("jointList").querySelector("[data-j='" + i + "']");
      const n = $("jointList") && $("jointList").querySelector("[data-jn='" + i + "']");
      if (!r || !n) return;
      r.value = val;
      n.value = Number(val).toFixed(1);
    });
  }
  function syncJointsFromSnap(arm) {
    if (!deviceState().positionsFresh || !Control.measured(arm)) return;
    if (document.activeElement && $("jointList") && $("jointList").contains(document.activeElement)) return;
    if ($("armFollow") && $("armFollow").checked) return;
    if (jointDirty) {
      if (arm.moving) return;
      const q = readJoints();
      if (!q) return;
      const near = q.length === 6 &&
        q.every((v, i) => Math.abs(Number(v) - Number(arm.feedback_deg[i])) < 0.8);
      if (!near) return;
      jointDirty = false;
    }
    writeJointInputs(arm.feedback_deg);
  }
  function jointsPrimed() {
    return !!Control.measured(last?.arm) && deviceState().manual;
  }
  function wantJointStream() {
    if (currentPage() !== "arm/control") return false;
    if (spaceMode !== "joint") return false;
    if (ctrlMode !== "Position" && ctrlMode !== "Impedance") return false;
    if (!jointsPrimed() || deviceState().jointPathActive || manualPaths.pending()) return false;
    return !!( $("armFollow") && $("armFollow").checked );
  }
  function stopFollowStream(park = true) {
    cancelCartFollow();
    if ($("armFollow")) $("armFollow").checked = false;
    $("armFollow")?.closest(".follow-row")?.classList.remove("is-on");
    const box = $("jointList");
    const el = document.activeElement;
    if (box && el && box.contains(el) && typeof el.blur === "function") el.blur();
    if (park && canReleaseManual()) send({t:"park"});
  }
  function maybeFollow() {
    if (ctrlMode === "Gravity" || ctrlMode === "Gra+Fri") {
      // 仿真拖动只响应这一次输入。焦点、回读和控制定时器不能重发旧姿态。
      if (!simulatedTeachEnabled() || document.hidden || currentPage() !== "arm/control" ||
          spaceMode !== "joint" || cartHeld.size || !jointsPrimed()) return;
      jointDirty = true;
      const q = readJoints();
      if (q && send({ t: "teach", q })) {
        teachSent = true;
        noteHz();
      }
      return;
    }
    // 未开跟随时只改草稿。失焦或反馈失效不能以此为由中断之前的运动。
    if (!$("armFollow")?.checked) {
      jointDirty = true;
      return;
    }
    sendFollowNow();
  }
  function sendFollowNow() {
    if (cartHeld.size || document.hidden || !wantJointStream()) return;
    const q = readJoints();
    if (!q) {
      stopFollowStream();
      return;
    }
    if (send({ t:"arm", q, stream:true })) noteHz();
  }
  function controlTick(dtSec) {
    if (currentPage() !== "arm/control" || !deviceState().manual || document.hidden) return;
    if (!live || !ws || ws.readyState !== 1) return;
    const now = performance.now();
    const minDt = (1000 / controlHz) * 0.55;
    if (now - lastCtrl < minDt) return;
    const dt = Math.min(0.05, lastCtrl ? (now - lastCtrl) / 1000 : (dtSec || 1 / controlHz));
    lastCtrl = now;
    if (cartHeld.size) {
      cartPulse(dt);
      return;
    }
    sendFollowNow();
  }
  function startControlLoop(hz) {
    controlHz = Math.max(20, Math.min(200, Number(hz) || 100));
    if (controlTimer) clearInterval(controlTimer);
    if (controlRaf) cancelAnimationFrame(controlRaf);
    lastCtrl = 0;
    const tick = () => controlTick();
    controlTimer = setInterval(tick, 1000 / controlHz);
    function raf(now) {
      controlRaf = requestAnimationFrame(raf);
      if (!lastCtrl || now - lastCtrl >= (1000 / controlHz) - 2) tick();
    }
    controlRaf = requestAnimationFrame(raf);
  }
  function fmtCart(v, digits, unit) {
    if (v == null || v === "" || !Number.isFinite(Number(v))) return "—";
    return Number(v).toFixed(digits) + unit;
  }
  function paintCartPose(a) {
    const xyz = (a && a.ee_m) || [];
    const rpy = (a && a.ee_rpy_deg) || [];
    const online=deviceState().positionsFresh && !!Control.measured(a) && xyz.length===3 && rpy.length===3;
    const values=[xyz[0],xyz[1],xyz[2],rpy[0],rpy[1],rpy[2]];
    ["tcpX","tcpY","tcpZ","tcpR","tcpP","tcpYaw"].forEach((id,i)=>{
      const element=$(id);if(!element)return;
      const text=online?fmtCart(values[i],i<3?3:1,""):"—";
      if(element.textContent!==text)element.textContent=text;
    });
    if($("tcpReadoutState"))$("tcpReadoutState").textContent=online?"实时位姿":"等待反馈";
    if (online) syncCartFromSnap(a);
  }
  function clipCartAxis(i, raw) {
    const ax = CART_AXES[i];
    const v = Number(raw);
    if (!Number.isFinite(v)) return ax.def;
    return Math.max(ax.min, Math.min(ax.max, v));
  }
  function writeCartInputs(xyz, rpy) {
    const box = $("cartList");
    if (!box) return;
    const vals = [
      xyz && xyz[0] != null ? Number(xyz[0]) : CART_AXES[0].def,
      xyz && xyz[1] != null ? Number(xyz[1]) : CART_AXES[1].def,
      xyz && xyz[2] != null ? Number(xyz[2]) : CART_AXES[2].def,
      rpy && rpy[0] != null ? Number(rpy[0]) : CART_AXES[3].def,
      rpy && rpy[1] != null ? Number(rpy[1]) : CART_AXES[4].def,
      rpy && rpy[2] != null ? Number(rpy[2]) : CART_AXES[5].def,
    ];
    vals.forEach((val, i) => {
      const ax = CART_AXES[i];
      const clipped = clipCartAxis(i, val);
      const r = box.querySelector("[data-c='" + i + "']");
      const n = box.querySelector("[data-cn='" + i + "']");
      if (!r || !n) return;
      r.value = clipped;
      n.value = Number(clipped).toFixed(ax.digits);
      window.StationNumbers.clear(n);
    });
  }
  function syncCartFromSnap(arm) {
    if (cartPrimed || cartDirty || !arm?.online || arm.ee_m?.length!==3 || arm.ee_rpy_deg?.length!==3) return;
    writeCartInputs(arm.ee_m, arm.ee_rpy_deg);
    cartPrimed=true;
  }
  function readCart() {
    const box = $("cartList");
    const xyz = [];
    const rpy = [];
    try {for (let i = 0; i < 6; i++) {
      const n = box && box.querySelector("[data-cn='" + i + "']");
      const ax=CART_AXES[i];
      const v = window.StationNumbers.read(n,{label:ax.label+" 目标"+(i<3?"位置":"姿态"),min:ax.min,max:ax.max});
      if (i < 3) xyz.push(v);
      else rpy.push(v);
    }}catch(_){return null;}
    return { xyz: xyz, rpy: rpy };
  }
  function settledForInput(arm) {
    return arm?.moving===false && !manualPaths.pending() && !deviceState().jointPathActive &&
      !($("armFollow")?.checked && arm.motion_target);
  }
  function cartNearMeasured(arm, xyz, rpy) {
    const m = (arm && arm.ee_m) || [];
    const r = (arm && arm.ee_rpy_deg) || [];
    if(!Control.measured(arm) || m.length!==3 || r.length!==3 || ![...m,...r].every(Number.isFinite))return false;
    for (let i = 0; i < 3; i++) {
      if (Math.abs(Number(xyz[i]) - Number(m[i] || 0)) > 0.0015) return false;
    }
    for (let i = 0; i < 3; i++) {
      let d = Math.abs(Number(rpy[i]) - Number(r[i] || 0)) % 360;
      if (d > 180) d = 360 - d;
      if (d > 0.8) return false;
    }
    return true;
  }
  function sendCartPose() {
    pulseBtn($("btnSendArm"));
    if (ctrlMode !== "Position" && ctrlMode !== "Impedance") {
      setAck("请先切回 Position 再发送笛卡尔目标", false);
      return;
    }
    const pose = readCart();
    if(!pose){setAck("请填写完整且在范围内的 XYZ、RPY 目标",false);return;}
    const arm = last && last.arm;
    if (live && settledForInput(arm) && cartNearMeasured(arm, pose.xyz, pose.rpy)) {
      setAck("已在目标位姿，无需移动。", true);
      return;
    }
    stopFollowStream(false);
    const sent = send({ t: "cart_go", xyz: pose.xyz, rpy: pose.rpy });
    cartDirty = sent;
    flashHot("send", "发送位置");
    if (sent) setAck("已请求更新笛卡尔目标，等待反馈",true,{tone:"info"});
  }
  function bindCartSliders() {
    const box = $("cartList");
    if (!box) return;
    box.innerHTML = "";
    CART_AXES.forEach((ax, i) => {
      const row = document.createElement("div");
      row.className = "joint";
      row.dataset.axis=["x","y","z","r","p","yaw"][i];
      const description=ax.label+" 目标"+(i<3?"位置":"姿态");
      row.innerHTML =
        "<label for='cartTarget"+i+"'>" + ax.label + "</label>" +
        "<input type='range' min='" + ax.min + "' max='" + ax.max + "' step='" + ax.step +
        "' value='" + ax.def + "' data-c='" + i + "' aria-label='"+description+"滑条'/>" +
        "<input type='number' min='" + ax.min + "' max='" + ax.max + "' step='" + ax.step +
        "' value='" + Number(ax.def).toFixed(ax.digits) + "' data-cn='" + i + "' id='cartTarget"+i+"' aria-label='"+description+"（"+ax.unit+"）'/>" +
        "<span class='cart-unit'>" + ax.unit + "</span>";
      box.appendChild(row);
    });
    const syncPair = (i, raw) => {
      const ax = CART_AXES[i];
      const v = clipCartAxis(i, raw);
      const r = box.querySelector("[data-c='" + i + "']");
      const n = box.querySelector("[data-cn='" + i + "']");
      if (r) r.value = String(v);
      if (n) n.value = Number(v).toFixed(ax.digits);
    };
    box.addEventListener("input", (ev) => {
      const el = ev.target;
      if (el.dataset.c == null && el.dataset.cn == null) return;
      cartDirty=true;
      if (el.dataset.c != null) syncPair(Number(el.dataset.c), el.value);
      if (el.dataset.cn != null && el.value!=="" && Number.isFinite(Number(el.value))) box.querySelector("[data-c='"+el.dataset.cn+"']").value=el.value;
      queueCartFollow();
    });
    box.addEventListener("change", (ev) => {
      const el = ev.target;
      if (el.dataset.c == null && el.dataset.cn == null) return;
      cartDirty=true;
      const i=Number(el.dataset.c ?? el.dataset.cn), ax=CART_AXES[i];
      try{syncPair(i,window.StationNumbers.read(el,{label:ax.label+" 目标",min:ax.min,max:ax.max}));}
      catch(_){return;}
      queueCartFollow();
    });
  }
  function wantCartFollow(){
    return spaceMode==="cart" && currentPage()==="arm/control" && !!$("armFollow")?.checked && live &&
      !!last?.capabilities?.cartesian_follow && !cartHeld.size &&
      ["Position","Impedance"].includes(ctrlMode) && last?.arm?.online && last.arm.enabled &&
      deviceState().manual && !document.hidden;
  }
  function cancelCartFollow(){
    clearTimeout(cartFollow.timer);cartFollow.timer=0;cartFollow.dirty=false;
    if(cartFollow.pending)clearTimeout(cartFollow.pending.timeout);
    cartFollow.pending=null;
  }
  function queueCartFollow(){
    if(!wantCartFollow())return;
    cartFollow.dirty=true;
    if(cartFollow.timer || cartFollow.pending)return;
    cartFollow.timer=setTimeout(flushCartFollow,Math.max(0,100-(performance.now()-cartFollow.lastSent)));
  }
  function flushCartFollow(){
    cartFollow.timer=0;
    if(!wantCartFollow() || !cartFollow.dirty || cartFollow.pending)return;
    const pose=readCart();if(!pose)return;
    cartFollow.dirty=false;
    if(settledForInput(last.arm) && cartNearMeasured(last.arm,pose.xyz,pose.rpy))return;
    const request_id="cart-follow-"+(++cartFollow.serial);
    const timeout=setTimeout(()=>{if(cartFollow.pending?.id===request_id){stopFollowStream();setAck("笛卡尔跟随应答超时，已关闭实时跟随",false);}},3000);
    cartFollow.pending={id:request_id,timeout};cartFollow.lastSent=performance.now();
    try {sendImmediate({t:"cart_go",...pose,stream:true,request_id,t0:performance.now()});}
    catch(error){stopFollowStream();setAck(error.message,false);}
  }
  function handleCartFollowAck(msg){
    if(!cartFollow.pending || msg.request_id!==cartFollow.pending.id)return false;
    clearTimeout(cartFollow.pending.timeout);cartFollow.pending=null;
    if(!msg.ok){stopFollowStream();setAck("笛卡尔跟随失败："+(msg.error||"目标无法执行"),false);}
    else if(cartFollow.dirty)queueCartFollow();
    return true;
  }
  function useCurrentCartPose(){
    const arm=last?.arm;if(!arm?.online || arm.ee_m?.length!==3 || arm.ee_rpy_deg?.length!==3)return;
    if($("armFollow")?.checked)stopFollowStream();
    writeCartInputs(arm.ee_m,arm.ee_rpy_deg);cartDirty=false;cartPrimed=true;
  }
  function paintFollowControl(s, floating) {
    const box=$("armFollow");
    if (!box) return;
    const unsupported=spaceMode==="cart" && !last?.capabilities?.cartesian_follow;
    // 笛卡尔跟随每次发送的是可替换路径，执行中必须仍能松手或提交下一点。
    const waiting=spaceMode==="joint" && (s.jointPathActive || manualPaths.pending());
    if (waiting && box.checked) releaseManual(false);
    box.disabled=unsupported || floating || !s.manual || waiting || !!pendingCmd.arm;
    box.title=unsupported?"重启更新后的站控服务以启用笛卡尔实时跟随":
      waiting?"关节路径尚未确认完成，暂不能跟随":"";
  }
  function setSpace(name, fromUi) {
    if (name === "cart" && (ctrlMode === "Gravity" || ctrlMode === "Gra+Fri")) {
      setAck("Gravity 示教请用关节空间。笛卡尔请先切回 Position。", false);
      name = "joint";
    }
    const nextSpace=name === "cart" ? "cart" : "joint";
    if(spaceMode!==nextSpace)releaseManual();
    spaceMode=nextSpace;
    $("manualControlTitle").textContent=spaceMode==="cart"?"笛卡尔控制":"关节控制";
    paintFollowControl(deviceState(),["Gravity","Gra+Fri"].includes(ctrlMode) || last?.arm?.grav_active);
    if ($("jointSpace")) $("jointSpace").classList.toggle("off", spaceMode !== "joint");
    if ($("cartSpace")) $("cartSpace").classList.toggle("off", spaceMode !== "cart");
    if ($("spaceBtns")) {
      $("spaceBtns").querySelectorAll("[data-space]").forEach((b) => {
        const on = b.dataset.space === spaceMode;
        b.classList.toggle("active", on);
        b.classList.toggle("is-on", on);
        if (fromUi && on) pulseBtn(b);
      });
    }
    if ($("spaceHint")) {
      $("spaceHint").textContent = spaceMode === "cart"
        ? "拖动只编辑 XYZ、RPY 目标，点击「发送位置」后运动。开启实时跟随时，拖动即运动。"
        : "拖动滑条设置目标，点击「发送位置」后运动。开启实时跟随时，拖动即运动。";
    }
    if (spaceMode === "cart" && !cartDirty && last?.arm?.online) {
      cartDirty = false;
      writeCartInputs(last.arm.ee_m, last.arm.ee_rpy_deg);
      cartPrimed=true;
    }
    if (fromUi) setAck(spaceMode === "cart" ? "已切到笛卡尔滑条控制" : "已切到关节空间", true);
  }
  function sendPosition() {
    if (!deviceState().manual || $("btnSendArm").disabled) return;
    if (spaceMode === "cart") {
      sendCartPose();
      return;
    }
    pulseBtn($("btnSendArm"));
    if (ctrlMode !== "Position") {
      setAck("请先切回 Position 再发送位置", false);
      return;
    }
    const q = readJoints();
    if (!q) {setAck("请填写完整且在关节限位内的六轴目标角度",false);return;}
    const arm = last && last.arm;
    const cur = Control.measured(arm) || [];
    const same = q.length === 6 && cur.length >= 6 && q.every((v, i) => Math.abs(Number(v) - Number(cur[i])) < 0.2);
    const unchanged=live && same && settledForInput(arm);
    stopFollowStream(false);
    if (unchanged) {
      jointDirty = false;
      setAck("已在目标位置，无需移动。",true);
      return;
    }
    const sent = send({ t: "arm", q: q });
    jointDirty = sent;
    flashHot("send", "发送位置");
    if (sent) setAck("已请求更新关节目标，等待反馈",true,{tone:"info"});
  }
  const escapeText = value => String(value ?? "").replace(/[&<>"']/g,
    x=>({"&":"&amp;","<":"&lt;",">":"&gt;",'"':"&quot;","'":"&#39;"}[x]));
  function kv(title, rows) {
    const lines = rows.map(([k, v, cls]) => {
      const c = cls ? " class='" + cls + "'" : "";
      return "<tr><td>" + escapeText(k) + "</td><td" + c + ">" + escapeText(v) + "</td></tr>";
    }).join("");
    return "<div class='kv'><h3>" + title + "</h3><table>" + lines + "</table></div>";
  }
  function acceptSnapshot(d) {
    if (last?.connection?.session && d.connection?.session!==last.connection.session) {
      clearLocalControl();
      pendingGripAngle=null;
      lastPowerSeq=null;
    }
    d = Control.mergeProgram(last, d);
    if (Number.isInteger(d.hud_seq) && d.hud_seq !== lastPowerSeq) {
      lastPowerSeq = d.hud_seq;
      lastPowerDelay = Control.deliveryDelay(d, Date.now());
      lastPowerFeedbackAt = performance.now();
      // 只有新鲜、独立的完整回读才可结束急停重试。命令回执与重复帧均不作确认。
      stopDelivery.observe(d,lastPowerDelay);
      manualPaths.observe(d);
    }
    if(Control.gripLimit(d.arm)!==Control.gripLimit(last?.arm) || !last)syncGripLimit(d.arm);
    last = d;
    updateGripIntent(deviceState());
    window.Arm3D?.setModel(d.arm);
    paintGlobalStatus();
    paintMotorStatus(d.arm || {});
    paintCmdButtons(d.arm || {},d.safety==="ESTOP_LATCHED");
    // 完整帧会同步绘制各面板，即使新读数只在两次定时检查之间短暂有效，也要记住这次绘制。
    lastReadingState=readingKey(deviceState());
    window.dispatchEvent(new CustomEvent("station:snapshot", {detail:d}));
  }
  function showCurrentPose(arm,state=deviceState()) {
    window.Arm3D?.setPose(state.positionsFresh?Control.measured(arm):null,state.gripAngleFresh?arm.gripper_deg:null);
  }
  function render(d) {
    acceptSnapshot(d);
    const a = d.arm || {};
    applyLimits(a);
    if (a.ctrl_mode) ctrlMode = a.ctrl_mode;
    paintCtrlMode(a);
    if (currentPage() === "arm/control") {
      syncJointsFromSnap(a);
      const target=a.gripper_target_deg ?? a.gripper_deg;
      if (Number.isFinite(target) && document.activeElement!==$("gripDeg") && document.activeElement!==$("gripRange")) {
        $("gripDeg").value=target.toFixed(1);
        $("gripRange").value=target;
      }
      if ($("gripEffort") && a.gripper_effort != null && document.activeElement !== $("gripEffort") && document.activeElement !== $("gripEffortRange")) {
        $("gripEffort").value = Number.isInteger(a.gripper_effort) ? a.gripper_effort : "";
        if ($("gripEffortRange")) $("gripEffortRange").value = $("gripEffort").value;
        paintGripEffortNm();
      }
    }
    if (!telemFresh()) showCurrentPose(a);
    paintCartPose(a);
    if (d.echo_t0 != null) applyEchoRtt(d.echo_t0);
    const estop = d.safety === "ESTOP_LATCHED";
    paintSafety(d);
    paintCmdErr(d, a);
    if ($("kbAck")) {
      if (a.ik_err) {
        $("kbAck").textContent = a.ik_err;
        $("kbAck").className = "hint tone-bad";
        if ($("kbPadHint")) {
          $("kbPadHint").textContent = a.ik_err;
          $("kbPadHint").className = "hint tone-bad";
        }
      } else if ($("kbAck").classList.contains("tone-bad")) {
        $("kbAck").textContent = "松开按键请求停止，快捷键仅在手动控制页生效。";
        $("kbAck").className = "hint";
        if ($("kbPadHint")) {
          $("kbPadHint").textContent = CART_HINT;
          $("kbPadHint").className = "hint";
        }
      }
    }
    const now = performance.now();
    if (now - lastDom < 50) return;
    lastDom = now;
    paintHud(d, a, estop);
  }

  function floatModeNeedsDynamics(mode) {
    return mode === "Gravity" || mode === "Gra+Fri" || mode === "Impedance";
  }
  function floatModesOk(arm) {
    if (!arm) return false;
    if (arm.float_ok != null) return !!arm.float_ok;
    if (arm.backend === "sim" || arm.backend === "mock") return true;
    return !!arm.dyn_ready;
  }
  function paintCtrlMode(arm) {
    const a = arm || {};
    const ok = floatModesOk(a);
    const reason = a.float_reason || "真机力矩环未加载";
    const box = $("modeBtns");
    if (box) {
      box.querySelectorAll("[data-mode]").forEach((btn) => {
        const mode = btn.dataset.mode;
        const blocked = !deviceState().manual || !!pendingCmd.mode || (floatModeNeedsDynamics(mode) && !ok) || !!a.recording;
        btn.disabled = blocked;
        btn.setAttribute("aria-disabled", blocked ? "true" : "false");
        btn.title = a.recording ? "请先结束录制" : !deviceState().manual ? "请检查控制权、使能与作业状态" : blocked ? reason : "";
        btn.classList.toggle("active", mode === ctrlMode);
      });
    }
    const hints = {
      Position: "Position：关节/笛卡尔滑条 + 发送位置。实时跟随与键盘走 servo。",
      Gravity: "Gravity：真机以重力补偿接受手动引导，关节控件显示实测位置。仿真需明确开启「仿真拖动」后才能用滑条模拟手动拖臂。",
      "Gra+Fri": "Gra+Fri：与 Gravity 相同，另加示教摩擦补偿。切入同样有短时软件阻尼，稳定后保持 G(q)+摩擦。仿真与 Gravity 相同示教语义。",
      Impedance: "Impedance 使用进入时的姿态作为阻抗目标。请核实回复力和实际姿态。",
    };
    if ($("modeHint")) $("modeHint").textContent = hints[ctrlMode] || "";
    const cap = $("modeCapHint");
    if (cap) {
      cap.hidden = ok;
      cap.textContent = ok
        ? ""
        : "Gravity / Gra+Fri / Impedance 已禁用：" + reason + "（真机力矩环未加载）。仿真臂仍可切这些模式做滑条示教。";
    }
    paintGravUrdf(a);
    paintTeachControls(a);
  }
  function simulatedTeachEnabled() {
    return last?.arm?.backend === "sim" && !!$("simTeachEnabled")?.checked;
  }
  function paintTeachControls(a) {
    const online=deviceState().online;
    const floating = ctrlMode === "Gravity" || ctrlMode === "Gra+Fri" || a.grav_active;
    const simulation = a.backend === "sim";
    const context = [ctrlMode,a.backend,!!a.recording,a.rec_teach].join(":");
    if (context !== teachContext) {
      teachContext = context;
      $("simTeachEnabled").checked = false;
      if (floating || a.recording) {
        releaseManual(); jointDirty = false;
        writeJointInputs(Control.measured(a) || []);
      }
    }
    const s=deviceState(), busy=!s.manual;
    const readOnly = floating && !(simulation && simulatedTeachEnabled());
    $("manualTeachStatus").hidden = !online || !(floating || a.recording);
    $("simTeachOption").hidden = !online || !(floating && simulation);
    $("simTeachEnabled").disabled = !online || busy;
    $("manualTeachMessage").textContent = floating
      ? (a.recording ? "拖臂录制中 · 控制模式已锁定。" : "当前为手动拖臂模式。") + (simulation ? "关节角默认只读；开启下方仿真拖动后，滑条才会改变仿真姿态并被录制。" : "请用手引导机械臂，滑条仅显示实测位置，不下发关节目标。")
      : "界面操控录制中 · 可以发送位置或使用实时跟随；停止录制前不能切换控制模式。";
    $("jointList").querySelectorAll("input").forEach(input => {input.disabled = readOnly || busy;});
    $("cartList").querySelectorAll("input").forEach(input => {input.disabled = floating || busy;});
    $("btnCartUseCurrent").disabled=!online || floating || busy;
    for (const id of ["btnSendArm","btnHome"]) $(id).disabled = !online || floating || busy || !!pendingCmd[id === "btnHome" ? "home" : "arm"];
    paintFollowControl(s,floating);
    $("spaceBtns").querySelector('[data-space="cart"]').disabled = floating || busy;
    if (floating && spaceMode !== "joint") setSpace("joint");
    for (const id of ["gripRange","gripDeg","btnGripOpen","btnGripClose","gripEffort","gripEffortRange"])
      $(id).disabled = !s.gripReady || floating || busy;
    syncModelControl(a,s);
  }
  const urdfList={models:new Map(), dir:"", selected:"", error:"", generation:0, revision:0,checking:false};
  function modelSelectionPending() {
    return !!pendingCmd.grav_urdf || urdfList.checking;
  }
  function syncModelControl(a,s) {
    $("gravUrdf").disabled = !!a?.recording || s.busy || !s.control || s.locked || modelSelectionPending() ||
      urdfList.models.size===0 || !["connected","error","disconnected"].includes(s.phase);
  }
  function notifyModelState() {
    syncModelControl(last?.arm,deviceState());
    paintGravUrdf(last?.arm);
    window.dispatchEvent(new CustomEvent("station:model-check"));
  }
  function paintGravUrdf(arm) {
    const sel=$("gravUrdf");
    if (!sel) return;
    const online=deviceState().online;
    if (pendingCmd.grav_urdf || (!online && urdfList.checking)) {
      delete sel.dataset.sig;
      sel.title=$("gravUrdfHint").textContent="正在核对模型选择，等待回读…";
      return;
    }
    const cur=(online ? arm?.urdf : urdfList.selected) || "";
    const changed=online && cur && urdfList.models.get(cur)!==arm?.model_sha256;
    const error=urdfList.error || (online ? arm?.model_error : "");
    const sig=[urdfList.revision,online,cur,changed,error].join("|");
    if (sel.dataset.sig===sig) return;
    sel.dataset.sig=sig;
    const placeholder=urdfList.models.size?"请核对并选择模型":"没有可选模型";
    sel.replaceChildren(new Option(placeholder,""), ...Array.from(urdfList.models.keys(),n=>new Option(n,n)));
    if (cur && !changed && urdfList.models.has(cur)) sel.value=cur;
    sel.title=cur || placeholder;
    const hint=$("gravUrdfHint");
    if (hint) {
      const label=online?"设备使用的模型":"下次连接使用的模型";
      hint.textContent=[
        label+"为 "+(cur || "未确认"),
        error || (changed?"文件与当前使用的内容不一致，重新选择前请核对版本":""),
        urdfList.dir,
      ].filter(Boolean).join("。");
    }
  }
  async function loadUrdfList(checking=false) {
    const generation=++urdfList.generation;
    if (checking) {
      urdfList.checking=true;
      notifyModelState();
    }
    const ac=new AbortController();
    const timer=setTimeout(()=>ac.abort(),5000);
    try {
      const r=await fetch("/api/urdf",{signal:ac.signal,cache:"no-store"});
      const body=await r.json();
      if(generation!==urdfList.generation)return;
      if(!r.ok || !body.ok)throw Error(body.error||"模型列表不可用");
      urdfList.models=new Map(body.files.filter(m=>typeof m.name==="string" && /^[0-9a-f]{64}$/.test(m.sha256))
        .map(m=>[m.name,m.sha256]));
      urdfList.dir=body.dir||"";
      urdfList.selected=body.selected||"";
      urdfList.error=body.error||"";
    } catch(error) {
      if(generation!==urdfList.generation)return;
      urdfList.models.clear();urdfList.selected="";
      urdfList.error="读取模型目录失败，请刷新页面并核对服务。"+error.message;
    } finally {clearTimeout(timer);}
    urdfList.revision++;
    urdfList.checking=false;
    notifyModelState();
  }
  function paintMotorStatus(a) {
    const table = $("motorTable");
    const hint = $("motorHint");
    if (!table) return;
    const state=deviceState();
    if (!state.online) {
      const text=state.fresh?"设备未连接，连接后读取电机反馈。":"设备状态未更新，暂不显示旧电机反馈。";
      table.replaceChildren();table._lastHtml=null;
      if (hint) hint.textContent=text;
      return;
    }
    const motors = (a && a.motors) || [];
    if (!motors.length) {
      const why = (a && a.link_err) ? String(a.link_err) : "";
      table.replaceChildren();table._lastHtml=null;
      if (hint) hint.textContent = why || "点「使能」后查看各轴是否在线、有无故障、当前模式。";
      return;
    }
    const labels={confirmed:"已确认", failed:"失败", unknown:"未知"};
    const rows=motors.map(m=>{
      const mode=a.mode_results?.[m.id];
      const valid=Control.available(m,state.hudAge);
      const ok=valid && m.ok===true && m.fault===0;
      const ages=m.field_age_ms?.filter(Number.isFinite) || [];
      const age=ages.length===5?Math.round(Math.max(...ages)+state.hudAge)+" ms":"未知";
      const name=escapeText(m.name || ("M"+m.id));
      const hint=escapeText([m.reason,m.limit_error,mode?.reason,m.source].filter(Boolean).join(" · "));
      const status=!valid || m.mode_code==null?"未知":escapeText(m.mode || m.mode_code);
      const reason=!valid || m.fault==null?"未知":m.fault===0?(m.limit_error?"位置越界":"正常"):escapeText(m.fault_text || ("故障 "+m.fault));
      return "<tr title='"+hint+"'><td>"+name+"</td><td class='"+(valid?"st-on":"st-warn")+"'>"+
        (valid?age:"无有效反馈")+"</td><td class='"+(ok?"st-on":"st-warn")+"'>"+reason+
        "</td><td>"+status+"</td><td>"+(labels[mode?.status] || "—")+"</td></tr>";
    });
    const html="<tr><td>轴</td><td>反馈年龄</td><td>故障</td><td>模式</td><td>上次切换</td></tr>"+rows.join("");
    if (table._lastHtml!==html) {table.innerHTML=html;table._lastHtml=html;}
    if (hint) {
      const nOk=motors.filter(m=>Control.available(m,state.hudAge) && m.ok===true && m.fault===0).length;
      const details=motors.filter(m=>m.reason||m.limit_error).map(m=>m.name+" "+(m.reason||m.limit_error));
      hint.textContent=[state.powerText,nOk+"/"+motors.length+" 轴反馈正常",...details].join(" · ");
    }
  }
  function paintHud(d, a, estop) {
    $("cliTxt").textContent = String(d.clients || 0);
    if (rtt == null && d.rtt_ms != null) $("rttTxt").textContent = Number(d.rtt_ms).toFixed(1) + " ms";
    // The connection card has one renderer in connections.js, including offline feedback.
    if (a.link_err && deviceState().online && String(a.link_err).indexOf("离线：") !== 0) setAck(a.link_err, false);
    paintMotorStatus(a);
    paintCmdButtons(a, estop);
    paintArmFeedback(a);
  }
  function paintArmFeedback(a) {
    const state=deviceState();
    if (!state.online) {
      const text=state.fresh?"设备未连接，等待反馈":"设备状态未更新";
      $("armKv").innerHTML=kv("实测角度",[["状态",text]]);
      if ($("eeKv")) $("eeKv").innerHTML=kv("力矩与控制状态",[["状态",text]]);
      return;
    }
    const rows=Array.from({length:6},(_,i)=>{
      const motor=a.motors?.find(m=>m.id===i+1);
      const q=Control.fieldCurrent(motor,1,state.hudAge)?motor.position_deg ?? Control.measured(a)?.[i]:null;
      const text=Number.isFinite(q)?q.toFixed(2)+"°":"未知";
      const target=a.target_deg?.[i];
      return ["J"+(i+1), text+"  /  "+(Number.isFinite(target)?target.toFixed(2)+"°":"—"),
        Control.available(motor,state.hudAge) && a.ok?.[i] && Number.isFinite(q)?"tone-ok":"tone-warn"];
    });
    const grip=a.motors?.find(m=>m.id===7);
    rows.push(["M7",Control.degrees(state.gripAngleFresh?a.gripper_deg:null)+"  /  "+Control.degrees(a.gripper_target_deg)]);
    rows.push(["夹爪力矩 raw",Control.fieldCurrent(grip,3,state.hudAge) && Number.isFinite(a.gripper_tau_raw)?a.gripper_tau_raw:"未知"]);
    rows.push(["使能",deviceState().powerText]);
    $("armKv").innerHTML = kv("实测角度 / 指令目标",rows);
    if ($("eeKv")) {
      const tau = (a.tau_raw || []).map((x,i)=>
        Control.fieldCurrent(a.motors?.find(m=>m.id===i+1),3,state.hudAge) && Number.isFinite(x)?x:"未知").join("  ") || "—";
      $("eeKv").innerHTML = kv("力矩与控制状态", [
        ["外力", "无腕部 F/T"],
        ["关节力矩 raw", tau],
        ["动力学", a.dyn_ready ? "pinocchio URDF" : "站控 URDF（笛卡尔 IK；重力 G(q)）"],
        ["重力 URDF", a.urdf || "—"],
        ["力矩模式", a.float_ok ? "可用" : ((a.float_reason || "真机力矩环未加载") + "（已禁用）")],
        ["重力环", a.grav_active ? "运行中" : "关"],
        ["录制", a.recording ? ((a.rec_frames || 0) + " 帧") : (a.replay_active ? "回放中" : "关")],
      ]);
    }
  }

  function paintSafety(d) {
    const s=deviceState(), banner=$("estopBanner");
    banner.classList.toggle("on",s.locked);
    const text=Control.stopMessage(s,d?.arm);
    if (banner.textContent!==text) banner.textContent=text;
    $("safeTxt").textContent=s.fresh ? ({IDLE:"空闲",OPERATING:"控制中",WATCHDOG_TRIP:"保活超时",
      ESTOP_LATCHED:"已锁存"}[d?.safety] || "未知") : "状态未知";
    $("btnEstop").classList.toggle("is-on",s.locked);
  }
  function parseTelem(buf) {
    if (!(buf instanceof ArrayBuffer) || buf.byteLength !== TELEM_SIZE) return null;
    const v = new DataView(buf);
    if (v.getUint32(0, true) !== TELEM_MAGIC) return null;
    const flags = v.getUint16(8, true);
    const safetyCode = v.getUint8(10);
    const echo = v.getFloat64(12, true);
    const q = [];
    const tgt = [];
    const ee = [];
    for (let i = 0; i < 6; i++) {
      q.push(v.getFloat32(20 + 4 * i, true));
      tgt.push(v.getFloat32(44 + 4 * i, true));
    }
    for (let i = 0; i < 3; i++) ee.push(v.getFloat32(72 + 4 * i, true));
    const grip=v.getFloat32(68, true);
    const online=!!(flags & 1);
    const gripKnown=online && !(flags & 32) && Number.isFinite(grip);
    const names = { 0: "IDLE", 1: "OPERATING", 2: "ESTOP_LATCHED", 3: "WATCHDOG_TRIP" };
    return {
      seq: v.getUint32(4, true),
      echo_t0: Number.isFinite(echo) ? echo : null,
      cmd_hz: v.getFloat32(84, true),
      safety: names[safetyCode] || "UNKNOWN",
      arm: {
        online,
        enabled: online && !!(flags & 2),
        moving: !online || flags & 1024 ? null : !!(flags & 4),
        gripper_open: flags & 64 || !gripKnown ? null : !!(flags & 8),
        ...(flags & 512 ? {command_enabled:false} : {}),
        feedback_valid: online && !(flags & 256) && q.every(Number.isFinite),
        feedback_deg: !online || flags & 256 || !q.every(Number.isFinite) ? null : q,
        ik_err: (flags & 16) ? (last && last.arm && last.arm.ik_err) || "IK" : "",
        q_deg: q.every(Number.isFinite) ? q : null,
        target_deg: tgt.every(Number.isFinite) ? tgt : null,
        gripper_deg: gripKnown ? grip : null,
        ee_m: !online || flags & 128 || !ee.every(Number.isFinite) ? null : ee,
      },
    };
  }
  function mergeSnap(patch) {
    const prev = last || {};
    const arm = Object.assign({}, prev.arm || {}, patch.arm || {});
    // 高频姿态帧可以撤销许可。恢复连接、使能和解除锁存均等待完整状态。
    if (prev.arm?.online===false) arm.online=false;
    if (prev.arm?.enabled===false) arm.enabled=false;
    const safety=prev.safety==="ESTOP_LATCHED"?prev.safety:patch.safety;
    return Object.assign({}, prev, patch, {arm,safety});
  }
  function flushSnap() {
    snapRaf = 0;
    const raw = pendingTelem;
    pendingTelem = null;
    if (!raw) return;
    const t = parseTelem(raw);
    if (!t) return;
    if (last && ((t.seq-(last.seq>>>0))|0)<0) return;
    last = mergeSnap(t);
    lastTelemAt = performance.now();
    paintGlobalStatus();
    checkReadingAge(deviceState());
    const a = last.arm || {};
    showCurrentPose(a);
    if (last.echo_t0 != null) applyEchoRtt(last.echo_t0);
    paintSafety(last);
    paintCartPose(a);
    if (teleopHot()) return;
    if (currentPage() === "arm/control") syncJointsFromSnap(a);
    const estop = last.safety === "ESTOP_LATCHED";
    $("estopBanner").classList.toggle("on", estop || stopDelivery.pending());
  }
  function stopReply(socket,msg){
    if(stopDelivery.reply(socket,msg) && msg.ok===false)
      setAck(msg.error || "急停受理未知，请立即核查现场",false);
  }
  function connectStop() {
    if(stopWs && stopWs.readyState<=1)return;
    const sock=new WebSocket((location.protocol==="https:"?"wss://":"ws://")+location.host+"/ws/stop");
    stopWs=sock;
    sock.onopen=()=>{if(stopWs===sock)stopDelivery.flush();};
    sock.onmessage=event=>{
      if(stopWs!==sock)return;
      let msg;
      try{msg=JSON.parse(event.data);}catch{return;}
      stopReply(sock,msg);
    };
    sock.onclose=()=>{
      stopDelivery.closed(sock);
      if(live && stopWs===sock)setTimeout(()=>{if(stopWs===sock)connectStop();},800);
    };
  }
  function connectBus() {
    const prev = ws;
    if (prev) {
      prev.onclose = null;
      try { prev.close(); } catch (e) {}
      stopDelivery.closed(prev);
    }
    const sock = new WebSocket((location.protocol === "https:" ? "wss://" : "ws://") + location.host + "/ws/cmd");
    ws = sock;
    sock.onopen = () => { if (ws === sock) stopDelivery.flush(); };
    sock.onclose = () => {
      if (ws !== sock) return;
      myCid="";webProtocol=null;
      lastPowerFeedbackAt=0;
      lastPowerSeq=null;
      stopDelivery.closed(sock);
      clearLocalControl();
      paintGlobalStatus();
      if (live) setTimeout(() => { if (ws === sock) connectBus(); }, 800);
    };
    sock.onmessage = (ev) => {
      if (ws!==sock) return;
      let msg;
      try { msg = JSON.parse(ev.data); } catch (e) { return; }
      if (msg.t === "pong") {
        onPong(msg);
        return;
      }
      if (msg.t === "hello" && msg.cid) {
        myCid=msg.cid;webProtocol=msg.control_protocol;
        lastPowerFeedbackAt=0;
        lastPowerSeq=null;
        return;
      }
      if (msg.t === "snap") return;
      if (msg.t === "ack") {
        manualPaths.reply(msg,last);
        const update = Control.acceptProgram(last,msg);
        if (update!==last) {
          // 仅更新作业占用，不刷新实测时间或伪造新的一拍。
          last = update;
          paintGlobalStatus();
          window.dispatchEvent(new CustomEvent("station:snapshot",{detail:last}));
        }
        window.dispatchEvent(new CustomEvent("station:ack", {detail:msg}));
        if (handleCartFollowAck(msg)) return;
        if (msg.op==="workbench" || msg.op==="link") return;
        if (msg.op==="e") {
          stopReply(sock,msg);
          return;
        }
        // 力矩设置也是 grip 请求，不能挤掉前一个调角动作的独立回执。
        if (msg.op==="grip" && msg.request_id && pendingGripAngle?.request===msg.request_id) {
          if (msg.ok===true && Number.isSafeInteger(msg.grip_id) && msg.grip_id>0) {
            pendingGripAngle.id=msg.grip_id;
            updateGripIntent(deviceState());
          }
        }
        // 路点、录制和程序各自处理本模块之外的应答。
        if (!msg.request_id || msg.request_id!==issued.get(msg.op)) return;
        issued.delete(msg.op);
        const p=pendingCmd[msg.op], ok=msg.ok===true;
        if (msg.op==="power" && p && ok) {
          p.accepted=true;
          paintCmdButtons(last?.arm || {},deviceState().estop);
          return;
        }
        if (msg.op==="grip" && !ok) clearGripToggle();
        if (!ok && ["cart","teach","arm"].includes(msg.op)) releaseManual();
        endCmd(msg.op,ok,ackText(msg.op,ok,msg.error,p?.want));
        if (msg.op==="power") paintPowerButton();
      }
    };
  }
  function connectTelem() {
    const prev = telemWs;
    if (prev) {
      prev.onclose = null;
      try { prev.close(); } catch (e) {}
    }
    const sock = new WebSocket((location.protocol === "https:" ? "wss://" : "ws://") + location.host + "/ws");
    telemWs = sock;
    sock.binaryType = "arraybuffer";
    sock.onclose = () => {
      if (telemWs!==sock) return;
      window.dispatchEvent(new CustomEvent("station:feedback-lost"));
      releaseManual();
      clearLocalControl();
      lastPowerFeedbackAt=0;
      lastPowerSeq=null;
      paintGlobalStatus();
      if (live) setTimeout(() => { if (telemWs===sock) connectTelem(); },800);
    };
    sock.onmessage = (ev) => {
      if (telemWs!==sock) return;
      if (ev.data instanceof ArrayBuffer) {
        pendingTelem = ev.data;
        if (!snapRaf) snapRaf = requestAnimationFrame(flushSnap);
        return;
      }
      let msg;
      try { msg = JSON.parse(ev.data); } catch (e) { return; }
      if (msg.t === "hud" && msg.d) {
        if (lastPowerSeq!=null && msg.d.connection?.session===last?.connection?.session &&
            ((msg.d.hud_seq-(lastPowerSeq>>>0))|0)<0) return;
        if (last && msg.d.connection?.session===last.connection?.session &&
            ((msg.d.seq-(last.seq>>>0))|0)<0) return;
        if (teleopHot()) {
          acceptSnapshot(msg.d);
          paintTeachControls(last.arm || {});
          paintSafety(last);
          paintCmdErr(msg.d, last.arm || {});
          const a = last.arm || {};
          paintCartPose(a);
          if (a.ik_err && $("kbAck")) {
            $("kbAck").textContent = a.ik_err;
            $("kbAck").className = "hint tone-bad";
          }
          return;
        }
        render(msg.d);
      }
    };
  }
  function connectRttSocket() {
    const prev = rttWs;
    if (prev) {
      prev.onclose = null;
      try { prev.close(); } catch (e) {}
    }
    const sock = new WebSocket((location.protocol === "https:" ? "wss://" : "ws://") + location.host + "/ws/rtt");
    rttWs = sock;
    sock.onclose = () => { if (rttWs === sock && live && !rttWorker) setTimeout(() => { if (rttWs === sock) connectRttSocket(); }, 1000); };
    sock.onmessage = (ev) => {
      let msg;
      try { msg = JSON.parse(ev.data); } catch (e) { return; }
      if (msg.t === "pong") onPong(msg);
    };
  }
  function connectRtt() {
    if (rttWorker) try { rttWorker.terminate(); } catch (e) {}
    rttWorker = null;
    if (rttBlobUrl) try { URL.revokeObjectURL(rttBlobUrl); } catch (e) {}
    rttBlobUrl = "";
    if (rttWs) try { rttWs.close(); } catch (e) {}
    rttWs = null;
    const url = (location.protocol === "https:" ? "wss://" : "ws://") + location.host + "/ws/rtt";
    const src = [
      "let ws, pingId=0, pingAt=0, timer=0;",
      "function ping(){ if(!ws||ws.readyState!==1) return; pingId++; pingAt=performance.now(); ws.send(JSON.stringify({t:'ping',id:pingId,t_us:Math.floor(pingAt*1000)})); }",
      "function connect(){",
      "  ws=new WebSocket(" + JSON.stringify(url) + ");",
      "  ws.onmessage=function(ev){ try{ var m=JSON.parse(ev.data);}catch(e){return;} if(m.t==='pong'&&m.id===pingId) postMessage({ms:performance.now()-pingAt}); };",
      "  ws.onclose=function(){ if(timer){clearInterval(timer);timer=0;} setTimeout(connect,1000); };",
      "  ws.onopen=function(){ if(!timer) timer=setInterval(ping,250); ping(); };",
      "}",
      "connect();",
    ].join("");
    try {
      rttBlobUrl = URL.createObjectURL(new Blob([src], { type: "application/javascript" }));
      rttWorker = new Worker(rttBlobUrl);
      rttWorker.onmessage = (ev) => { if (ev.data && ev.data.ms != null) noteRtt(ev.data.ms); };
      rttWorker.onerror = () => { try { rttWorker.terminate(); } catch (e) {} rttWorker = null; connectRttSocket(); };
    } catch (e) {
      connectRttSocket();
    }
  }
  function nudgeSockets() {
    if (!live) return;
    connectStop();
    if (!ws || ws.readyState > 1) connectBus();
    if (!telemWs || telemWs.readyState > 1) connectTelem();
    if (!rttWorker && (!rttWs || rttWs.readyState > 1)) connectRttSocket();
  }

  async function boot() {
    live = true;
    connectStop();
    ensureDefaultHash();
    showPage();
    syncStage();
    try {
      const ac = new AbortController();
      const timer = setTimeout(() => ac.abort(), 2000);
      const r = await fetch("/api/info", { signal: ac.signal });
      clearTimeout(timer);
      if (r.ok) info = await r.json();
    } catch (e) {}
    if ($("collectBanner")) {
      $("collectBanner").classList.add("on");
      $("collectBanner").textContent = "等待设备状态 · 在「总览与连接」管理连接。";
    }
    await loadTrajList();
    loadUrdfList();
    startControlLoop(info && info.control_hz);
    connectBus();
    connectTelem();
    connectRtt();
    document.addEventListener("visibilitychange", () => {
      if (document.hidden) releaseManual();
      else nudgeSockets();
    });
    window.addEventListener("focus", nudgeSockets);
  }

  $("btnEstop").onclick = () => fireEstop();
  $("btnClear").onclick = () => fireClearEstop();
  $("btnReleaseControl").onclick = () => {
    if (deviceState().role!=="owner" || $("btnReleaseControl").disabled) return;
    releaseManual(false);
    if (send({t:"release"})) setAck("已请求释放控制权",true,{tone:"info"});
  };
  function syncSpeed(fromRange) {
    const range = $("armSpeedRange");
    const num = $("armSpeed");
    if (fromRange) num.value = range.value;
    else range.value = num.value;
    const fill = 100 * (Number(range.value) - Number(range.min)) / (Number(range.max) - Number(range.min));
    range.style.setProperty("--speed-fill", fill + "%");
  }
  $("armSpeedRange").addEventListener("input", () => syncSpeed(true));
  $("armSpeed").addEventListener("input", () => syncSpeed(false));
  syncSpeed(true);
  $("btnSendArm").onclick = sendPosition;
  function fireEstop() {
    releaseManual(false);
    const sent=send({t:"e"});
    pulseBtn($("btnEstop"));
    paintSafety(last);
    paintPowerButton();
    flashHot("estop","请求软件急停");
    setAck(sent?"软件急停请求已发出，等待回读":"急停尚未送达，请立即核查现场。连接恢复后会重试。",false);
  }
  function fireClearEstop() {
    if ($("btnClear").disabled || !deviceState().estop) return;
    if (!beginCmd("clear", {
      id: "btnClear",
      busy: "解除中…",
      hot: "clear",
      ack: "已请求解除急停",
    })) return;
    send({ t: "clear" });
  }
  function goHome() {
    if ($("btnHome").disabled || !deviceState().manual) return;
    pulseBtn($("btnHome"));
    if (ctrlMode !== "Position") { setAck("请先切回 Position", false); return; }
    if (!beginCmd("home", {
      id: "btnHome",
      busy: "复位中…",
      hot: "home",
      ack: "复位：按当前姿态连续回零",
    })) return;
    stopFollowStream(false);
    jointDirty = false;
    send({ t: "home" });
  }
  function firePower(on) {
    paintPowerButton();
    if ($("btnPowerToggle").disabled) { setAck($("btnPowerToggle").title, false); return; }
    if ((on && deviceState().enabled) || (!on && Control.modeConfirmed(last.arm,0,true,deviceState().hudAge))) return;
    if (!on) releaseManual();
    const id = "btnPowerToggle";
    if (!beginCmd("power", {
      id: id,
      busy: on ? "正在使能…" : "正在去使能…",
      hot: on ? "enable" : "disable",
      ack: on ? "正在使能，随后显示各轴在线状态…" : "正在去使能…",
      want: on,
    })) return;
    paintPowerButton();
    if (!send({t:"power", on})) paintPowerButton();
  }
  function fireLink(action) { window.StationConnection?.perform(action); }
  function fireHotCmd(name) {
    if (name === "home") {
      goHome();
      return;
    }
    if (name === "clear") {
      fireClearEstop();
      return;
    }
    if (name === "send") {
      sendPosition();
      return;
    }
    if (name === "enable") {
      firePower(true);
      return;
    }
    if (name === "disable") {
      firePower(false);
      return;
    }
    if (name === "grip-toggle") {
      toggleGripper();
      return;
    }
    if (name === "grip-open") {
      sendGripOpen(true);
      return;
    }
    if (name === "grip-close") {
      sendGripOpen(false);
      return;
    }
    if (name === "follow") {
      const box = $("armFollow");
      if (!box || box.disabled) return;
      box.checked = !box.checked;
      box.dispatchEvent(new Event("change"));
      if (!box.checked) {
        flashHot("follow", "跟随关");
        setAck("已关闭实时跟随", true);
      } else {
        flashHot("follow", "跟随开");
        setAck("已打开实时跟随", true);
      }
      return;
    }
    if (name === "joint") {
      setSpace("joint", true);
      flashHot("joint", "关节空间");
      return;
    }
    if (name === "cartspace") {
      setSpace("cart", true);
      flashHot("cartspace", "笛卡尔空间");
    }
  }
  $("btnHome").onclick = goHome;
  $("simTeachEnabled").onchange = () => {
    if (!$("simTeachEnabled").checked && teachSent) releaseManual();
    jointDirty = false;
    writeJointInputs(Control.measured(last?.arm) || []);
    paintTeachControls(last?.arm || {});
  };
  if ($("btnHomeCart")) $("btnHomeCart").onclick = goHome;
  if ($("armFollow")) {
    $("armFollow").addEventListener("change", () => {
      const row = $("armFollow").closest(".follow-row");
      if (row) row.classList.toggle("is-on", $("armFollow").checked);
      if (!$("armFollow").checked) stopFollowStream();
      else if(spaceMode==="cart"){
        cancelCartFollow();
        writeCartInputs(last?.arm?.ee_m,last?.arm?.ee_rpy_deg);cartPrimed=true;cartDirty=false;
      } else {
      const actual=Control.measured(last?.arm);
      if (!actual) {releaseManual(false);return;}
      // 开启跟随不执行之前在编辑框内暂存的目标。
      writeJointInputs(actual);
      jointDirty=false;
    }
    });
  }
  $("btnCartUseCurrent").onclick=useCurrentCartPose;
  $("btnGripOpen").onclick = () => {
    fireHotCmd("grip-open");
  };
  $("btnGripClose").onclick = () => {
    fireHotCmd("grip-close");
  };
  $("btnPowerToggle").onclick = () => firePower($("btnPowerToggle").dataset.hot==="enable");
  if ($("btnArmConnect")) {
    $("btnArmConnect").onclick = () => fireLink("connect");
  }
  if ($("btnArmDisconnect")) {
    $("btnArmDisconnect").onclick = () => fireLink("disconnect");
  }
  function sendGripDeg() {
    const deg=readControl("gripDeg","夹爪角度",gripLimits[0],gripLimits[1]);
    const effort=currentGripEffort();
    if (deg==null || effort==null || !deviceState().gripReady) return;
    if (send({t:"grip",deg,effort})) {
      clearGripToggle();
      pendingGripAngle={request:issued.get("grip"),target:deg,id:null};
    }
  }
  if ($("gripRange") && $("gripDeg")) {
    $("gripRange").addEventListener("input", () => {
      $("gripDeg").value=$("gripRange").value;
    });
    $("gripDeg").addEventListener("input", () => {
      if (Number.isFinite($("gripDeg").valueAsNumber)) $("gripRange").value=$("gripDeg").value;
    });
    $("gripRange").addEventListener("change", sendGripDeg);
    $("gripDeg").addEventListener("change", sendGripDeg);
  }
  if ($("gripEffortRange") && $("gripEffort")) {
    $("gripEffortRange").addEventListener("input", () => {
      $("gripEffort").value = $("gripEffortRange").value;
      paintGripEffortNm();
    });
    $("gripEffort").addEventListener("input", () => {
      $("gripEffortRange").value = $("gripEffort").value;
      paintGripEffortNm();
    });
    $("gripEffortRange").addEventListener("change", sendGripEffort);
    $("gripEffort").addEventListener("change", sendGripEffort);
    paintGripEffortNm();
  }

  $("hostToggles").addEventListener("click", (ev) => {
    const btn = ev.target.closest("button[data-panel]");
    if (!btn) return;
    pulseBtn(btn);
    btn.classList.toggle("on");
    const el = $("panel-" + btn.dataset.panel);
    if (el) el.classList.toggle("off", !btn.classList.contains("on"));
    syncStage();
  });
  if ($("spaceBtns")) {
    $("spaceBtns").addEventListener("click", (ev) => {
      const btn = ev.target.closest("button[data-space]");
      if (!btn) return;
      setSpace(btn.dataset.space, true);
    });
  }
  $("modeBtns").addEventListener("click", (ev) => {
    const btn = ev.target.closest("button[data-mode]");
    if (!btn || btn.disabled) return;
    const next = btn.dataset.mode;
    const arm = (last && last.arm) || {};
    if (floatModeNeedsDynamics(next) && !floatModesOk(arm)) {
      setAck(next + "：" + (arm.float_reason || "真机力矩环未加载"), false);
      return;
    }
    pulseBtn(btn);
    stopFollowStream(false);
    if (!beginCmd("mode",{ack:"正在请求切换到 "+next,want:next})) return;
    send({t:"mode",mode:next});
  });
  if ($("gravUrdf")) {
    $("gravUrdf").addEventListener("change", () => {
      const name = $("gravUrdf").value;
      const source_sha256=urdfList.models.get(name);
      delete $("gravUrdf").dataset.sig;
      if (!source_sha256) {paintGravUrdf(last?.arm);return;}
      if (modelSelectionPending() || !beginCmd("grav_urdf", {ack:"正在核对重力 URDF…"})) return;
      ++urdfList.generation;
      urdfList.selected="";
      notifyModelState();
      send({t:"grav_urdf",name,source_sha256});
    });
  }
  async function loadTrajList(prefer) {
    window.dispatchEvent(new CustomEvent("station:trajectories", {detail:{prefer}}));
  }
  function cartPulse(dtSec) {
    if (!cartHeld.size) return;
    if (last && last.safety === "ESTOP_LATCHED") return;
    if (ctrlMode !== "Position" && ctrlMode !== "Impedance") return;
    const dt = dtSec || 1 / controlHz;
    const scale = 10 * dt;
    let dxyz = [0, 0, 0];
    let drpy = [0, 0, 0];
    cartHeld.forEach((code) => {
      const step = CART_KEYS[code];
      if (!step) return;
      dxyz[0] += step[0] * scale; dxyz[1] += step[1] * scale; dxyz[2] += step[2] * scale;
      drpy[0] += step[3] * scale; drpy[1] += step[4] * scale; drpy[2] += step[5] * scale;
    });
    send({ t: "cart", dxyz: dxyz, drpy: drpy });
    lastCtrl = performance.now();
    noteHz();
  }
  function syncSlidersAfterCart() {
    if (cartHeld.size || !last || !last.arm) return;
    writeJointInputs(Control.measured(last.arm) || []);
    writeCartInputs(last.arm.ee_m, last.arm.ee_rpy_deg);
  }

  $("workNavSelect").onclick = ev => {
    const open = $("workNavMenu").hidden;
    setWorkMenu(open);
    if (open && ev.detail === 0) $("workNavMenu").querySelector("a").focus();
  };
  $("workNavEntry").onclick = () => setWorkMenu(false);
  document.querySelectorAll("#workNavMenu a").forEach(a => a.onclick = () => setWorkMenu(false, true));
  $("workNav").addEventListener("keydown", ev => {
    const open = !$("workNavMenu").hidden;
    if ((ev.key === "Escape" || ev.key === "Tab") && open) {
      setWorkMenu(false, true);
      return; // Escape still reaches the existing global emergency-stop handler.
    }
    if (!["ArrowDown", "ArrowUp"].includes(ev.key) && !(open && ["Home", "End"].includes(ev.key))) return;
    ev.preventDefault(); ev.stopPropagation();
    setWorkMenu(true);
    const items = Array.from($("workNavMenu").querySelectorAll("a"));
    const current = items.indexOf(document.activeElement);
    const next = ev.key === "Home" ? 0 : ev.key === "End" ? items.length - 1 :
      current < 0 ? (ev.key === "ArrowUp" ? items.length - 1 : 0) :
      (current + (ev.key === "ArrowUp" ? -1 : 1) + items.length) % items.length;
    items[next].focus();
  });
  document.addEventListener("click", ev => { if (!$("workNav").contains(ev.target)) setWorkMenu(false); });
  document.addEventListener("focusin", ev => { if (!$("workNav").contains(ev.target)) setWorkMenu(false); });
  window.addEventListener("resize", () => setWorkMenu(false));
  window.addEventListener("hashchange", showPage);
  window.addEventListener("keydown", (ev) => {
    if (!live) return;
    if (ev.code === "Escape") {
      ev.preventDefault();
      if ($("confirmDialog").open) $("confirmDialog").close("cancel");
      fireEstop();
      return;
    }
    if (currentPage() !== "arm/control" || typing()) return;
    const cmd = CMD_KEYS[ev.code];
    if (cmd) {
      if (ev.repeat) return;
      ev.preventDefault();
      fireHotCmd(cmd);
      return;
    }
    if (!CART_KEYS[ev.code] || !deviceState().manual || document.hidden || last.arm.grav_active) return;
    ev.preventDefault();
    if (ctrlMode !== "Position" && ctrlMode !== "Impedance") {
      setAck("请先切回 Position 再用键盘", false);
      return;
    }
    cartHeld.add(ev.code);
    if (!ev.repeat) {
      flashHot("cart-move", "笛卡尔 " + ev.key.toUpperCase());
      cartPulse();
    }
  });
  window.addEventListener("keyup", (ev) => {
    if (!CART_KEYS[ev.code] || !cartHeld.has(ev.code)) return;
    cartHeld.delete(ev.code);
    syncSlidersAfterCart();
    if (!cartHeld.size) send({ t: "park" });
  });
  window.addEventListener("blur", () => releaseManual());
  window.addEventListener("pagehide", () => releaseManual());
  if ($("btnHotkeys")) {
    $("btnHotkeys").onclick = (ev) => {
      ev.stopPropagation();
      const pop = $("hotkeyPop");
      setHotkeyPop(!!(pop && pop.hidden));
    };
  }
  document.addEventListener("click", (ev) => {
    const bar = $("hotkeyBar");
    if (!bar || bar.contains(ev.target)) return;
    setHotkeyPop(false);
  });
  window.addEventListener("resize", layoutHotkeyPop);
  if (window.ResizeObserver) new ResizeObserver(layoutHotkeyPop).observe(document.querySelector(".top"));

  let lastReadingState="";
  const readingKey=s=>[s.fresh,s.online,s.knownAxes,s.positionsFresh,s.gripAngleFresh,s.gripFresh,s.locked,s.enabled].join();
  function checkReadingAge(state){
    const reading=readingKey(state);
    if (reading!==lastReadingState) {
      lastReadingState=reading;
      window.dispatchEvent(new CustomEvent("station:feedback-age",{detail:state}));
    }
  }
  setInterval(() => {
    if (live) sendTouch();
    flushHz();paintGlobalStatus();paintCmdButtons(last?.arm || {}, deviceState().estop);
    const state=deviceState();
    const arm=last?.arm || {};
    updateGripIntent(state);
    if (!state.knownAxes || (arm.has_gripper && !state.gripFresh)) {
      showCurrentPose(arm,state);
      paintMotorStatus(arm);paintArmFeedback(arm);paintCartPose(arm);paintTeachControls(arm);
      paintSafety(last || {});
    }
    // 断流后不会再有快照事件，通知其他工作区按字段年龄撤销实测显示。
    checkReadingAge(state);
  }, 100);
  setInterval(() => { if (live && !rttWorker) sendPing(); }, 250);

  window.StationUI = {
    snapshot: () => last,
    connected: () => !!(ws && ws.readyState === 1),
    deviceState,
    modelSelectionPending,
    readTargets: () => limits.map(([min,max],i) => window.StationNumbers.read($("jointList").querySelector("[data-jn='"+i+"']"),{label:"J"+(i+1)+" 目标角度",min,max})),
    releaseManual: releaseManual,
    page: currentPage,
    refreshStage: syncStage,
    notice: setAck,
    sendImmediate,
    programActive:Control.active,
    feedback:arm=>deviceState().positionsFresh?Control.measured(arm):null,
  };
  buildJoints();
  bindCartSliders();
  showPage();
  boot();
})();
