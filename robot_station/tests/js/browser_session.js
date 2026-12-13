"use strict";

// 仅供离线仿真及页面夹具使用。浏览器、调试端口和配置目录都属于本次调用。
const assert = require("node:assert/strict");
const fs = require("node:fs");
const os = require("node:os");
const path = require("node:path");
const {spawn} = require("node:child_process");
const {setTimeout: delay} = require("node:timers/promises");

function resolveBrowser(preferEdge) {
  const windows = ["C:/Program Files/Google/Chrome/Application/chrome.exe",
    "C:/Program Files (x86)/Microsoft/Edge/Application/msedge.exe"];
  if (preferEdge) windows.reverse();
  return [process.env.CHROME_BIN, ...windows, "/usr/bin/chromium", "/usr/bin/chromium-browser",
    "/usr/bin/google-chrome", "/Applications/Google Chrome.app/Contents/MacOS/Google Chrome"]
    .find(p => p && fs.existsSync(p));
}

async function pageUrl(child, profile) {
  const file = path.join(profile, "DevToolsActivePort");
  const deadline = Date.now() + 15000;
  while (Date.now() < deadline) {
    if (child.exitCode !== null || child.signalCode) throw Error("测试浏览器已退出");
    let value;
    try {
      value = fs.readFileSync(file, "utf8").split("\n")[0].trim();
    } catch (error) {
      if (!["EBUSY", "EACCES", "EPERM", "ENOENT"].includes(error.code)) throw error;
    }
    // Chromium 创建空文件后才写入端口。仅连接本次进程公布的回环端点。
    if (value && /^\d+$/.test(value) && Number(value) > 0 && Number(value) <= 65535) {
      const url = "127.0.0.1:" + value;
      const response = await fetch("http://" + url + "/json/list", {redirect:"error", signal:AbortSignal.timeout(4000)});
      const page = (await response.json()).find(p => p.type === "page");
      if (page?.webSocketDebuggerUrl) {
        const target = new URL(page.webSocketDebuggerUrl);
        assert.equal(target.protocol, "ws:");
        assert.equal(target.host, url);
        return target;
      }
    }
    await delay(25);
  }
  throw Error("测试浏览器未出现可用页面");
}

function connect(socket) {
  let serial = 0;
  const pending = new Map();
  socket.onmessage = event => {
    const msg = JSON.parse(event.data);
    const task = pending.get(msg.id);
    if (!task) return;
    pending.delete(msg.id);
    if (msg.error) task.reject(Error(msg.error.message));
    else task.resolve(msg.result);
  };
  socket.onclose = () => {
    for (const task of pending.values()) task.reject(Error("测试浏览器连接已关闭"));
    pending.clear();
  };
  const cdp = (method, params = {}) => new Promise((resolve, reject) => {
    if (socket.readyState !== WebSocket.OPEN) return reject(Error("测试浏览器离线"));
    const id = ++serial;
    socket.send(JSON.stringify({id, method, params}));
    pending.set(id, {resolve, reject});
  });
  const evaluate = async expression => {
    const result = await cdp("Runtime.evaluate", {expression, returnByValue:true, awaitPromise:true});
    const problem = result.exceptionDetails;
    if (problem) throw Error(problem.exception?.description || problem.text);
    return result.result.value;
  };
  return {cdp, evaluate};
}

module.exports = async function withBrowser(server, name, run) {
  const browser = resolveBrowser(name === "connections");
  if (!browser) {
    console.log("SKIP: Chrome/Chromium not installed (or set CHROME_BIN)");
    return;
  }
  assert.match(name, /^[a-z]+$/);
  const base = fs.realpathSync(os.tmpdir()), prefix = "fafu-" + name + "-";
  const profile = fs.mkdtempSync(path.join(base, prefix));
  let child, closed, socket, session, log = "";
  try {
    await new Promise((resolve, reject) => {
      server.once("error", reject);
      server.listen(0, "127.0.0.1", resolve);
    });
    // 保留 WebGL 及 CAD 测试。避免整页合成与三维绘制争用同一个软件 GPU。
    const graphics = name === "waypoints" ? ["--disable-gpu"] :
      ["--use-angle=swiftshader", "--enable-unsafe-swiftshader", "--disable-gpu-compositing"];
    child = spawn(browser, ["--headless=new", "--no-first-run", "--no-default-browser-check",
      "--disable-background-networking", "--disable-extensions", ...graphics,
      "--remote-debugging-port=0", "--user-data-dir="+profile, "about:blank"],
      {stdio:["ignore","ignore","pipe"], windowsHide:true});
    child.stderr.on("data", data => { log = (log + data.toString()).slice(-4096); });
    closed = new Promise(resolve => child.once("close", resolve));
    try {
      await new Promise((resolve, reject) => {
        child.once("spawn", resolve);
        child.once("error", reject);
      });
      socket = new WebSocket(await pageUrl(child, profile));
      await new Promise((resolve, reject) => {
        socket.onopen = resolve;
        socket.onerror = () => reject(Error("无法连接本次测试浏览器"));
      });
    } catch (error) {
      throw Error(error.message + "\n" + log, {cause:error});
    }
    session = connect(socket);
    return await run(session);
  } finally {
    if (session) await Promise.race([session.cdp("Browser.close").catch(()=>{}), delay(2000, null, {ref:false})]);
    socket?.close();
    if (child?.pid) {
      await Promise.race([closed, delay(1500, null, {ref:false})]);
      if (child.exitCode === null && !child.signalCode) child.kill();
    }
    server.close();
    server.closeAllConnections?.();
    // 递归清理前核实最终路径，不跟随替换后的链接。
    assert.equal(fs.realpathSync(profile), profile);
    assert.equal(path.dirname(profile), base);
    assert.ok(path.basename(profile).startsWith(prefix));
    fs.rmSync(profile, {recursive:true, force:true, maxRetries:10, retryDelay:200});
  }
};
