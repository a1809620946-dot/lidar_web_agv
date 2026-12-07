/* Run against the localhost docking_ui_fixture.py only. Never contacts a robot. */
import assert from "node:assert/strict";
import { spawn } from "node:child_process";
import fs from "node:fs";
import os from "node:os";
import path from "node:path";
import { setTimeout as sleep } from "node:timers/promises";

const base = "http://127.0.0.1:18088";
const browserPath = ["C:/Program Files (x86)/Microsoft/Edge/Application/msedge.exe",
  "C:/Program Files/Microsoft/Edge/Application/msedge.exe",
  "C:/Program Files/Google/Chrome/Application/chrome.exe"].find(fs.existsSync);
assert.ok(browserPath, "Chromium browser required");
const profile = fs.mkdtempSync(path.join(os.tmpdir(), "s100-dock-ui-"));
const port = 9500 + Math.floor(Math.random() * 300);
const browser = spawn(browserPath, ["--headless=new", `--remote-debugging-port=${port}`,
  `--user-data-dir=${profile}`, "--no-first-run", "--no-default-browser-check",
  "--disable-extensions", "--use-angle=swiftshader", "--enable-unsafe-swiftshader",
  "--window-size=1440,1200", base], { stdio: "ignore", windowsHide: true });
let socket, counter = 0, cameraCount = 0;
const waiting = new Map(), errors = [];
function send(method, params = {}) {
  const id = ++counter;
  return new Promise((resolve, reject) => {
    const timer = setTimeout(() => { waiting.delete(id); reject(new Error(`CDP timeout: ${method}`)); }, 15000);
    waiting.set(id, result => { clearTimeout(timer); result.error ? reject(new Error(JSON.stringify(result.error))) : resolve(result.result); });
    socket.send(JSON.stringify({ id, method, params }));
  });
}
async function evaluate(expression) {
  const data = await send("Runtime.evaluate", { expression, returnByValue: true, awaitPromise: true });
  if (data.exceptionDetails) throw new Error(JSON.stringify(data.exceptionDetails));
  return data.result?.value;
}
async function until(expression) {
  for (let i = 0; i < 60; i++) { if (await evaluate(expression)) return; await sleep(200); }
  throw new Error(`timeout: ${expression}`);
}
function pass(label) { console.log(`PASS ${label}`); }
try {
  let target;
  for (let i = 0; i < 60 && !target; i++) {
    try { target = (await (await fetch(`http://127.0.0.1:${port}/json/list`)).json()).find(t => t.type === "page"); } catch {}
    if (!target) await sleep(200);
  }
  assert.ok(target, "browser target");
  socket = new WebSocket(target.webSocketDebuggerUrl);
  await new Promise((resolve, reject) => { socket.addEventListener("open", resolve, { once: true }); socket.addEventListener("error", reject, { once: true }); });
  socket.addEventListener("message", event => {
    const message = JSON.parse(event.data);
    if (waiting.has(message.id)) { waiting.get(message.id)(message); waiting.delete(message.id); }
    if (message.method === "Runtime.exceptionThrown") errors.push(message.params.exceptionDetails);
    if (message.method === "Network.requestWillBeSent" && message.params.request.url.includes("/docking/camera.jpg")) cameraCount++;
    if (message.method === "Page.javascriptDialogOpening") send("Page.handleJavaScriptDialog", { accept: true });
  });
  await send("Runtime.enable"); await send("Network.enable"); await send("Page.enable");
  await send("Page.reload", { ignoreCache: true });
  await until(`document.querySelector('[data-wb-tab="docking"]')`);
  await evaluate(`document.querySelector('[data-wb-tab="docking"]').click()`);
  await until(`document.querySelector('#dockFields input') && !document.querySelector('#dockFields').disabled`);
  assert.equal(await evaluate(`document.querySelectorAll('#dockFields input').length`), 28);
  assert.equal(await evaluate(`document.querySelector('#dockStart').disabled`), true);
  assert.equal((await (await fetch(`${base}/fixture-status`)).json()).commands.length, 0);
  pass("tab loads all grouped fields; opening page never starts motion or sensors");
  await until(`!document.querySelector('#dockImage').hidden && document.querySelector('#dockImage').naturalWidth > 0`);
  pass("JPEG preview decodes");
  await until(`document.querySelector('#dockSync').textContent.includes('同一帧')`);
  assert.equal(await evaluate(`document.querySelector('#dockOverlay').hidden`), false);
  pass("overlay is drawn only from the same frame stamp");
  await evaluate(`document.querySelector('[name="target_distance"]').value='0.45'; document.querySelector('[name="target_distance"]').dispatchEvent(new Event('input',{bubbles:true}));`);
  await sleep(2200);
  assert.equal(await evaluate(`document.querySelector('[name="target_distance"]').value`), "0.45");
  assert.equal(await evaluate(`document.querySelector('#dockStart').disabled`), true);
  pass("polling preserves unsaved edits and prevents start");
  await evaluate(`document.querySelector('#dockSave').click()`);
  await until(`document.querySelector('#dockMessage').textContent.includes('参数已保存并应用')`);
  assert.equal((await (await fetch(`${base}/api/v1/docking`)).json()).config.target_distance, .45);
  pass("save waits for controller acknowledgment and persists configuration");
  await evaluate(`document.querySelector('#dockConfirm').click()`);
  await until(`!document.querySelector('#dockStart').disabled`);
  assert.match(await evaluate(`document.querySelector('#dockStartHint').textContent`), /已满足启动条件/);
  await evaluate(`document.querySelector('#dockConfirm').click()`);
  assert.match(await evaluate(`document.querySelector('#dockStartHint').textContent`), /现场确认/);
  pass("disabled start explains the missing confirmation, then enables");
  await evaluate(`document.querySelector('#dockConfirm').click()`);
  await until(`!document.querySelector('#dockStart').disabled`);
  await evaluate(`document.querySelector('#dockStart').click()`);
  await until(`fetch('${base}/fixture-status').then(r => r.json()).then(d => d.commands.includes('docking_start'))`);
  pass("clicking start actually sends a POST docking_start command");
  const shotDir = process.argv[2];
  if (shotDir) {
    fs.mkdirSync(shotDir, { recursive: true });
    await evaluate(`document.querySelector('[data-wb-panel="docking"]').scrollIntoView({block:'start'})`);
    const shot = await send("Page.captureScreenshot", { format: "png" });
    fs.writeFileSync(path.join(shotDir, "docking-desktop.png"), Buffer.from(shot.data, "base64"));
  }
  await evaluate(`document.querySelector('[data-wb-tab="missions"]').click()`);
  await sleep(500); const hiddenCount = cameraCount; await sleep(1400);
  assert.equal(cameraCount, hiddenCount);
  pass("leaving tab stops camera requests");
  await evaluate(`document.querySelector('[data-wb-tab="docking"]').click()`);
  await until(`!document.querySelector('#dockImage').hidden`);
  await fetch(`${base}/fixture-pause`, { method: "POST" });
  await sleep(3300);
  assert.equal(await evaluate(`document.querySelector('#dockImage').hidden`), true);
  assert.equal(await evaluate(`document.querySelector('#dockStart').disabled`), true);
  assert.match(await evaluate(`document.querySelector('#dockReadiness').textContent`), /失联/);
  await fetch(`${base}/fixture-pause`, { method: "POST" });
  pass("stale camera is removed; stale controller prevents start");
  await send("Emulation.setDeviceMetricsOverride", { width: 390, height: 844, deviceScaleFactor: 1, mobile: true });
  await sleep(1400);
  assert.ok(await evaluate(`document.documentElement.scrollWidth <= 390`), "no horizontal overflow on phone");
  if (shotDir) {
    await evaluate(`document.querySelector('[data-wb-panel="docking"]').scrollIntoView({block:'start'})`);
    const shot = await send("Page.captureScreenshot", { format: "png" });
    fs.writeFileSync(path.join(shotDir, "docking-mobile.png"), Buffer.from(shot.data, "base64"));
  }
  pass("mobile layout stays within viewport");
  await evaluate(`window.S100_AUTH.role='viewer'; window.dispatchEvent(new Event('s100:auth'))`);
  assert.equal(await evaluate(`document.querySelector('#dockFields').disabled`), true);
  assert.equal(await evaluate(`document.querySelector('#dockStart').disabled`), true);
  pass("viewer controls are read-only");
  const actions = (await (await fetch(`${base}/fixture-status`)).json()).commands;
  assert.deepEqual(actions, ["docking_config", "docking_start"]);
  assert.deepEqual(errors, []);
  pass("only the explicit config and start commands were sent; no exceptions");
} finally {
  socket?.close(); browser.kill();
}
