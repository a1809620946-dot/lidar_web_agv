/* Run against the localhost docking_ui_fixture.py only. Never contacts a robot. */
import assert from "node:assert/strict";
import { spawn } from "node:child_process";
import fs from "node:fs";
import os from "node:os";
import path from "node:path";
import { setTimeout as sleep } from "node:timers/promises";

const base = "http://192.168.1.101:8088/#map";
const browserPath = ["C:/Program Files (x86)/Microsoft/Edge/Application/msedge.exe",
  "C:/Program Files/Microsoft/Edge/Application/msedge.exe",
  "C:/Program Files/Google/Chrome/Application/chrome.exe"].find(fs.existsSync);
assert.ok(browserPath, "Chromium browser required");
const profile = fs.mkdtempSync(path.join(os.tmpdir(), "s100-dock-ui-"));
const port = 9500 + Math.floor(Math.random() * 300);
const browser = spawn(browserPath, ["--headless=new", `--remote-debugging-port=${port}`,
  `--user-data-dir=${profile}`, "--no-first-run", "--no-default-browser-check",
  "--disable-extensions", `--ignore-certificate-errors-spki-list=${process.env.S100_CERT_SPKI}`, "--use-angle=swiftshader", "--enable-unsafe-swiftshader",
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

  await until(`window.S100_AUTH?.loaded && document.querySelector('[data-wb-tab="diagnostics"]')`);
  await evaluate(`document.querySelector('[data-wb-tab="diagnostics"]').click()`);
  await until(`!document.querySelector('#wbSyncClock').hidden && !document.querySelector('#wbSyncClock').disabled`);
  try { await evaluate(`document.querySelector('#wbSyncClock').click()`); } catch (error) {
    if (!String(error).includes('context')) throw error;
  }
  await until(`location.protocol === 'https:' && document.querySelector('#wbClockDialog')?.open`);
  assert.equal(await evaluate(`document.querySelector('#wbClockPassword').type`), 'password');
  assert.equal(await evaluate(`document.querySelector('[data-wb-tab="diagnostics"]').classList.contains('is-selected')`), true);
  await evaluate(`document.querySelector('#wbClockCancel').click()`);
  assert.equal(await evaluate(`document.querySelector('#wbClockDialog').open`), false);
  await send('Page.addScriptToEvaluateOnNewDocument', { source: `
    const nativeFetch = window.fetch;
    window.fetch = async function(path, ...args) {
      if (String(path).startsWith('/api/v1/events?')) return new Response(
        JSON.stringify({message:'fixture events unavailable'}), {status:503});
      return nativeFetch.call(this, path, ...args);
    };
  ` });
  await send('Page.navigate', {url:'https://192.168.1.101:8443/?view=clock&recheck=1#map'});
  await until(`location.search.includes('recheck') && document.querySelector('#wbClockDialog')?.open`);
  assert.equal(await evaluate(`document.querySelector('[data-wb-tab="diagnostics"]').classList.contains('is-selected')`), true);
  await evaluate(`(() => {
    document.querySelector('#wbClockPassword').value = 'browser-test-invalid-value';
    document.querySelector('#wbClockForm').requestSubmit();
  })()`);
  await until(`document.querySelector('#wbClockSyncStatus').textContent.includes('板卡管理员密码错误')`);
  assert.equal(await evaluate(`Boolean(document.querySelector('#authOverlay:not([hidden])'))`), false);
  pass('Direct HTTPS opens diagnostics and the password dialog even if events fail; invalid password stays inline');
  pass('HTTP diagnostics opens HTTPS board-password dialog');
} finally {
  socket?.close();
  browser.kill();
}
