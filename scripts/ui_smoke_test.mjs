#!/usr/bin/env node
/*
 * Real-browser smoke test for the S100 workbench.
 *
 * It launches a Chromium-family browser headless with the DevTools protocol,
 * loads the page, and drives it like a person would: opens the tabs, zooms the
 * topology canvas with the wheel, drops a node in the middle of the map, and
 * reads the diagnostics panel.  Nothing is saved to the board and no motion is
 * commanded, because the node lives only in page memory until "save" is hit.
 *
 * Usage:
 *   node scripts/ui_smoke_test.mjs [--url http://192.168.100.1:8088]
 *       [--browser "C:\\path\\to\\msedge.exe"] [--screenshot out.png]
 *
 * Exit code 0 means every check passed.
 */

import { spawn } from "node:child_process";
import fs from "node:fs";
import os from "node:os";
import path from "node:path";
import { setTimeout as sleep } from "node:timers/promises";

const args = process.argv.slice(2);
function argOf(name, fallback) {
  const index = args.indexOf(name);
  return index >= 0 && args[index + 1] ? args[index + 1] : fallback;
}

const URL_BASE = argOf("--url", "http://192.168.100.1:8088").replace(/\/$/, "");
const BROWSER = argOf("--browser", [
  "C:/Program Files (x86)/Microsoft/Edge/Application/msedge.exe",
  "C:/Program Files/Microsoft/Edge/Application/msedge.exe",
  "C:/Program Files/Google/Chrome/Application/chrome.exe",
  "C:/Program Files (x86)/Google/Chrome/Application/chrome.exe",
].find((candidate) => fs.existsSync(candidate)) || "msedge");
const SCREENSHOT = argOf("--screenshot", "");
const DEBUG_PORT = 9333 + Math.floor(Math.random() * 200);
const PROFILE_DIR = fs.mkdtempSync(path.join(os.tmpdir(), "s100-ui-"));

let passed = 0;
let failed = 0;
function check(label, ok, detail = "") {
  if (ok) {
    passed += 1;
    console.log(`PASS ${label}`);
  } else {
    failed += 1;
    console.log(`FAIL ${label} ${detail}`);
  }
}

async function fetchActiveMap() {
  try {
    const response = await fetch(`${URL_BASE}/api/v1/maps`);
    const payload = await response.json();
    return payload.active || null;
  } catch (error) {
    return null;
  }
}

async function fetchMapSize(active) {
  try {
    const response = await fetch(
      `${URL_BASE}/api/v1/maps/${active.id}/${active.revision}/image`);
    const bytes = new Uint8Array(await response.arrayBuffer());
    const header = new TextDecoder().decode(bytes.slice(0, 40));
    const tokens = header.split(/\s+/);
    return { width: Number(tokens[1]), height: Number(tokens[2]) };
  } catch (error) {
    return null;
  }
}

async function fetchVisualClients() {
  try {
    const response = await fetch(`${URL_BASE}/api/v1/diagnostics`);
    if (!response.ok) return null;
    const payload = await response.json();
    return payload.visual || null;
  } catch (error) {
    return null;
  }
}

async function fetchBoardStatus() {
  try {
    const response = await fetch(`${URL_BASE}/api/v1/status`);
    if (!response.ok) return null;
    return await response.json();
  } catch (error) {
    return null;
  }
}

function parseGraphInfo(text) {
  const match = /(\d+) 节点 \/ (\d+) 边/.exec(text || "");
  return match
    ? { nodes: Number(match[1]), edges: Number(match[2]) }
    : { nodes: 0, edges: 0 };
}

const browser = spawn(BROWSER, [
  "--headless=new",
  `--remote-debugging-port=${DEBUG_PORT}`,
  `--user-data-dir=${PROFILE_DIR}`,
  "--no-first-run",
  "--no-default-browser-check",
  "--disable-extensions",
  "--window-size=1680,1400",
  "--use-angle=swiftshader",
  "--enable-unsafe-swiftshader",
  URL_BASE,
], { stdio: "ignore" });

async function findTarget() {
  for (let attempt = 0; attempt < 80; attempt += 1) {
    try {
      const response = await fetch(`http://127.0.0.1:${DEBUG_PORT}/json/list`);
      const targets = await response.json();
      const page = targets.find(
        (target) => target.type === "page" && target.url.startsWith(URL_BASE));
      if (page) return page;
    } catch (error) {
      // browser still starting
    }
    await sleep(250);
  }
  throw new Error("browser did not expose a page target");
}

const target = await findTarget();
const socket = new WebSocket(target.webSocketDebuggerUrl);
await new Promise((resolve, reject) => {
  socket.addEventListener("open", resolve, { once: true });
  socket.addEventListener("error", reject, { once: true });
});

let messageId = 0;
const pending = new Map();
const errors = [];
const imageRequests = [];
const visualSockets = [];
const visualClosed = [];
const poseRequests = [];
const socketUrls = new Map();

socket.addEventListener("message", (event) => {
  const message = JSON.parse(event.data);
  if (message.id && pending.has(message.id)) {
    pending.get(message.id)(message);
    pending.delete(message.id);
    return;
  }
  if (message.method === "Runtime.exceptionThrown") {
    errors.push(
      message.params.exceptionDetails?.exception?.description
      || message.params.exceptionDetails?.text
      || "exception");
  }
  if (message.method === "Log.entryAdded"
      && message.params.entry.level === "error") {
    errors.push(message.params.entry.text);
  }
  if (message.method === "Network.requestWillBeSent"
      && /\/api\/v1\/maps\/[^/]+\/\d+\/image/.test(message.params.request.url)) {
    imageRequests.push(message.params.request.url);
  }
  if (message.method === "Network.requestWillBeSent"
      && message.params.request.url.includes(
        "/api/v1/localization/initial-pose")) {
    poseRequests.push(message.params.request.url);
  }
  if (message.method === "Network.webSocketCreated") {
    socketUrls.set(message.params.requestId, message.params.url);
    if (message.params.url.includes("/ws/visual")) {
      visualSockets.push(message.params.url);
    }
  }
  if (message.method === "Network.webSocketClosed") {
    const url = socketUrls.get(message.params.requestId) || "";
    if (url.includes("/ws/visual")) visualClosed.push(url);
  }
});

function send(method, params = {}) {
  const id = (messageId += 1);
  socket.send(JSON.stringify({ id, method, params }));
  return new Promise((resolve) => pending.set(id, resolve));
}

async function evaluate(expression) {
  const response = await send("Runtime.evaluate", {
    expression,
    returnByValue: true,
    awaitPromise: true,
  });
  const result = response.result;
  if (result?.exceptionDetails) {
    throw new Error(result.exceptionDetails.text
      || result.exceptionDetails.exception?.description || "evaluate failed");
  }
  return result?.result?.value;
}

async function waitFor(expression, timeoutMs = 20000) {
  const deadline = Date.now() + timeoutMs;
  while (Date.now() < deadline) {
    try {
      if (await evaluate(expression)) return true;
    } catch (error) {
      // page may still be navigating
    }
    await sleep(250);
  }
  return false;
}

try {
  await send("Runtime.enable");
  await send("Log.enable");
  await send("Page.enable");
  await send("Network.enable");
  await send("Page.reload", { ignoreCache: true });

  const ready = await waitFor(
    "document.readyState === 'complete'"
    + " && !!document.querySelector('[data-wb-tab=\"mapping\"]')", 30000);
  check("page loads and workbench renders", ready);
  if (!ready) throw new Error("workbench never rendered");

  const active = await fetchActiveMap();
  await sleep(2500);

  const tabs = await evaluate(
    "document.querySelectorAll('[data-wb-tab]').length");
  check("workbench has four tabs", tabs === 4, `got ${tabs}`);

  const liveLabel = await evaluate(
    "document.getElementById('visualMap')?.textContent || ''");
  const webgl = await evaluate(`(() => {
    try {
      const canvas = document.createElement('canvas');
      return Boolean(canvas.getContext('webgl2') || canvas.getContext('webgl'));
    } catch (error) {
      return false;
    }
  })()`);
  if (!webgl) {
    console.log("SKIP 3D floor check (headless browser has no WebGL)");
  } else {
    check(
      "3D floor follows the active map (not the built-in asset)",
      Boolean(active) && liveLabel.includes(active.id)
        && liveLabel.includes(`r${active.revision}`),
      `label="${liveLabel}" imageRequests=${imageRequests.length}`,
    );
  }
  console.log(`     active map=${active?.id || "none"} r${active?.revision ?? "-"}`);

  await evaluate("document.querySelector('[data-wb-tab=\"topology\"]').click()");
  await sleep(1500);
  const graphInfo = await evaluate(
    "document.getElementById('wbGraphInfo')?.textContent || ''");
  check("topology panel loads a graph", /图 r\d+ · \d+ 节点/.test(graphInfo),
    graphInfo);
  const savedCounts = parseGraphInfo(graphInfo);

  const zoomBefore = await evaluate(
    "document.getElementById('wbZoomLabel')?.textContent || ''");
  await evaluate(`(() => {
    const canvas = document.getElementById('wbGraphCanvas');
    const rect = canvas.getBoundingClientRect();
    canvas.dispatchEvent(new WheelEvent('wheel', {
      deltaY: -120, bubbles: true, cancelable: true,
      clientX: rect.left + rect.width / 2,
      clientY: rect.top + rect.height / 2,
    }));
    return true;
  })()`);
  await sleep(300);
  const zoomAfter = await evaluate(
    "document.getElementById('wbZoomLabel')?.textContent || ''");
  check("wheel zooms the topology map",
    zoomBefore !== zoomAfter, `${zoomBefore} -> ${zoomAfter}`);

  await evaluate("document.getElementById('wbZoomFit').click()");
  await sleep(300);
  const zoomFit = await evaluate(
    "document.getElementById('wbZoomLabel')?.textContent || ''");
  check("fit button restores 100%", zoomFit === "100%", zoomFit);

  await evaluate("document.querySelector('[data-wb-tool=\"add\"]').click()");
  await evaluate(`(() => {
    const canvas = document.getElementById('wbGraphCanvas');
    const rect = canvas.getBoundingClientRect();
    canvas.dispatchEvent(new MouseEvent('click', {
      bubbles: true, cancelable: true,
      clientX: rect.left + rect.width / 2,
      clientY: rect.top + rect.height / 2,
    }));
    return true;
  })()`);
  await sleep(400);
  const nodeForm = await evaluate(`(() => {
    const form = document.getElementById('wbNodeForm');
    return {
      visible: form ? !form.hidden : false,
      x: Number(document.getElementById('wbNodeX').value),
      y: Number(document.getElementById('wbNodeY').value),
    };
  })()`);
  check("click on the canvas adds a node", nodeForm.visible,
    JSON.stringify(nodeForm));
  if (active) {
    const size = await fetchMapSize(active);
    const expectedX = Number(active.origin_x)
      + ((size?.width ?? 400) / 2) * Number(active.resolution);
    const expectedY = Number(active.origin_y)
      + ((size?.height ?? 562) / 2) * Number(active.resolution);
    const close = Math.abs(nodeForm.x - expectedX) < 0.15
      && Math.abs(nodeForm.y - expectedY) < 0.15;
    check(
      "node keeps map-frame coordinates (origin + pixel * resolution)",
      close,
      `got (${nodeForm.x}, ${nodeForm.y}) expected (${expectedX.toFixed(2)}, ${expectedY.toFixed(2)})`,
    );
  }

  // ---- edges: add, select, delete, and node-clearance display ----------
  const baseCounts = parseGraphInfo(await evaluate(
    "document.getElementById('wbGraphInfo').textContent"));
  const clickCanvas = (dx, dy) => `(() => {
    const canvas = document.getElementById('wbGraphCanvas');
    const rect = canvas.getBoundingClientRect();
    canvas.dispatchEvent(new MouseEvent('click', {
      bubbles: true, cancelable: true,
      clientX: rect.left + rect.width / 2 + ${dx},
      clientY: rect.top + rect.height / 2 + ${dy},
    }));
    return true;
  })()`;

  await evaluate("document.querySelector('[data-wb-tool=\"add\"]').click()");
  await evaluate(clickCanvas(140, 0));
  await sleep(300);
  const afterSecond = parseGraphInfo(await evaluate(
    "document.getElementById('wbGraphInfo').textContent"));
  check("a second node can be added",
    afterSecond.nodes === baseCounts.nodes + 1, JSON.stringify(afterSecond));

  await evaluate("document.querySelector('[data-wb-tool=\"connect\"]').click()");
  await evaluate(clickCanvas(0, 0));
  await evaluate(clickCanvas(140, 0));
  await sleep(300);
  const afterEdge = parseGraphInfo(await evaluate(
    "document.getElementById('wbGraphInfo').textContent"));
  check("a directed edge can be added",
    afterEdge.edges === baseCounts.edges + 1, JSON.stringify(afterEdge));

  await evaluate("document.querySelector('[data-wb-tool=\"select\"]').click()");
  await evaluate(clickCanvas(70, 0));
  await sleep(300);
  const edgeForm = await evaluate(`(() => ({
    hidden: document.getElementById('wbEdgeForm').hidden,
    title: document.getElementById('wbInspectorTitle').textContent,
    hint: document.getElementById('wbEdgeHint').textContent,
  }))()`);
  check("an edge can be selected and shows its direction",
    edgeForm.hidden === false && edgeForm.title === "边属性"
      && edgeForm.hint.includes("有向边"), JSON.stringify(edgeForm));

  await evaluate("document.getElementById('wbEdgeDelete').click()");
  await sleep(300);
  const afterEdgeDelete = parseGraphInfo(await evaluate(
    "document.getElementById('wbGraphInfo').textContent"));
  check("deleting the selected edge removes it",
    afterEdgeDelete.edges === baseCounts.edges, JSON.stringify(afterEdgeDelete));
  check("the edge inspector closes",
    (await evaluate("document.getElementById('wbEdgeForm').hidden")) === true);

  await evaluate(clickCanvas(140, 0));
  await sleep(300);
  const clearanceText = await evaluate(
    "document.getElementById('wbNodeClearance').textContent");
  check("a selected node shows its rotation clearance in metres",
    clearanceText.includes("旋转净空") && clearanceText.includes("m"),
    clearanceText);

  await evaluate("document.getElementById('wbNodeDelete').click()");
  await sleep(300);
  const afterNodeDelete = parseGraphInfo(await evaluate(
    "document.getElementById('wbGraphInfo').textContent"));
  const resetHint = await evaluate(
    "document.getElementById('wbNodeHint').textContent");
  check("deleting a node also cleans its edges and resets the inspector",
    afterNodeDelete.nodes === baseCounts.nodes
      && afterNodeDelete.edges === baseCounts.edges
      && resetHint.includes("选择一个节点或边"),
    `${JSON.stringify(afterNodeDelete)} hint=${resetHint}`);

  await evaluate("document.getElementById('wbGraphNew').click()");
  await sleep(200);
  const armedNew = await evaluate(
    "document.getElementById('wbGraphNew').textContent");
  check("new graph asks for a second click",
    armedNew.includes("再点一次"), armedNew);
  await evaluate("document.getElementById('wbGraphNew').click()");
  await sleep(300);
  const cleared = parseGraphInfo(await evaluate(
    "document.getElementById('wbGraphInfo').textContent"));
  check("new graph clears the canvas", cleared.nodes === 0 && cleared.edges === 0,
    JSON.stringify(cleared));
  await evaluate("document.getElementById('wbGraphReload').click()");
  await sleep(1800);
  const reloaded = parseGraphInfo(await evaluate(
    "document.getElementById('wbGraphInfo').textContent"));
  check("reloading restores the saved graph",
    reloaded.nodes === savedCounts.nodes && reloaded.edges === savedCounts.edges,
    `${JSON.stringify(reloaded)} saved=${JSON.stringify(savedCounts)}`);

  // ---- live overlay: one shared /ws/visual, calibration UI -------------
  const boardStatus = await fetchBoardStatus();
  const gate = await evaluate(`(() => ({
    hidden: document.getElementById('wbAlignGate').hidden,
    text: document.getElementById('wbAlignGateText').textContent,
    startHidden: document.getElementById('wbStartLocalization').hidden,
  }))()`);
  if (boardStatus?.mode === "IDLE" && boardStatus.base_available
      && boardStatus.lidar_available) {
    check("topology explains that localization must be started first",
      gate.hidden === false && gate.text.includes("定位未启动")
        && gate.startHidden === false, JSON.stringify(gate));
  } else {
    console.log(`SKIP localization gate banner (mode=${boardStatus?.mode}, `
      + `base=${boardStatus?.base_available}, `
      + `lidar=${boardStatus?.lidar_available})`);
  }

  const legendHidden = await evaluate(
    "document.getElementById('wbCloudLegend')?.hidden ?? true");
  check("overlay legend stays hidden until enabled", legendHidden === true);

  await evaluate("document.getElementById('wbAlignToggle').click()");
  await sleep(1600);
  const overlay = await evaluate(`(() => ({
    legendHidden: document.getElementById('wbCloudLegend').hidden,
    status: document.getElementById('wbCloudStatus').textContent,
    count: document.getElementById('wbCloudCount').textContent,
    socketCount: window.S100Live ? window.S100Live.getStatus().clients : -1,
  }))()`);
  check("live overlay turns on with a legend",
    overlay.legendHidden === false && overlay.socketCount >= 1,
    JSON.stringify(overlay));
  check("overlay reports a real stream state", overlay.status.length > 0,
    overlay.status);
  check("3D and topology share exactly one /ws/visual socket",
    visualSockets.length === 1, `${visualSockets.length} sockets`);

  const clients = await fetchVisualClients();
  if (clients) {
    check("board sees exactly one visual client",
      clients.clients === 1 && clients.scan_clients === 1,
      JSON.stringify(clients));
  } else {
    console.log("SKIP board-side visual client check (diagnostics unreadable)");
  }

  await evaluate(`(() => {
    const select = document.getElementById('wbCloudDensity');
    select.value = 'half';
    select.dispatchEvent(new Event('change', { bubbles: true }));
    select.value = 'full';
    select.dispatchEvent(new Event('change', { bubbles: true }));
    return true;
  })()`);
  const densityLabel = await evaluate(
    "document.getElementById('wbCloudCount').textContent");
  check("density switch redraws the cloud label",
    densityLabel.includes('全量'), densityLabel);

  await evaluate("document.getElementById('wbPoseMode').click()");
  await sleep(400);
  const armed = await evaluate(`(() => ({
    hintHidden: document.getElementById('wbAlignHint').hidden,
    hintText: document.getElementById('wbAlignHint').textContent,
    selectTool: document.querySelector('[data-wb-tool="select"]').classList.contains('is-selected'),
    poseSelected: document.getElementById('wbPoseMode').classList.contains('is-selected'),
  }))()`);
  check("pose mode arms the drag gesture and switches to select",
    armed.hintHidden === false && armed.selectTool && armed.poseSelected,
    JSON.stringify(armed));

  await evaluate(
    "document.getElementById('wbGraphCanvas').scrollIntoView({ block: 'center' })");
  await sleep(300);
  const rect = await evaluate(`(() => {
    const r = document.getElementById('wbGraphCanvas').getBoundingClientRect();
    return { x: r.left + r.width / 2, y: r.top + r.height / 2 };
  })()`);
  await send("Input.dispatchMouseEvent", {
    type: "mousePressed", x: rect.x, y: rect.y, button: "left", clickCount: 1,
  });
  await send("Input.dispatchMouseEvent", {
    type: "mouseMoved", x: rect.x + 90, y: rect.y,
    button: "left", buttons: 1,
  });
  await send("Input.dispatchMouseEvent", {
    type: "mouseReleased", x: rect.x + 90, y: rect.y,
    button: "left", clickCount: 1,
  });
  await sleep(400);
  const confirm = await evaluate(`(() => ({
    hidden: document.getElementById('wbPoseConfirm').hidden,
    text: document.getElementById('wbPoseText').textContent,
  }))()`);
  check("drag produces an initial-pose confirmation with yaw",
    confirm.hidden === false && confirm.text.includes('设置到')
      && confirm.text.includes('°'), JSON.stringify(confirm));

  if (boardStatus?.mode === "IDLE") {
    await evaluate("document.getElementById('wbPoseApply').click()");
    await sleep(600);
    const blocked = await evaluate(`(() => ({
      errorHidden: document.getElementById('wbPoseError').hidden,
      error: document.getElementById('wbPoseError').textContent,
      confirmHidden: document.getElementById('wbPoseConfirm').hidden,
    }))()`);
    check("a blocked confirm explains why inline",
      blocked.errorHidden === false && blocked.confirmHidden === false
        && /定位|AMCL|雷达/.test(blocked.error), JSON.stringify(blocked));
    check("a blocked confirm sends no initial-pose request",
      poseRequests.length === 0, `${poseRequests.length} requests`);
  } else {
    console.log("SKIP blocked-confirm check (localization already running)");
  }

  await evaluate("document.getElementById('wbPoseCancel').click()");
  await sleep(300);
  const cancelled = await evaluate(
    "document.getElementById('wbPoseConfirm').hidden");
  check("cancel closes the confirmation without sending a pose",
    cancelled === true && poseRequests.length === 0,
    `hidden=${cancelled} requests=${poseRequests.length}`);

  await evaluate("document.querySelector('[data-wb-tab=\"diagnostics\"]').click()");
  await sleep(2000);
  const diagnosticsText = await evaluate(
    "document.getElementById('wbResources')?.textContent || ''");
  check("diagnostics shows board resources and gate state",
    diagnosticsText.includes("运行时长")
    && diagnosticsText.includes("活动地图")
    && diagnosticsText.includes("定位门控")
    && (!active || diagnosticsText.includes(active.id)),
    diagnosticsText.split("\n").slice(0, 3).join(" | "));

  check("no uncaught frontend errors", errors.length === 0,
    errors.slice(0, 3).join(" | "));

  // ---- release path: no subscriber must mean no board-side client -----
  await evaluate("document.getElementById('wbAlignToggle').click()");
  await evaluate("document.getElementById('visualPause').click()");
  await sleep(1400);
  const released = await fetchVisualClients();
  if (released) {
    check("disabling the overlay and pausing 3D releases the board client",
      released.clients === 0 && released.scan_clients === 0,
      JSON.stringify(released));
  } else {
    check("visual socket closes when nothing subscribes",
      visualClosed.length >= 1, `${visualClosed.length} closed`);
  }
  check("no extra /ws/visual socket was ever opened",
    visualSockets.length === 1, `${visualSockets.length} sockets`);

  // Restore for the screenshot: resume 3D and re-enable the overlay.
  await evaluate("document.getElementById('visualPause').click()");
  await evaluate("document.getElementById('wbAlignToggle').click()");
  await sleep(1400);
  const restored = await fetchVisualClients();
  if (restored) {
    check("overlay reconnects with a single client after resume",
      restored.clients === 1, JSON.stringify(restored));
  }

  if (SCREENSHOT) {
    await evaluate("document.querySelector('[data-wb-tab=\"topology\"]').click()");
    await sleep(500);
    await evaluate(
      "document.getElementById('wbGraphCanvas')"
      + ".scrollIntoView({ block: 'center' })");
    await sleep(800);
    const shot = await send("Page.captureScreenshot", { format: "png" });
    fs.writeFileSync(SCREENSHOT, Buffer.from(shot.result.data, "base64"));
    console.log(`     screenshot: ${SCREENSHOT}`);
  }
} catch (error) {
  failed += 1;
  console.log(`FAIL harness error: ${error.message}`);
} finally {
  console.log(`\n${passed} passed, ${failed} failed`);
  try {
    socket.close();
  } catch (error) {
    // ignore
  }
  browser.kill();
  await sleep(500);
  process.exit(failed === 0 ? 0 : 1);
}
