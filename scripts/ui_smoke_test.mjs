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
