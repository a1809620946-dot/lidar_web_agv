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
  // Plan 123: each browser run starts from a clean fixture so the recorded
  // command list only contains what this run really sent.
  await fetch(`${base}/fixture-reset`, { method: "POST" });
  await send("Page.reload", { ignoreCache: true });
  await until(`document.querySelector('[data-app-page="docking"]')`);
  await until(`document.querySelector('#connection').classList.contains('connected')`);
  // Plan 72 §6.1 A: cancel/estop/reset migrated to the unified bar before the
  // old cards were deleted.  An idle car offers e-stop immediately; cancel
  // waits for a task and reset waits for a latched e-stop.
  assert.equal(await evaluate(`document.querySelector('#stopButton').disabled`), false);
  assert.equal(await evaluate(`document.querySelector('#cancelButton').disabled`), true);
  assert.equal(await evaluate(`document.querySelector('#resetButton').disabled`), true);
  pass("unified bar exposes e-stop; cancel/reset stay gated by real state");
  await evaluate(`document.querySelector('[data-app-page="docking"]').click()`);
  await until(`!document.querySelector('#pageDocking').hidden`);
  await until(`document.querySelector('#dockFields input') && !document.querySelector('#dockFields').disabled`);
  assert.equal(await evaluate(`document.querySelectorAll('#dockFields input').length`), 32);
  assert.equal(await evaluate(`document.querySelector('#dockStart').disabled`), true);
  const opened = (await (await fetch(`${base}/fixture-status`)).json()).commands;
  assert.deepEqual(opened.filter((name) => name.startsWith("docking_")), []);
  pass("tab loads all grouped fields; opening page never starts motion or sensors");
  assert.equal(await evaluate(`document.querySelector('#dockFields .dock-group').id`), "dockMechanicalTargets");
  assert.match(await evaluate(`document.querySelector('#dockMechanicalSaved').textContent`), /已保存：距离/);
  await evaluate(`document.querySelector('[name="target_distance"]').value='0.377'; document.querySelector('[name="target_lateral"]').value='0.0036'; document.querySelector('[name="target_yaw_deg"]').value='6.5';`);
  assert.equal(await evaluate(`document.querySelector('#dockForm').checkValidity()`), true);
  await evaluate(`document.querySelector('#dockFindTarget').click()`);
  assert.equal(await evaluate(`document.activeElement.name`), "target_distance");
  assert.match(await evaluate(`document.querySelector('.dock-guide').textContent`), /绑定当前已保存精停配置/);
  await evaluate(`document.querySelector('[name="target_lateral"]').value='0'; document.querySelector('[name="target_yaw_deg"]').value='0';`);
  pass("mechanical target is first, discoverable, and accepts the deployed 0.377/0.0036/6.5 values");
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
  assert.match(await evaluate(`document.querySelector('#dockReadiness').textContent`), /已满足启动条件/);
  await evaluate(`document.querySelector('#dockConfirm').click()`);
  assert.match(await evaluate(`document.querySelector('#dockReadiness').textContent`), /现场确认/);
  pass("disabled start explains the missing confirmation, then enables");
  await evaluate(`document.querySelector('#dockConfirm').click()`);
  await until(`!document.querySelector('#dockStart').disabled`);
  await evaluate(`document.querySelector('#dockStart').click()`);
  await until(`fetch('${base}/fixture-status').then(r => r.json()).then(d => d.commands.includes('docking_start'))`);
  pass("clicking start actually sends a POST docking_start command");
  const shotDir = process.argv[2];
  if (shotDir) {
    fs.mkdirSync(shotDir, { recursive: true });
    await evaluate(`document.querySelector('#dockingPage').scrollIntoView({block:'start'})`);
    const shot = await send("Page.captureScreenshot", { format: "png" });
    fs.writeFileSync(path.join(shotDir, "docking-desktop.png"), Buffer.from(shot.data, "base64"));
  }
  await evaluate(`document.querySelector('[data-app-page="map"]').click()`);
  await sleep(500); const hiddenCount = cameraCount; await sleep(1400);
  assert.equal(cameraCount, hiddenCount);
  pass("leaving the docking page stops camera requests");
  await evaluate(`document.querySelector('[data-app-page="docking"]').click()`);
  await until(`!document.querySelector('#dockImage').hidden`);
  await fetch(`${base}/fixture-pause`, { method: "POST" });
  await sleep(3300);
  assert.equal(await evaluate(`document.querySelector('#dockImage').hidden`), true);
  assert.equal(await evaluate(`document.querySelector('#dockStart').disabled`), true);
  assert.match(await evaluate(`document.querySelector('#dockReadiness').textContent`), /失联/);
  await fetch(`${base}/fixture-pause`, { method: "POST" });
  pass("stale camera is removed; stale controller prevents start");
  // Plan 72 §6.2 B: six segments, and docking success must never look like
  // task success.  The fixture exposes a test-only status setter.
  const setStatus = async (payload) => {
    await fetch(`${base}/fixture-status`, {
      method: "POST", headers: { "Content-Type": "application/json" },
      body: JSON.stringify(payload),
    });
  };
  await setStatus({
    state: "RUNNING", mission_id: "m-p3", mission_kind: "NAV_DOCK",
    target_station: "n2",
    dock_mission: { phase: "DOCK_STOP_CONFIRM", failure: null },
  });
  await until(`!document.querySelector('#dockProgress').hidden`);
  assert.equal(await evaluate(`document.querySelectorAll('#dockProgress .dock-step').length`), 7);
  assert.equal(await evaluate(`document.querySelector('#dockProgress .dock-step.is-current').textContent`), "4 精停停车");
  assert.match(await evaluate(`document.querySelector('#dockProgress').textContent`), /仍待传送带执行与倒车返航/);
  assert.doesNotMatch(await evaluate(`document.querySelector('#dockProgress').textContent`), /整项完成/);
  pass("docking stop-confirm renders 4/7 and explicitly not task-complete");
  // Plan 123 C06: the conveyor stage is a real, separately rendered segment.
  await setStatus({ dock_mission: { phase: "CONVEYOR_TASK", failure: null } });
  await until(`document.querySelector('#dockProgress .dock-step.is-current')?.textContent === '5 传送带执行'`);
  assert.match(await evaluate(`document.querySelector('#dockProgress').textContent`), /完成且输出停止后才会倒车/);
  assert.doesNotMatch(await evaluate(`document.querySelector('#dockProgress').textContent`), /整项完成/);
  pass("conveyor stage renders as 5/7 while the belt task runs");
  // A phase this build does not know must not fall back to "粗导航".
  await setStatus({ dock_mission: { phase: "SOMETHING_NEW", failure: null } });
  await until(`document.querySelector('#dockProgress').textContent.includes('当前阶段无法识别')`);
  assert.equal(await evaluate(`document.querySelectorAll('#dockProgress .dock-step.is-current').length`), 0);
  pass("unknown mission phase is reported instead of silently shown as coarse nav");
  await setStatus({ dock_mission: { phase: "DOCKING", failure: null } });
  await until(`document.querySelector('#dockProgress .dock-step.is-current')?.textContent === '3 精停'`);
  assert.doesNotMatch(await evaluate(`document.querySelector('#dockProgress').textContent`), /整项完成|仍待倒车返航/);
  pass("mid-docking progress does not claim completion");
  await setStatus({ dock_mission: { phase: "FAILED", failure: { code: "DOCK_FAILED", phase: "DOCKING" } } });
  await until(`document.querySelector('#dockProgress .dock-step.is-failed')?.textContent === '3 精停'`);
  assert.match(await evaluate(`document.querySelector('#dockProgress').textContent`), /已中止于精停/);
  pass("failed dock mission marks the broken segment");
  await setStatus({
    state: "SUCCEEDED", mission_id: null, mission_kind: "NAV_DOCK",
    dock_mission: { phase: "AT_DOCK", failure: null },
  });
  await until(`document.querySelector('#dockProgress').textContent.includes('整项完成')`);
  pass("AT_DOCK + SUCCEEDED is the only task-complete rendering");
  await setStatus({
    state: "IDLE", mission_id: null, mission_kind: null,
    target_station: null, dock_mission: null,
  });
  await until(`document.querySelector('#dockProgress').hidden`);
  pass("idle hides the dock progress");
  await send("Emulation.setDeviceMetricsOverride", { width: 390, height: 844, deviceScaleFactor: 1, mobile: true });
  await sleep(1400);
  assert.ok(await evaluate(`document.documentElement.scrollWidth <= 390`), "no horizontal overflow on phone");
  if (shotDir) {
    await evaluate(`document.querySelector('#dockingPage').scrollIntoView({block:'start'})`);
    const shot = await send("Page.captureScreenshot", { format: "png" });
    fs.writeFileSync(path.join(shotDir, "docking-mobile.png"), Buffer.from(shot.data, "base64"));
  }
  pass("mobile layout stays within viewport");
  await send("Emulation.setDeviceMetricsOverride", { width: 1440, height: 1200, deviceScaleFactor: 1, mobile: false });
  await evaluate(`window.S100_AUTH.role='viewer'; window.dispatchEvent(new Event('s100:auth'))`);
  assert.equal(await evaluate(`document.querySelector('#dockFields').disabled`), true);
  assert.equal(await evaluate(`document.querySelector('#dockStart').disabled`), true);
  pass("viewer controls are read-only");
  const dockingActions = (await (await fetch(`${base}/fixture-status`)).json()).commands;
  assert.deepEqual(dockingActions.filter((name) => name.startsWith("docking_")),
    ["docking_config", "docking_start"]);
  pass("the docking flow sent only the explicit config and start commands");

  // ---------------------------------------------------------------------
  // Plan 123: conveyor debugging section.  The fixture owns a simulated
  // conveyor plant (available/interlock/task/outputs); nothing here touches
  // GPIO or a board.
  // ---------------------------------------------------------------------
  const setConveyor = async (payload) => {
    const response = await fetch(`${base}/fixture-conveyor`, {
      method: "POST", headers: { "Content-Type": "application/json" },
      body: JSON.stringify(payload),
    });
    return response.json();
  };
  const putSteps = async (steps) => {
    await fetch(`${base}/api/v1/conveyor/task`, {
      method: "PUT", headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ steps }),
    });
  };
  const startConveyor = async () => {
    await setStatus({ state: "IDLE", mission_id: null, dock_mission: null });
    await fetch(`${base}/fixture-reset`, { method: "POST" });
    await setConveyor({ reset: true });
    await putSteps([]);
    await evaluate(`window.S100_AUTH.role='admin'; window.dispatchEvent(new Event('s100:auth'))`);
    await until(`!document.querySelector('#pageDocking').hidden`);
    await until(`document.querySelector('#conveyorWorkbench') && !document.querySelector('#conveyorAdd').disabled`);
  };

  await startConveyor();
  pass("conveyor section renders and is editable for an idle admin");

  // The exact 3/3/3 recipe the user asked for, then read it back in the editor.
  await putSteps([
    { action: "backward", unit: "seconds", value: 3 },
    { action: "stop", unit: "seconds", value: 3 },
    { action: "forward", unit: "seconds", value: 3 },
  ]);
  await evaluate(`document.querySelector('#conveyorReload').click()`);
  await until(`document.querySelectorAll('#conveyorSteps li').length === 3`);
  assert.deepEqual(
    await evaluate(`[...document.querySelectorAll('#conveyorSteps .conveyor-cell-action select')].map(s => s.value)`),
    ["backward", "stop", "forward"]);
  assert.deepEqual(
    await evaluate(`[...document.querySelectorAll('#conveyorSteps .conveyor-cell-amount input')].map(i => i.value)`),
    ["3", "3", "3"]);
  pass("saved 反转3→停止3→正转3 recipe renders as three editable rows");

  // C03/C12: the editor must survive 1 Hz polls and 5 Hz pushed status.
  await evaluate(`
    const rows = document.querySelectorAll('#conveyorSteps li');
    window.__convRow = rows[1];
    window.__convRow.__mark = 'identity';
    window.__convInput = rows[1].querySelector('input');
    window.__convSelect = rows[1].querySelector('select');
    window.__convInput.focus();
    window.__convInput.value = '3.5';
    window.__convInput.setSelectionRange(1, 2);
    window.__convInput.dispatchEvent(new Event('input', {bubbles:true}));
  `);
  await sleep(3200);
  assert.equal(await evaluate(`window.__convRow.__mark`), "identity");
  assert.equal(await evaluate(`window.__convRow === document.querySelectorAll('#conveyorSteps li')[1]`), true);
  assert.equal(await evaluate(`window.__convInput === document.activeElement`), true);
  assert.equal(await evaluate(`window.__convInput.value`), "3.5");
  assert.equal(await evaluate(`window.__convInput.selectionStart`), 1);
  assert.equal(await evaluate(`window.__convSelect === window.__convRow.querySelector('select')`), true);
  // 3.5 s is a valid *task* step (0.1–60 s): it must not be clamped to 3.
  assert.equal(await evaluate(`document.querySelector('#conveyorSave').disabled`), false);
  pass("row identity, focus, caret and typed value survive polling; 3.5 is not clamped");

  await evaluate(`window.__convInput.value='0.05'; window.__convInput.dispatchEvent(new Event('input',{bubbles:true}))`);
  await sleep(200);
  assert.match(await evaluate(`window.__convRow.querySelector('.conveyor-step-error').textContent`), /0.1–60/);
  assert.equal(await evaluate(`window.__convRow.querySelector('.conveyor-step-error').hidden`), false);
  assert.equal(await evaluate(`document.querySelector('#conveyorSave').disabled`), true);
  pass("out-of-range step duration is explained inline and blocks save");

  await evaluate(`window.__convInput.value=''; window.__convInput.dispatchEvent(new Event('input',{bubbles:true}))`);
  await sleep(200);
  assert.match(await evaluate(`window.__convRow.querySelector('.conveyor-step-error').textContent`), /请输入秒数/);
  assert.equal(await evaluate(`document.querySelector('#conveyorSave').disabled`), true);
  pass("an empty number stays an empty draft and is never coerced to 0");
  await evaluate(`window.__convInput.value='2.5'; window.__convInput.dispatchEvent(new Event('input',{bubbles:true}))`);
  await until(`document.querySelector('#conveyorSave').disabled === false`);
  await evaluate(`document.querySelector('#conveyorSave').click()`);
  await until(`document.querySelector('#conveyorMessage').textContent.includes('已保存并应用')`);
  await until(`document.querySelector('#conveyorEditorMeta').textContent.startsWith('已保存')`);
  const savedTask = (await (await fetch(`${base}/fixture-status`)).json()).conveyor_task;
  assert.deepEqual(savedTask.steps.map((step) => [step.action, step.value]),
    [["backward", 3], ["stop", 2.5], ["forward", 3]]);
  pass("save persists the edited draft and clears the dirty state only after the ack");

  // A native change on the action menu marks the draft dirty; reload discards
  // it only after the (auto-accepted) confirm dialog.
  await evaluate(`
    const select = document.querySelectorAll('#conveyorSteps .conveyor-cell-action select')[2];
    select.value = 'stop';
    select.dispatchEvent(new Event('change', {bubbles:true}));
  `);
  await until(`document.querySelector('#conveyorEditorMeta').textContent.startsWith('有未保存修改')`);
  await evaluate(`document.querySelector('#conveyorReload').click()`);
  await until(`document.querySelector('#conveyorEditorMeta').textContent.startsWith('已保存')`);
  assert.equal(await evaluate(`document.querySelectorAll('#conveyorSteps .conveyor-cell-action select')[2].value`), "forward");
  pass("reload discards an unsaved menu change; the saved recipe is restored");

  // Native action menu across a refresh: open it with a real mouse click, wait
  // through several polls and status pushes, then close it.  A headless run
  // cannot screenshot the OS popup, so the automatable evidence is that the
  // exact <select> node keeps focus and is never rebuilt/closed by a refresh.
  const menuBox = await evaluate(`(() => {
    const select = document.querySelectorAll('#conveyorSteps .conveyor-cell-action select')[0];
    window.__menuSelect = select;
    window.__menuRow = select.closest('li');
    select.__mark = 'menu';
    const rect = select.getBoundingClientRect();
    window.scrollTo(0, window.scrollY + rect.top - 160);
    return { x: rect.left + rect.width / 2, y: rect.top + rect.height / 2 };
  })()`);
  await send("Input.dispatchMouseEvent", { type: "mousePressed", x: menuBox.x, y: menuBox.y, button: "left", clickCount: 1 });
  await send("Input.dispatchMouseEvent", { type: "mouseReleased", x: menuBox.x, y: menuBox.y, button: "left", clickCount: 1 });
  await sleep(3200);
  assert.equal(await evaluate(`window.__menuSelect.__mark`), "menu");
  assert.equal(await evaluate(`window.__menuSelect === document.querySelectorAll('#conveyorSteps .conveyor-cell-action select')[0]`), true);
  assert.equal(await evaluate(`document.activeElement === window.__menuSelect`), true);
  await send("Input.dispatchKeyEvent", { type: "keyDown", key: "Escape", code: "Escape", windowsVirtualKeyCode: 27 });
  await send("Input.dispatchKeyEvent", { type: "keyUp", key: "Escape", code: "Escape", windowsVirtualKeyCode: 27 });
  await sleep(200);
  assert.match(await evaluate(`document.querySelector('#conveyorEditorMeta').textContent`), /已保存/);
  pass("the open action menu survives polling without being rebuilt or committing");

  // Keyboard selection on the focused menu is captured as a draft change.
  await send("Input.dispatchKeyEvent", { type: "keyDown", key: "ArrowDown", code: "ArrowDown", windowsVirtualKeyCode: 40 });
  await send("Input.dispatchKeyEvent", { type: "keyUp", key: "ArrowDown", code: "ArrowDown", windowsVirtualKeyCode: 40 });
  await sleep(300);
  const keyboardValue = await evaluate(`window.__menuSelect.value`);
  if (keyboardValue !== "backward") {
    assert.match(await evaluate(`document.querySelector('#conveyorEditorMeta').textContent`), /有未保存修改/);
    await evaluate(`document.querySelector('#conveyorReload').click()`);
    await until(`document.querySelector('#conveyorEditorMeta').textContent.startsWith('已保存')`);
  }
  pass("keyboard interaction with the native action menu is captured as a draft");

  // Manual pulse: the requested seconds travel to the bus and the verdict is
  // shown from the controller operation record, not from the 202.
  await startConveyor();
  await evaluate(`document.querySelector('#conveyorManualSeconds').value='1.5'`);
  await evaluate(`document.querySelector('#conveyorForward').click()`);
  await until(`fetch('${base}/fixture-status').then(r => r.json()).then(d => d.command_log.some(c => c.action === 'conveyor_manual'))`);
  const manualCommand = (await (await fetch(`${base}/fixture-status`)).json()).command_log
    .filter((item) => item.action === "conveyor_manual").pop();
  assert.equal(manualCommand.value, "forward:1.5");
  await until(`document.querySelector('#conveyorState').textContent.includes('手动动作运行中')`);
  await until(`document.querySelector('#conveyorMessage').textContent.includes('完成')`);
  assert.equal((await (await fetch(`${base}/fixture-status`)).json()).outputs["7"], false);
  pass("manual pulse sends its requested duration and reports the real completion");

  await evaluate(`document.querySelector('#conveyorManualSeconds').value='3'`);
  await evaluate(`document.querySelector('#conveyorForward').click()`);
  await until(`document.querySelector('#conveyorState').textContent.includes('手动动作运行中')`);
  await evaluate(`document.querySelector('#conveyorStop').click()`);
  await until(`fetch('${base}/fixture-status').then(r => r.json()).then(d => d.outputs['7'] === false)`);
  await until(`document.querySelector('#conveyorMessage').textContent.includes('完成')`);
  pass("stop preempts a running manual pulse and the output ends up off");

  await setConveyor({ reject_message: "测试拒绝：互锁样例" });
  await evaluate(`document.querySelector('#conveyorBackward').click()`);
  await until(`document.querySelector('#conveyorMessage').textContent.includes('测试拒绝')`);
  assert.equal(await evaluate(`document.querySelector('#conveyorMessage').dataset.error`), "1");
  await setConveyor({ reject_message: "" });
  pass("a controller rejection is surfaced against the submitted operation");

  await setConveyor({ task: { active: true, index: 1, count: 3 } });
  await until(`document.querySelector('#conveyorState').textContent.includes('自动任务执行中 1/3')`);
  assert.equal(await evaluate(`document.querySelector('#conveyorSave').disabled`), true);
  assert.equal(await evaluate(`document.querySelector('#conveyorForward').disabled`), true);
  await setConveyor({ task: { active: false } });
  pass("a running automatic conveyor task disables editing and manual pulses");

  // Layout matrix: 0/1/20 steps must stay reachable, no clipping or horizontal
  // scrolling, at the sizes and PC zoom levels named by the plan.
  await startConveyor();
  await putSteps(Array.from({ length: 20 }, (_unused, index) => ({
    action: ["backward", "stop", "forward"][index % 3], unit: "seconds", value: 3,
  })));
  await evaluate(`document.querySelector('#conveyorReload').click()`);
  await until(`document.querySelectorAll('#conveyorSteps li').length === 20`);
  const viewports = [
    ["1920x1080", 1920, 1080],
    ["1920-125pct", 1536, 864],
    ["1920-150pct", 1280, 720],
    ["1366x768", 1366, 768],
    ["1280x720", 1280, 720],
    ["1024x768", 1024, 768],
    ["phone-390x844", 390, 844],
  ];
  for (const [label, width, height] of viewports) {
    await send("Emulation.setDeviceMetricsOverride", {
      width, height, deviceScaleFactor: 1, mobile: width < 500,
    });
    await sleep(700);
    assert.ok(await evaluate(`document.documentElement.scrollWidth <= ${width + 1}`),
      `no horizontal overflow at ${label}`);
    const reachable = await evaluate(`(() => {
      const card = document.querySelector('#conveyorWorkbench');
      const last = document.querySelector('#conveyorSteps li:last-child');
      const save = document.querySelector('#conveyorSave');
      const stop = document.querySelector('#conveyorStop');
      if (!card || !last || !save || !stop) return 'missing';
      if (getComputedStyle(card).overflow !== 'visible') return 'clipped';
      last.scrollIntoView({ block: 'center' });
      const lastRect = last.getBoundingClientRect();
      if (!(lastRect.height > 0 && lastRect.bottom <= innerHeight + 1)) return 'last-row';
      save.scrollIntoView({ block: 'center' });
      const saveRect = save.getBoundingClientRect();
      if (!(saveRect.height > 0 && saveRect.top >= -1 && saveRect.bottom <= innerHeight + 1)) return 'save';
      const stopRect = stop.getBoundingClientRect();
      if (!(stopRect.height > 0)) return 'stop';
      return 'ok';
    })()`);
    assert.equal(reachable, "ok", `20-step card must be fully reachable at ${label}`);
    // The unified safety bar is sticky; offset so the captured card is not
    // hidden behind it.
    await evaluate(`document.querySelector('#conveyorWorkbench').scrollIntoView({block:'start'}); window.scrollBy(0, -120)`);
    if (shotDir) {
      const shot = await send("Page.captureScreenshot", { format: "png" });
      fs.writeFileSync(path.join(shotDir, `conveyor-${label}.png`), Buffer.from(shot.data, "base64"));
    }
  }
  pass("20 steps, all actions and no horizontal overflow across 7 viewports/zooms");

  await putSteps([]);
  await evaluate(`document.querySelector('#conveyorReload').click()`);
  await until(`document.querySelectorAll('#conveyorSteps li').length === 0`);
  assert.equal(await evaluate(`document.querySelector('#conveyorEmpty').hidden`), false);
  assert.equal(await evaluate(`document.querySelector('#conveyorSave').disabled`), true);
  await evaluate(`document.querySelector('#conveyorAdd').click()`);
  await until(`document.querySelectorAll('#conveyorSteps li').length === 1`);
  await evaluate(`document.querySelector('#conveyorSteps .conveyor-cell-amount input').value='1'; document.querySelector('#conveyorSteps .conveyor-cell-amount input').dispatchEvent(new Event('input',{bubbles:true}))`);
  await until(`document.querySelector('#conveyorSave').disabled === false`);
  await evaluate(`document.querySelector('#conveyorSave').click()`);
  await until(`document.querySelector('#conveyorMessage').textContent.includes('已保存并应用')`);
  assert.equal((await (await fetch(`${base}/fixture-status`)).json()).conveyor_task.steps.length, 1);
  pass("empty task shows an explicit empty state and can be rebuilt and saved");
  assert.deepEqual(errors, []);
  pass("conveyor flow finished with no page exceptions");
} finally {
  socket?.close(); browser.kill();
}
