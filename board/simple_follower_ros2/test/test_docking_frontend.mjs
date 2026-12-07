/* DOM behavior tests; jsdom is a development-only dependency, never shipped.
 *
 * Run against the localhost fixture (test/docking_ui_fixture.py).  Plan 123
 * C03/C12 coverage: the conveyor editor must keep row identity, focus, caret
 * and typed drafts across the 1 Hz poll and pushed status updates, and may only
 * replace the draft with server data when the operator has no unsaved edits.
 */
import assert from 'node:assert/strict';
import fs from 'node:fs';
import { createRequire } from 'node:module';
import { setTimeout as sleep } from 'node:timers/promises';
const require = createRequire(import.meta.url);
const { JSDOM } = require(process.env.JSDOM_PATH || 'jsdom');
const source = fs.readFileSync(new URL('../simple_follower_ros2/web/docking.js', import.meta.url), 'utf8');
const fixture = 'http://127.0.0.1:18088';
const data = await (await fetch(`${fixture}/api/v1/docking`)).json();

const CONVEYOR_SAVED = {
  schema: 's100.conveyor-task/1',
  steps: [
    { action: 'backward', unit: 'seconds', value: 3 },
    { action: 'stop', unit: 'seconds', value: 3 },
    { action: 'forward', unit: 'seconds', value: 3 },
  ],
};
function conveyorStatus(overrides = {}) {
  return {
    available: true, reason: '', outputs: {},
    interlock: null,
    task: { active: false, index: 0, count: 0 },
    manual_active: false, operation: null, operations: [],
    ...overrides,
  };
}

const dom = new JSDOM('<div data-app-panel="docking"><section id="dockingPage" hidden></section></div>', {
  url: fixture, pretendToBeVisual: true, runScripts: 'outside-only',
});
const w = dom.window, doc = w.document;
const requests = [], post = [], putSaves = [];
let cameraOkay = true, applied = false, saveGate = null, conveyorGate = null, dockingReport = null;
let conveyorConfig = structuredClone(CONVEYOR_SAVED);
let conveyorLive = conveyorStatus();
w.S100_AUTH = { role: 'admin' };
w.URL.createObjectURL = () => 'blob:fixture'; w.URL.revokeObjectURL = () => {};
w.confirm = () => true;
w.fetch = async path => {
  requests.push(path);
  return { ok: cameraOkay, status: 503, blob: async () => new w.Blob(['jpeg']) };
};
w.s100Api = async (path, options = {}) => {
  const method = options.method || 'GET';
  if (path === '/api/v1/docking/report' && method === 'GET') return structuredClone(dockingReport);
  if (path === '/api/v1/conveyor/task') {
    if (method === 'PUT') {
      putSaves.push(structuredClone(options.body));
      if (saveGate) { const gate = saveGate; saveGate = null; await gate.promise; }
      conveyorConfig = structuredClone(options.body);
      return { ok: true, config: structuredClone(conveyorConfig) };
    }
    if (conveyorGate) { const gate = conveyorGate; conveyorGate = null; await gate.promise; }
    return structuredClone({ ok: true, config: conveyorConfig, conveyor: conveyorLive });
  }
  if (method !== 'GET') {
    post.push({ path, body: options.body });
    return { request_id: 'save-1', operation_id: 'op-manual-1' };
  }
  return structuredClone({ ...data, last_request: applied ? 'save-1' : '', runtime_fresh: true });
};
function click(id) { doc.querySelector(`#${id}`).click(); }
function value(name) { return doc.querySelector(`[name="${name}"]`); }
function tab(hidden) {
  doc.querySelector('#dockingPage').hidden = hidden;
  w.dispatchEvent(new w.CustomEvent('s100:page', {
    detail: { page: hidden ? 'map' : 'docking' },
  }));
}
function pushStatus() {
  w.dispatchEvent(new w.CustomEvent('s100:status-update', {
    detail: { status: { state: 'IDLE', estop_active: false, teleop_claimed: false,
      conveyor: conveyorLive } },
  }));
}
function rows() { return [...doc.querySelectorAll('#conveyorSteps li')]; }
function rowAmounts() { return rows().map(row => row.querySelector('input')); }
function deferred() {
  let resolve;
  const promise = new Promise(done => { resolve = done; });
  return { promise, resolve };
}
try {
  w.eval(source);
  assert.equal(requests.length, 0);
  tab(false); await sleep(120);
  assert.equal(doc.querySelectorAll('#dockFields input').length, 33);
  assert.equal(post.length, 0);
  assert.equal(doc.querySelector('#dockStart').disabled, true);
  console.log('PASS open is observe-only and all 33 grouped parameters render');
  value('target_distance').value = '.52';
  value('target_distance').dispatchEvent(new w.Event('input', { bubbles: true }));
  await sleep(1150);
  assert.equal(value('target_distance').value, '.52');
  assert.equal(doc.querySelector('#dockStart').disabled, true);
  console.log('PASS dirty edits survive status refresh and prevent start');
  click('dockSave'); await sleep(80);
  assert.match(doc.querySelector('#dockMessage').textContent, /等待/);
  assert.equal(doc.querySelector('#dockFields').disabled, true);
  applied = true; data.config.target_distance = .52;
  await sleep(1150);
  assert.match(doc.querySelector('#dockMessage').textContent, /已保存并应用/);
  assert.equal(doc.querySelector('#dockFields').disabled, false);
  click('dockConfirm');
  assert.equal(doc.querySelector('#dockStart').disabled, false);
  click('dockConfirm');
  assert.equal(doc.querySelector('#dockStart').disabled, true);
  console.log('PASS save waits for application acknowledgment; motion needs confirmation');
  const originalEntry = data.runtime.entry;
  const nearBlocker = { code: 'TARGET_NEAR_UNVALIDATED', manual_near_override: true };
  data.runtime.entry = { can_start: false, blockers: [nearBlocker] };
  await sleep(1150);
  assert.equal(doc.querySelector('#dockNearOverrideRow').hidden, false);
  click('dockConfirm');
  assert.equal(doc.querySelector('#dockStart').disabled, true);
  click('dockNearOverride');
  assert.equal(doc.querySelector('#dockStart').disabled, false);
  data.runtime.entry.blockers.unshift({ code: 'OBSTACLE' });
  await sleep(1150);
  assert.equal(doc.querySelector('#dockStart').disabled, true);
  assert.equal(doc.querySelector('#dockNearOverride').checked, false);
  data.runtime.entry = originalEntry;
  click('dockConfirm');
  tab(true); await sleep(100); const count = requests.length; await sleep(600);
  assert.equal(requests.length, count);
  assert.equal(doc.querySelector('#dockImage').hidden, true);
  console.log('PASS hidden tab stops preview and discards cached image');

  // ---- Plan 123: conveyor editor -------------------------------------
  tab(false); await sleep(1200);
  assert.equal(rows().length, 3, 'saved 3-step recipe renders');
  assert.deepEqual(rows().map(row => row.querySelector('.conveyor-cell-action select').value),
    ['backward', 'stop', 'forward']);
  console.log('PASS saved conveyor recipe renders as three rows with its actions');

  // Row identity, focus, caret and typed draft survive polls and pushes.
  const row = rows()[1];
  const amount = rowAmounts()[1];
  row.__mark = 'identity';
  amount.focus();
  amount.value = '3.5';
  amount.setSelectionRange(1, 2);
  amount.dispatchEvent(new w.Event('input', { bubbles: true }));
  for (let index = 0; index < 4; index += 1) { pushStatus(); await sleep(420); }
  assert.equal(row.__mark, 'identity');
  assert.equal(rows()[1], row);
  assert.equal(doc.activeElement, amount);
  assert.equal(amount.value, '3.5');
  assert.equal(amount.selectionStart, 1);
  assert.equal(doc.querySelector('#conveyorSave').disabled, false);
  console.log('PASS row identity, focus, caret and typed value survive refreshed status');

  // Intermediate / invalid drafts: never coerced, explained inline.
  amount.value = '0.05'; amount.dispatchEvent(new w.Event('input', { bubbles: true }));
  await sleep(60);
  assert.match(row.querySelector('.conveyor-step-error').textContent, /0.1–60/);
  assert.equal(doc.querySelector('#conveyorSave').disabled, true);
  amount.value = ''; amount.dispatchEvent(new w.Event('input', { bubbles: true }));
  await sleep(60);
  assert.match(row.querySelector('.conveyor-step-error').textContent, /请输入秒数/);
  assert.equal(doc.querySelector('#conveyorSave').disabled, true);
  assert.equal(amount.value, '');
  console.log('PASS empty and out-of-range drafts stay drafts, show inline errors, block save');
  amount.value = '2.5'; amount.dispatchEvent(new w.Event('input', { bubbles: true }));
  await sleep(60);
  assert.equal(doc.querySelector('#conveyorSave').disabled, false);
  assert.match(doc.querySelector('#conveyorEditorMeta').textContent, /有未保存修改/);

  // Save is in flight: editor frozen, no duplicate submit, ack then clean.
  const gate = deferred();
  saveGate = gate;
  click('conveyorSave');
  await sleep(80);
  assert.equal(putSaves.length, 1);
  assert.deepEqual(putSaves[0].steps.map(step => [step.action, step.value]),
    [['backward', 3], ['stop', 2.5], ['forward', 3]]);
  assert.equal(doc.querySelector('#conveyorSave').disabled, true);
  assert.match(doc.querySelector('#conveyorEditorMeta').textContent, /保存中/);
  click('conveyorSave');
  assert.equal(putSaves.length, 1, 'no duplicate PUT while saving');
  gate.resolve();
  await sleep(160);
  assert.match(doc.querySelector('#conveyorMessage').textContent, /已保存并应用/);
  assert.match(doc.querySelector('#conveyorEditorMeta').textContent, /^已保存/);
  console.log('PASS save freezes the editor, blocks duplicates and only then clears dirty');

  // A delayed server answer must not overwrite a newer draft.
  const staleGate = deferred();
  const amountAfterSave = rowAmounts()[1];
  amountAfterSave.value = '7';
  amountAfterSave.dispatchEvent(new w.Event('input', { bubbles: true }));
  conveyorGate = staleGate;
  await sleep(1150);
  staleGate.resolve({ ok: true, config: structuredClone(CONVEYOR_SAVED), conveyor: conveyorLive });
  await sleep(300);
  assert.equal(amountAfterSave.value, '7', 'delayed GET must not clobber the draft');
  assert.match(doc.querySelector('#conveyorEditorMeta').textContent, /有未保存修改/);
  console.log('PASS a delayed config answer never overwrites a newer draft');

  // Save failure keeps the draft and says so.
  const saveApi = w.s100Api;
  w.s100Api = async (path, options = {}) => {
    if (path === '/api/v1/conveyor/task' && (options.method || 'GET') === 'PUT')
      throw new Error('磁盘只读');
    return saveApi(path, options);
  };
  click('conveyorSave');
  await sleep(120);
  assert.match(doc.querySelector('#conveyorMessage').textContent, /保存失败.*磁盘只读/);
  assert.equal(doc.querySelector('#conveyorMessage').dataset.error, '1');
  assert.equal(rowAmounts()[1].value, '7');
  assert.match(doc.querySelector('#conveyorEditorMeta').textContent, /有未保存修改/);
  w.s100Api = saveApi;
  console.log('PASS a failed save keeps the draft and reports an error');

  click('conveyorReload');
  await sleep(1200);
  assert.equal(rowAmounts()[1].value, '2.5', 'reload restores the saved version');
  assert.match(doc.querySelector('#conveyorEditorMeta').textContent, /^已保存/);
  console.log('PASS reload discards the draft and restores the saved recipe');

  // Manual pulse: the 202 is only "submitted"; the verdict comes from the
  // controller operation record under the same id.
  assert.equal(doc.querySelector('#conveyorManualSeconds').max, '60');
  doc.querySelector('#conveyorManualSeconds').value = '60';
  click('conveyorForward');
  await sleep(120);
  const manual = post.filter(item => item.path === '/api/v1/conveyor/manual').pop();
  // Compare as JSON: the body object comes from the jsdom realm.
  assert.equal(JSON.stringify(manual.body), JSON.stringify({ action: 'forward', seconds: 60 }));
  assert.match(doc.querySelector('#conveyorMessage').textContent, /等待控制器执行/);
  conveyorLive = conveyorStatus({ operations: [{
    operation_id: 'op-manual-1', action: 'forward', seconds: 60,
    state: 'rejected', message: '底盘还在移动', age_s: 0.1,
  }] });
  pushStatus();
  assert.match(doc.querySelector('#conveyorMessage').textContent, /被拒绝：底盘还在移动/);
  assert.equal(doc.querySelector('#conveyorMessage').dataset.error, '1');
  console.log('PASS controller rejection is shown against the submitted operation id');

  conveyorLive = conveyorStatus();
  pushStatus();
  click('conveyorStop');
  await sleep(120);
  const stopPost = post.filter(item => item.path === '/api/v1/conveyor/manual').pop();
  assert.equal(JSON.stringify(stopPost.body), JSON.stringify({ action: 'stop' }));
  assert.match(doc.querySelector('#conveyorMessage').textContent, /停止请求已提交（优先执行）/);
  console.log('PASS stop posts the dedicated stop action (never a queued start)');

  // Stale status must not keep claiming the interlock passed.
  conveyorLive = conveyorStatus({ interlock: 'chassis moving' });
  pushStatus();
  assert.match(doc.querySelector('#conveyorInterlock').textContent, /互锁：chassis moving/);
  assert.equal(doc.querySelector('#conveyorForward').disabled, true);
  console.log('PASS a failed interlock disables the pulse buttons and says why');

  // A stale/negative capability snapshot may not block an operator stop.
  conveyorLive = conveyorStatus({ available: false, reason: 'GPIO 未初始化' });
  pushStatus();
  assert.equal(doc.querySelector('#conveyorForward').disabled, true);
  assert.equal(doc.querySelector('#conveyorStop').disabled, false);
  console.log('PASS stop stays available for an operator even when the GPIO status is negative');

  // Zero steps is a valid task with an explicit empty state.
  conveyorConfig = { schema: 's100.conveyor-task/1', steps: [] };
  conveyorLive = conveyorStatus();
  click('conveyorReload');
  await sleep(1200);
  assert.equal(rows().length, 0);
  assert.equal(doc.querySelector('#conveyorEmpty').hidden, false);
  click('conveyorAdd');
  await sleep(60);
  assert.equal(rows().length, 1);
  assert.equal(doc.querySelector('#conveyorEmpty').hidden, true);
  console.log('PASS zero steps shows the empty state and can be rebuilt');

  w.S100_AUTH.role = 'viewer'; w.dispatchEvent(new w.Event('s100:auth'));
  await sleep(1200);
  assert.equal(doc.querySelector('#dockFields').disabled, true);
  assert.equal(doc.querySelector('#dockStart').disabled, true);
  assert.equal(doc.querySelector('#conveyorForward').disabled, true);
  assert.equal(doc.querySelector('#conveyorAdd').disabled, true);
  const manualPosts = post.filter(item => item.path === '/api/v1/conveyor/manual');
  assert.equal(manualPosts.length, 2);
  assert.equal(JSON.stringify(manualPosts.map(item => item.body)),
    JSON.stringify([{ action: 'forward', seconds: 60 }, { action: 'stop' }]));
  w.S100_AUTH.role = 'admin'; w.dispatchEvent(new w.Event('s100:auth'));
  await sleep(120);
  console.log('PASS failed frames are hidden; viewer cannot edit, start or pulse');

  const refreshPose = async () => {
    w.dispatchEvent(new w.Event('s100:auth'));
    await sleep(60);
  };
  data.config.target_yaw_deg = 6.5;
  data.config.entry_max_yaw_deg = 25;
  data.runtime.sample = { stamp_str: 'before-capture', age: .05, yaw_deg: -9.9,
    lateral: -.0086, distance: .934, range: .934 };
  data.runtime.result = { run_id: 'outside-entry', code: 'OUTSIDE_ENTRY', outcome: 'stopped',
    final_observation: data.runtime.sample, arrival: { axes: {
      yaw_deg: { measured: -9.9, target: 6.5, error: -16.4 },
      lateral: { error: -.0122 },
    } } };
  dockingReport = { run_id: 'outside-entry', config: { ...data.config, entry_max_yaw_deg: 15 },
    events: [{ terminal_pose_control: { quality: 'orientation_jump_wait' } }] };
  await refreshPose();
  assert.match(doc.querySelector('#dockStopDetail').textContent, /偏航 16\.4° \/ 15\.0°（超限）.*视觉角度跳变/);
  assert.match(doc.querySelector('#dockEntryDelta').textContent, /偏航 16\.4° \/ 25\.0°；/);
  const writesBeforeCapture = post.length + putSaves.length;
  click('dockSamplePose'); await sleep(60);
  assert.match(doc.querySelector('#dockSampleResult').textContent, /0\/5/);
  for (const [index, yaw] of [-9.9, -6, 10.8, 7.4, -10.3].entries()) {
    Object.assign(data.runtime.sample, { stamp_str: `sample-${index}`, yaw_deg: yaw });
    if (index === 0) {
      data.runtime.sample.age = 2;
      await refreshPose();
      assert.match(doc.querySelector('#dockSampleResult').textContent, /0\/5/);
      data.runtime.sample.age = .05;
    }
    await refreshPose();
  }
  assert.match(doc.querySelector('#dockSampleResult').textContent, /5 个观测：实测偏航 -10\.3 至 10\.8°/);
  assert.equal(post.length + putSaves.length, writesBeforeCapture);
  click('dockSamplePose'); await sleep(60);
  tab(true);
  assert.match(doc.querySelector('#dockSampleResult').textContent, /采样中止/);
  tab(false); await refreshPose();
  console.log('PASS outside-entry diagnostics use the stopped run config; stationary sampling is read-only, ignores stale and repeated observations, and stops on exit');

  w.s100Api = async () => new Promise(() => {});
  await sleep(4600);
  assert.equal(doc.querySelector('#dockStart').disabled, true);
  assert.match(doc.querySelector('#dockReadiness').textContent, /失联/);
  assert.equal(doc.querySelector('#dockDistance').textContent, '—');
  assert.match(doc.querySelector('#conveyorState').textContent, /状态未知/);
  console.log('PASS hung status request invalidates telemetry and conveyor status');
} finally { w.close(); }

// A fast click can reveal the docking page before docking.js executes.
const early = new JSDOM('<div data-app-panel="docking"><section id="dockingPage"></section></div>', {
  url: fixture, pretendToBeVisual: true, runScripts: 'outside-only',
});
let earlyFrames = 0;
try {
  const e = early.window;
  e.S100_AUTH = {role: 'admin'};
  e.URL.createObjectURL = () => 'blob:fixture'; e.URL.revokeObjectURL = () => {};
  e.s100Api = async path => (path === '/api/v1/conveyor/task'
    ? { ok: true, config: { steps: [] }, conveyor: conveyorStatus() }
    : structuredClone(data));
  e.fetch = async () => {earlyFrames++; return {ok:true, blob:async()=>new e.Blob(['jpeg'])};};
  e.eval(source);
  await sleep(50);
  assert.ok(earlyFrames > 0);
  assert.equal(e.document.querySelector('#dockImage').hidden, false);
  console.log('PASS tab opened before script initialization starts preview');
} finally { early.window.close(); }
