/* DOM behavior tests; jsdom is a development-only dependency, never shipped. */
import assert from 'node:assert/strict';
import fs from 'node:fs';
import { createRequire } from 'node:module';
import { setTimeout as sleep } from 'node:timers/promises';
const require = createRequire(import.meta.url);
const { JSDOM } = require(process.env.JSDOM_PATH || 'jsdom');
const source = fs.readFileSync(new URL('../simple_follower_ros2/web/docking.js', import.meta.url), 'utf8');
const data = await (await fetch('http://127.0.0.1:18088/api/v1/docking')).json();
const dom = new JSDOM('<div data-app-panel="docking"><section id="dockingPage" hidden></section></div>', {
  url: 'http://127.0.0.1:18088', pretendToBeVisual: true, runScripts: 'outside-only',
});
const w = dom.window, doc = w.document;
const requests = [], post = [];
let cameraOkay = true, applied = false;
w.S100_AUTH = { role: 'admin' };
w.URL.createObjectURL = () => 'blob:fixture'; w.URL.revokeObjectURL = () => {};
w.confirm = () => true;
w.fetch = async path => {
  requests.push(path);
  return { ok: cameraOkay, status: 503, blob: async () => new w.Blob(['jpeg']) };
};
w.s100Api = async (path, options = {}) => {
  if (options.method && options.method !== 'GET') {
    post.push({ path, body: options.body });
    return { request_id: 'save-1' };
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
try {
  w.eval(source);
  assert.equal(requests.length, 0);
  tab(false); await sleep(60);
  assert.equal(doc.querySelectorAll('#dockFields input').length, 29);
  assert.equal(post.length, 0);
  assert.equal(doc.querySelector('#dockStart').disabled, true);
  console.log('PASS open is observe-only and all 29 grouped parameters render');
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
  tab(true); await sleep(100); const count = requests.length; await sleep(600);
  assert.equal(requests.length, count);
  assert.equal(doc.querySelector('#dockImage').hidden, true);
  console.log('PASS hidden tab stops preview and discards cached image');
  cameraOkay = false; tab(false); await sleep(80);
  assert.equal(doc.querySelector('#dockImage').hidden, true);
  assert.match(doc.querySelector('#dockCameraHint').textContent, /等待/);
  w.S100_AUTH.role = 'viewer'; w.dispatchEvent(new w.Event('s100:auth'));
  assert.equal(doc.querySelector('#dockFields').disabled, true);
  assert.equal(doc.querySelector('#dockStart').disabled, true);
  assert.deepEqual(post.map(r => r.path), ['/api/v1/docking/config']);
  console.log('PASS failed frames are hidden; viewer cannot edit or start; no motion requests');
  w.S100_AUTH.role = 'admin';
  w.s100Api = async () => new Promise(() => {});
  await sleep(3300);
  assert.equal(doc.querySelector('#dockStart').disabled, true);
  assert.match(doc.querySelector('#dockReadiness').textContent, /失联/);
  assert.equal(doc.querySelector('#dockDistance').textContent, '—');
  console.log('PASS hung status request invalidates telemetry and start controls');
} finally { w.close(); }

// A fast click can reveal the docking page before docking.js executes.
const early = new JSDOM('<div data-app-panel="docking"><section id="dockingPage"></section></div>', {
  url: 'http://127.0.0.1:18088', pretendToBeVisual: true, runScripts: 'outside-only',
});
let earlyFrames = 0;
try {
  const e = early.window;
  e.S100_AUTH = {role: 'admin'};
  e.URL.createObjectURL = () => 'blob:fixture'; e.URL.revokeObjectURL = () => {};
  e.s100Api = async () => structuredClone(data);
  e.fetch = async () => {earlyFrames++; return {ok:true, blob:async()=>new e.Blob(['jpeg'])};};
  e.eval(source);
  await sleep(50);
  assert.ok(earlyFrames > 0);
  assert.equal(e.document.querySelector('#dockImage').hidden, false);
  console.log('PASS tab opened before script initialization starts preview');
} finally { early.window.close(); }
