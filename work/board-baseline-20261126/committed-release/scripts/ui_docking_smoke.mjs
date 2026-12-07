/* Read-only real-browser docking checks. No robot mutation endpoints. */
import assert from 'node:assert/strict';
import {spawn} from 'node:child_process';
import fs from 'node:fs';
import os from 'node:os';
import path from 'node:path';
import {setTimeout as sleep} from 'node:timers/promises';

const args = process.argv.slice(2);
const option = (key, fallback) => args.includes(key) ? args[args.indexOf(key) + 1] : fallback;
const base = option('--url', 'http://192.168.100.1:8088');
const output = option('--output', '');
const browserPath = option('--browser', 'C:/Program Files (x86)/Microsoft/Edge/Application/msedge.exe');
const profile = fs.mkdtempSync(path.join(os.tmpdir(), 's100-dock-check-'));
const port = 9600 + Math.floor(Math.random() * 200);
const browserArgs = ['--headless=new', `--remote-debugging-port=${port}`, `--user-data-dir=${profile}`,
  '--no-first-run', '--no-default-browser-check', '--disable-extensions',
  '--use-angle=swiftshader', '--enable-unsafe-swiftshader', '--window-size=1440,1250', base];
// Some restricted Windows runners cannot create Chromium renderer sandboxes.
// This is opt-in and suitable only for the trusted local AGV page.
if (args.includes('--no-sandbox')) browserArgs.unshift('--no-sandbox');
const browser = spawn(browserPath, browserArgs, {stdio: 'ignore', windowsHide: true});
let socket, counter = 0, cameras = 0;
const pending = new Map(), exceptions = [], mutations = [];
function send(method, params = {}) {
  const id = ++counter;
  return new Promise((resolve, reject) => {
    const timeout = setTimeout(() => { pending.delete(id); reject(new Error(`CDP timeout ${method}`)); }, 15000);
    pending.set(id, message => { clearTimeout(timeout); message.error ? reject(new Error(JSON.stringify(message.error))) : resolve(message.result); });
    socket.send(JSON.stringify({id, method, params}));
  });
}
async function evaluate(expression) {
  const data = await send('Runtime.evaluate', {expression, returnByValue: true, awaitPromise: true});
  if (data.exceptionDetails) throw new Error(JSON.stringify(data.exceptionDetails));
  return data.result?.value;
}
async function until(expression) {
  for (let i = 0; i < 80; i++) { if (await evaluate(expression)) return; await sleep(250); }
  const state = await evaluate(`({visibility:document.visibilityState,panelHidden:document.querySelector('[data-wb-panel="docking"]')?.hidden,camera:document.querySelector('#dockCameraHint')?.textContent,image:document.querySelector('#dockImage')?.outerHTML,resources:performance.getEntriesByType('resource').filter(r=>r.name.includes('/docking/camera.jpg')).slice(-5).map(r=>({duration:r.duration,size:r.transferSize,status:r.responseStatus}))})`);
  throw new Error(`Timed out: ${expression}; ${JSON.stringify(state)}`);
}
try {
  let target;
  for (let i = 0; i < 80 && !target; i++) {
    try { target = (await (await fetch(`http://127.0.0.1:${port}/json/list`)).json()).find(t => t.type === 'page'); } catch {}
    if (!target) await sleep(250);
  }
  assert.ok(target, 'browser target');
  socket = new WebSocket(target.webSocketDebuggerUrl);
  await new Promise((resolve, reject) => {socket.addEventListener('open', resolve, {once: true}); socket.addEventListener('error', reject, {once: true});});
  socket.addEventListener('message', event => {
    const message = JSON.parse(event.data);
    if (pending.has(message.id)) {pending.get(message.id)(message); pending.delete(message.id);}
    if (message.method === 'Runtime.exceptionThrown') exceptions.push(message.params.exceptionDetails);
    if (message.method === 'Network.requestWillBeSent') {
      const request = message.params.request;
      if (request.url.includes('/docking/camera.jpg')) cameras++;
      if (!['GET', 'HEAD', 'OPTIONS'].includes(request.method)) mutations.push(request.url);
    }
  });
  await send('Runtime.enable'); await send('Network.enable'); await send('Page.enable');
  await send('Page.reload', {ignoreCache: true});
  await until(`document.querySelector('[data-wb-tab="docking"]')`);
  await evaluate(`document.querySelector('[data-wb-tab="docking"]').click()`);
  await until(`document.querySelectorAll('#dockFields input').length===17`);
  assert.equal(await evaluate(`document.querySelector('#dockStart').disabled`), true);
  console.log('PASS docking tab: 17 fields and explicit motion confirmation');
  await until(`document.querySelector('#dockImage').naturalWidth>0 && !document.querySelector('#dockImage').hidden`);
  console.log('PASS live camera image decoded');
  const original = await evaluate(`document.querySelector('[name="target_distance"]').value`);
  await evaluate(`document.querySelector('[name="target_distance"]').value='0.455'; document.querySelector('[name="target_distance"]').dispatchEvent(new Event('input',{bubbles:true}))`);
  await sleep(1500);
  assert.equal(await evaluate(`document.querySelector('[name="target_distance"]').value`), '0.455');
  await evaluate(`document.querySelector('[name="target_distance"]').value=${JSON.stringify(original)}; document.querySelector('[name="target_distance"]').dispatchEvent(new Event('input',{bubbles:true}))`);
  console.log('PASS polling retains local unsaved edits (no save performed)');
  if (output) {
    fs.mkdirSync(output, {recursive: true});
    await evaluate(`document.querySelector('[data-wb-panel="docking"]').scrollIntoView({block:'start'})`);
    const shot = await send('Page.captureScreenshot', {format:'png'});
    fs.writeFileSync(path.join(output, 'docking-board-desktop.png'), Buffer.from(shot.data, 'base64'));
  }
  await evaluate(`document.querySelector('[data-wb-tab="missions"]').click()`);
  await sleep(600); const after = cameras; await sleep(1500);
  assert.equal(cameras, after);
  console.log('PASS leaving docking tab stops camera requests');
  await evaluate(`document.querySelector('[data-wb-tab="docking"]').click()`);
  await until(`document.querySelector('#dockImage').naturalWidth>0 && !document.querySelector('#dockImage').hidden`);
  console.log('PASS returning to tab resumes camera');
  await send('Emulation.setDeviceMetricsOverride', {width:390,height:844,deviceScaleFactor:1,mobile:true});
  await sleep(1000);
  const mobileWidth = await evaluate(`({width:document.documentElement.scrollWidth,overflow:[...document.querySelectorAll('body *')].filter(e=>e.getBoundingClientRect().right>391 && e.getBoundingClientRect().width>0).slice(0,15).map(e=>({tag:e.tagName,id:e.id,cls:e.className,right:e.getBoundingClientRect().right}))})`);
  if (output) {
    await evaluate(`document.querySelector('[data-wb-panel="docking"]').scrollIntoView({block:'start'})`);
    const shot = await send('Page.captureScreenshot', {format:'png'});
    fs.writeFileSync(path.join(output, 'docking-board-mobile.png'), Buffer.from(shot.data, 'base64'));
  }
  assert.ok(mobileWidth.width <= 390, JSON.stringify(mobileWidth));
  console.log('PASS phone layout has no horizontal overflow');
  assert.deepEqual(exceptions, []);
  assert.deepEqual(mutations, []);
  console.log('PASS no JavaScript exceptions and no mutation requests');
} finally {
  socket?.close(); browser.kill();
}
