/* Plan 50 §10.4: the whole chain from the original task page to the final
 * mission state, against the isolated application instance in
 * line_stop_ui_fixture.py.  Never contacts a robot.
 *
 * What must hold (plan section 10.4):
 *   load capability -> new profile preselected -> pick start/goal -> preview ->
 *   click the original "create" button -> HTTP -> SQLite -> queue -> runner ->
 *   per-node stop -> original terminal state -> history -> export
 * and the frozen row, the queued value, the runtime profile and the page must
 * all agree.  A task that silently falls back to the old law must fail here.
 */

import assert from "node:assert/strict";
import { spawn } from "node:child_process";
import fs from "node:fs";
import os from "node:os";
import path from "node:path";
import test from "node:test";
import { fileURLToPath } from "node:url";
import { setTimeout as sleep } from "node:timers/promises";

const testRoot = path.dirname(fileURLToPath(import.meta.url));
const base = "http://127.0.0.1:18091";
const python = process.env.PYTHON || "python";
const browserPath = [
  "C:/Program Files (x86)/Microsoft/Edge/Application/msedge.exe",
  "C:/Program Files/Microsoft/Edge/Application/msedge.exe",
  "C:/Program Files/Google/Chrome/Application/chrome.exe",
].find(fs.existsSync);

async function waitForFixture() {
  for (let i = 0; i < 150; i++) {
    try {
      const response = await fetch(`${base}/fixture-status`);
      if (response.ok) return await response.json();
    } catch (error) {
      // not up yet
    }
    await sleep(200);
  }
  throw new Error("fixture did not start");
}

test("plan 50: original task page drives a V2 mission to the real terminal state",
     { timeout: 240000 }, async () => {
  assert.ok(browserPath, "a Chromium browser is required for this test");
  const fixture = spawn(python, [path.join(testRoot, "line_stop_ui_fixture.py")], {
    cwd: path.join(testRoot, ".."),
    env: {
      ...process.env,
      STATION_LINE_STOP_V2_ACTIVATE: "1",
      PYTHONPATH: path.join(testRoot, ".."),
      PYTHONUNBUFFERED: "1",
    },
    stdio: "ignore",
    windowsHide: true,
  });
  let browser = null;
  try {
    const status = await waitForFixture();
    assert.equal(status.activated, true, "fixture must be activated");
    assert.equal(status.profiles.ready, true, "fixture must be site-ready");
    assert.equal(status.commands.length, 0, "no command before any click");

    const profile = fs.mkdtempSync(path.join(os.tmpdir(), "s100-plan50-ui-"));
    const port = 9800 + Math.floor(Math.random() * 150);
    browser = spawn(browserPath, [
      "--headless=new", `--remote-debugging-port=${port}`,
      `--user-data-dir=${profile}`, "--no-first-run",
      "--no-default-browser-check", "--disable-extensions",
      "--use-angle=swiftshader", "--enable-unsafe-swiftshader",
      "--window-size=1440,1200", base,
    ], { stdio: "ignore", windowsHide: true });

    let target = null;
    for (let i = 0; i < 150 && !target; i++) {
      try {
        const list = await (await fetch(
          `http://127.0.0.1:${port}/json/list`)).json();
        target = list.find((item) => item.type === "page");
      } catch (error) {
        // devtools not ready
      }
      if (!target) await sleep(200);
    }
    assert.ok(target, "browser target");

    const socket = new WebSocket(target.webSocketDebuggerUrl);
    await new Promise((resolve, reject) => {
      socket.addEventListener("open", resolve, { once: true });
      socket.addEventListener("error", reject, { once: true });
    });
    let counter = 0;
    const waiting = new Map();
    const errors = [];
    const send = (method, params = {}) => {
      const id = ++counter;
      return new Promise((resolve, reject) => {
        const timer = setTimeout(() => {
          waiting.delete(id);
          reject(new Error(`CDP timeout: ${method}`));
        }, 20000);
        waiting.set(id, (result) => {
          clearTimeout(timer);
          if (result.error) reject(new Error(JSON.stringify(result.error)));
          else resolve(result.result);
        });
        socket.send(JSON.stringify({ id, method, params }));
      });
    };
    socket.addEventListener("message", (event) => {
      const message = JSON.parse(event.data);
      if (waiting.has(message.id)) {
        waiting.get(message.id)(message);
        waiting.delete(message.id);
      }
      if (message.method === "Runtime.exceptionThrown") {
        errors.push(message.params.exceptionDetails);
      }
    });
    const evaluate = async (expression) => {
      const data = await send("Runtime.evaluate",
        { expression, returnByValue: true, awaitPromise: true });
      if (data.exceptionDetails) {
        throw new Error(JSON.stringify(data.exceptionDetails));
      }
      return data.result?.value;
    };
    const until = async (expression, tries = 200) => {
      for (let i = 0; i < tries; i++) {
        if (await evaluate(expression)) return;
        await sleep(150);
      }
      throw new Error(`timeout: ${expression}`);
    };
    const fixtureJson = async (url) => (await fetch(`${base}${url}`)).json();

    await send("Runtime.enable");
    await send("Page.enable");
    await send("Page.reload", { ignoreCache: true });
    await until(`document.querySelector('[data-wb-tab="missions"]')`);
    await evaluate(
      `document.querySelector('[data-wb-tab="missions"]').click()`);
    await until(`document.querySelector('#wbExecutionProfile')`);

    // 1. Capability drives the default: activated + site_ready means the new
    //    profile is preselected and the legacy option says what it is not.
    await until(`document.querySelector('#wbExecutionProfile').value === "nav_line_stop_v25"`);
    assert.equal(await evaluate(
      `Array.from(document.querySelector('#wbExecutionProfile').options)
        .find(o => o.value === 'legacy_v1').textContent.includes('未按本版验收')`),
    true);
    assert.equal(await evaluate(
      `document.querySelector('#wbProfileHint').hidden`), false);
    assert.match(await evaluate(
      `document.querySelector('#wbProfileHint').textContent`), /测试配置.*已绑定当前实现/);
    assert.match(await evaluate(
      `document.querySelector('#wbExecutionProfile').selectedOptions[0].textContent`),
    /测试配置/);

    // Exercise V2 explicitly after verifying the V2.5 default.
    await evaluate(`(() => {
      const select = document.querySelector('#wbExecutionProfile');
      select.value = 'nav_line_stop_v2';
      select.dispatchEvent(new Event('change', {bubbles:true}));
    })()`);
    // 2. Pick start/goal and preview from the original buttons.
    await evaluate(`(() => {
      const start = document.querySelector('#wbStartNode');
      start.value = 'n1'; start.dispatchEvent(new Event('change', {bubbles:true}));
      const goal = document.querySelector('#wbGoalNode');
      goal.value = 'n3'; goal.dispatchEvent(new Event('change', {bubbles:true}));
      return true;
    })()`);
    await sleep(300);
    await evaluate(`document.querySelector('#wbPlanRoute').click()`);
    await until(`document.querySelector('#wbPlan').textContent.includes('execution_profile: nav_line_stop_v2')`);
    const planText = await evaluate(
      `document.querySelector('#wbPlan').textContent`);
    assert.match(planText, /guidance_policy: line_capture_v1/);
    assert.match(planText, /arrival_policy: incoming_heading_v2/);
    assert.match(planText, /contract_version: 50\.1/);
    assert.match(planText, /implementation_id: impl-/);
    assert.match(planText, /n2: 0\.0°/);
    assert.match(planText, /n3: 90\.0°/);
    assert.match(planText, /参考点: base_footprint/);
    await evaluate(`(() => {
      document.querySelector('#wbCustomRoute').click();
      document.querySelector('#wbCustomAdd').click();
      document.querySelector('[aria-label="上移终点"]').click();
      const via = document.querySelector('#wbCustomNodes select[aria-label="途经 1"]');
      via.value = 'n2';
      via.dispatchEvent(new Event('change', {bubbles:true}));
      document.querySelector('#wbPlanRoute').click();
    })()`);
    await until(`document.querySelector('#wbPlan').textContent.includes('n1 -> n2 -> n3')`);
    await evaluate(`document.querySelector('[aria-label="上移途经 1"]').click()`);
    assert.match(await evaluate(`document.querySelector('#wbPlan').textContent`), /重新预览/);
    await evaluate(`document.querySelector('#wbCustomRoute').click(); document.querySelector('#wbPlanRoute').click()`);
    await until(`document.querySelector('#wbPlan').textContent.includes('execution_profile: nav_line_stop_v2')`);
    // Plan 52 R1: the page shows the *effective* braking numbers and their source.
    assert.match(planText, /有效制动参数: τ=0\.25 s, a=0\.12 m\/s² · 现场实测/);

    // 3. Create from the original button; the runner must reach SUCCEEDED
    //    through the real store, queue and pilot.
    await evaluate(`document.querySelector('#wbCreateMission').click()`);
    await until(`fetch('${base}/fixture-status')
      .then(r => r.json())
      .then(d => Object.values(d.missions).some(m => m.state === 'SUCCEEDED'))`);
    const after = await fixtureJson("/fixture-status");
    assert.deepEqual(after.errors, []);
    assert.deepEqual(after.commands, ["mission"]);
    const missionId = Object.keys(after.missions)
      .find((key) => after.missions[key].state === "SUCCEEDED");
    const entry = after.missions[missionId];
    assert.equal(entry.profile, "nav_line_stop_v2");
    assert.equal(entry.stop_confirmed, 1);
    assert.deepEqual(entry.node_ids, ["n1", "n2", "n3"]);
    // The runtime really ran the V2 profile for this mission.  ``phase`` is the
    // last controller state seen while it ran; ``state`` is the mission row the
    // production stop chain wrote (the runner never declares success).
    assert.equal(after.runtimes[missionId].state, "SUCCEEDED");
    assert.equal(after.runtimes[missionId].profile, "nav_line_stop_v2");
    assert.equal(after.runtimes[missionId].pilot, "navigation_v3");
    assert.equal(after.runtimes[missionId].arrival_policy,
      "incoming_heading_v2");
    // Plan 52 R8: the production dispatch recorded continuous evidence.
    assert.ok(after.controller.trace.samples_written > 100,
      `trace samples ${after.controller.trace.samples_written}`);
    assert.equal(after.controller.trace.samples_dropped, 0);

    // 4. The frozen row, the exported evidence and the page must agree.
    const frozen = await fixtureJson(`/fixture-mission/${missionId}`);
    const route = frozen.mission.route;
    assert.equal(route.execution_profile, "nav_line_stop_v2");
    assert.equal(route.guidance_policy, "line_capture_v1");
    assert.equal(route.arrival_policy, "incoming_heading_v2");
    assert.equal(route.contract_version, "50.1");
    assert.ok(route.implementation_id.startsWith("impl-"));
    assert.equal(route.points[0].stop_role, "start_anchor");
    assert.equal(route.points[1].yaw_source, "incoming_edge");
    assert.equal(route.points[2].yaw, Math.PI / 2);
    const summary = frozen.evidence.summary;
    assert.equal(summary.nodes_confirmed, 2, "both ordinary nodes confirmed");
    assert.deepEqual(summary.node_stops.map((item) => item.node_id),
      ["n2", "n3"]);
    for (const stop of summary.node_stops) {
      assert.equal(stop.confirmed, true);
      assert.ok(Math.abs(stop.e_lat_m) <= 0.05, `e_lat ${stop.e_lat_m}`);
      assert.ok(Math.abs(stop.e_yaw_deg) <= 3.0, `e_yaw ${stop.e_yaw_deg}`);
    }
    assert.match(await evaluate(`document.querySelector('#wbMissionList').textContent`),
      /路径引导与正向停车 V2/);

    // 5. Changing the goal invalidates the preview; creation must refuse and
    //    the operator's profile must survive.
    const beforeCount = Object.keys(
      (await fixtureJson("/fixture-status")).missions).length;
    await evaluate(`(() => {
      const goal = document.querySelector('#wbGoalNode');
      goal.value = 'n2'; goal.dispatchEvent(new Event('change', {bubbles:true}));
      return true;
    })()`);
    await sleep(200);
    await evaluate(`document.querySelector('#wbPlanRoute').click()`);
    await until(`document.querySelector('#wbPlan').textContent.includes('execution_profile: nav_line_stop_v2')`);
    await evaluate(`(() => {
      const goal = document.querySelector('#wbGoalNode');
      goal.value = 'n3'; goal.dispatchEvent(new Event('change', {bubbles:true}));
      return true;
    })()`);
    await evaluate(`document.querySelector('#wbCreateMission').click()`);
    await until(`/预览/.test(document.querySelector('#wbMessage').textContent)`);
    const afterStale = await fixtureJson("/fixture-status");
    assert.equal(Object.keys(afterStale.missions).length, beforeCount,
      "a stale preview must not create a mission");
    assert.equal(await evaluate(
      `document.querySelector('#wbExecutionProfile').value`),
    "nav_line_stop_v2", "the operator's profile must survive a stale preview");

    // 5b. The server itself refuses a stale hash (defence in depth: the page
    //     guard above is not the contract).
    const stale = await evaluate(`fetch('${base}/api/v1/missions', {
      method: 'POST',
      headers: {'Content-Type': 'application/json'},
      body: JSON.stringify({
        start_node: 'n1', goal_node: 'n3', kind: 'NAV_ONLY',
        execution_profile: 'nav_line_stop_v2',
        preview_route_hash: 'deadbeef'.repeat(8),
        request_id: 'stale-hash-request',
      }),
    }).then(async r => ({status: r.status, body: await r.json()}))`);
    assert.equal(stale.status, 409);
    assert.equal(stale.body.code, "PREVIEW_STALE");

    // 6. Explicit compatibility mode is labelled as not accepted.
    await evaluate(`(() => {
      const select = document.querySelector('#wbExecutionProfile');
      select.value = 'legacy_v1';
      select.dispatchEvent(new Event('change', {bubbles:true}));
      return true;
    })()`);
    // Switching the menu itself must refresh the preview and its identity.
    await until(`document.querySelector('#wbPlan').textContent.includes('execution_profile: legacy_v1')`);
    assert.match(await evaluate(`document.querySelector('#wbPlan').textContent`),
      /未按本版正向停车验收/);
    await evaluate(`document.querySelector('#wbCreateMission').click()`);
    await until(`fetch('${base}/fixture-status')
      .then(r => r.json())
      .then(d => Object.values(d.missions).filter(m => m.state === 'SUCCEEDED').length >= 2)`);
    const legacy = await fixtureJson("/fixture-status");
    const legacyId = Object.keys(legacy.missions)
      .find((key) => legacy.missions[key].profile === "legacy_v1");
    assert.ok(legacyId, "a legacy-labelled mission must exist");
    assert.equal(legacy.runtimes[legacyId].profile, "legacy_v1");
    assert.equal(legacy.runtimes[legacyId].state, "SUCCEEDED");
    assert.equal(legacy.runtimes[legacyId].arrival_policy, null,
      "legacy mode must not run the ordinary arrival policy");

    await evaluate(`(() => {
      const select = document.querySelector('#wbExecutionProfile');
      select.value = 'nav_line_stop_v2';
      select.dispatchEvent(new Event('change', {bubbles:true}));
      return true;
    })()`);
    await until(`document.querySelector('#wbPlan').textContent.includes('execution_profile: nav_line_stop_v2')`);
    assert.match(await evaluate(`document.querySelector('#wbPlan').textContent`),
      /测试配置.*身份已按本次路线绑定/);

    const shotDir = process.argv[2];
    if (shotDir) {
      fs.mkdirSync(shotDir, { recursive: true });
      await evaluate(
        `document.querySelector('[data-wb-panel="missions"]').scrollIntoView({block:'start'})`);
      const shot = await send("Page.captureScreenshot", { format: "png" });
      fs.writeFileSync(path.join(shotDir, "plan50-missions.png"),
        Buffer.from(shot.data, "base64"));
    }
    assert.deepEqual(errors, [], "no page exceptions");
    socket.close();
  } finally {
    browser?.kill();
    fixture.kill();
  }
});
