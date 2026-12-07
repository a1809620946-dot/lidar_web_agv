import assert from "node:assert/strict";
import fs from "node:fs";
import path from "node:path";
import test from "node:test";
import { fileURLToPath } from "node:url";

const testRoot = path.dirname(fileURLToPath(import.meta.url));
const webRoot = path.join(testRoot, "..", "simple_follower_ros2", "web");
const html = fs.readFileSync(path.join(webRoot, "index.html"), "utf8");
const css = fs.readFileSync(path.join(webRoot, "app.css"), "utf8");
const app = fs.readFileSync(path.join(webRoot, "app.js"), "utf8");
const teleop = fs.readFileSync(path.join(webRoot, "teleop.js"), "utf8");
const stationWeb = fs.readFileSync(
  path.join(
    testRoot,
    "..",
    "simple_follower_ros2",
    "web_backend",
    "app.py",
  ),
  "utf8",
);
// Derive the cache-busting version instead of hardcoding it, so bumping the
// assets after a frontend change cannot break this test.
const versionMatches = [...html.matchAll(/\/static\/[\w.-]+\?v=([\w.-]+)/g)]
  .map((match) => match[1]);
const frontendVersion = versionMatches[0] || "";

test("manual controls are outside the Three.js stage", () => {
  const stage = html.indexOf('id="visualStage"');
  const panel = html.indexOf('id="teleopPanel"');
  const visualSectionEnd = html.indexOf("</section>", stage);

  assert.ok(stage >= 0);
  assert.ok(panel > stage);
  assert.ok(panel < visualSectionEnd);
  assert.match(html.slice(stage, panel), /<\/div>\s*<\/div>\s*<div\s*$/);
});

test("manual controls start unavailable and declare output status UI", () => {
  assert.match(html, /id="teleopToggle"[\s\S]*?disabled/);
  assert.match(html, /id="teleopPanel"[\s\S]*?hidden/);
  assert.match(html, /id="teleopOutputBadge"/);
  assert.match(html, /data-teleop-direction="forward"/);
  assert.match(html, /data-teleop-direction="backward"/);
});

test("keyboard capture is panel-scoped and has all release paths", () => {
  assert.match(teleop, /panel\.addEventListener\("keydown"/);
  assert.match(teleop, /panel\.addEventListener\("keyup"/);
  assert.doesNotMatch(teleop, /document\.addEventListener\("keydown"/);
  assert.match(teleop, /window\.addEventListener\("blur"/);
  assert.match(teleop, /visibilitychange/);
  assert.match(teleop, /pointercancel/);
  assert.match(teleop, /lostpointercapture/);
  assert.match(teleop, /pagehide/);
});

test("frontend validates live or dry-run mode and contains no ROS output path", () => {
  assert.match(teleop, /payload\.mode === "live" && payload\.output_enabled === true/);
  assert.match(teleop, /payload\.mode === "dry_run" && payload\.output_enabled === false/);
  assert.match(teleop, /accept_output: true/);
  for (const forbidden of ["cmd_vel", "Twist", "ROSLIB", "publish("]) {
    assert.equal(teleop.includes(forbidden), false);
  }
});

test("module start/stop lock while the teleop lease is held", () => {
  // Plan 72 P3 removed the old A/B/C station buttons, so the navigation guard
  // moved to the module/action layer; the safety buttons must stay reachable.
  assert.match(app, /busy \|\| automationBlockedByTeleop/);
  assert.match(app, /s100:teleop-state/);
  assert.match(teleop, /setAutomationBlocked\(true\)/);
  assert.match(app, /automationBlockedByTeleop \|\| !module\?\.managed/);
  assert.match(teleop, /s100:status-update/);
  assert.doesNotMatch(app, /\b(?:let|const)\s+teleopBlocksAutomation\b/);
  // E-stop / reset must never be gated by the teleop lease.
  assert.doesNotMatch(app, /stopButton\.disabled = [^;]*automationBlockedByTeleop/);
  assert.doesNotMatch(app, /resetButton\.disabled = [^;]*automationBlockedByTeleop/);
});

test("control strip has stable desktop and mobile dimensions", () => {
  assert.match(css, /\.teleop-panel\[hidden\]/);
  assert.match(css, /grid-template-columns: repeat\(3, 52px\)/);
  assert.match(css, /touch-action: none/);
  assert.match(css, /teleop-output-badge\[data-state="live"\]/);
  assert.match(css, /@media \(max-width: 760px\)/);
  assert.match(css, /@media \(max-width: 480px\)/);
});

test("frontend code bypasses stale browser caches without disabling asset caches", () => {
  assert.ok(frontendVersion.length > 0, "no ?v= cache-buster in index.html");
  assert.equal(
    new Set(versionMatches).size, 1,
    `mixed asset versions: ${[...new Set(versionMatches)].join(", ")}`);
  for (const asset of [
    "app.css",
    "geometry.js",
    "live.js",
    "app.js",
    "teleop.js",
    "visualization.js",
  ]) {
    assert.ok(html.includes(`/static/${asset}?v=${frontendVersion}`));
    assert.ok(stationWeb.includes(`'/static/${asset}'`));
  }

  assert.match(stationWeb, /middlewares=\[.*_frontend_cache_control.*\]/);
  assert.match(
    stationWeb,
    /response\.headers\['Cache-Control'\] = 'no-store'/,
  );
  for (const cachedAsset of [
    "/static/assets/",
    "/static/vendor/",
  ]) {
    assert.equal(stationWeb.includes(`'${cachedAsset}'`), false);
  }
});
