/* Contract tests for the shared visual stream and the map-frame transform.
 *
 * These run without a browser: geometry.js and live.js only need `globalThis`
 * plus an injected WebSocket factory.
 */

import assert from "node:assert/strict";
import fs from "node:fs";
import path from "node:path";
import test from "node:test";
import { fileURLToPath } from "node:url";

const testRoot = path.dirname(fileURLToPath(import.meta.url));
const webRoot = path.join(testRoot, "..", "simple_follower_ros2", "web");
const backendRoot = path.join(
  testRoot, "..", "simple_follower_ros2", "web_backend");
const read = (name) => fs.readFileSync(path.join(webRoot, name), "utf8");

const html = read("index.html");
const appJs = read("app.js");
const workbench = read("workbench.js");
const dockingSource = read("docking.js");
const dockingCss = read("docking.css");
const visualization = read("visualization.js");
const liveSource = read("live.js");
const geometrySource = read("geometry.js");
const appSource = fs.readFileSync(
  path.join(backendRoot, "app.py"), "utf8");
const streamsSource = fs.readFileSync(
  path.join(backendRoot, "streams.py"), "utf8");

// Indirect eval keeps the browser IIFEs untouched and attaches them to
// globalThis, exactly like a classic <script> would in the page.
(0, eval)(geometrySource);
(0, eval)(liveSource);
const geo = globalThis.S100Geometry;

test("the page loads geometry/live before its consumers", () => {
  const geometryAt = html.indexOf("/static/geometry.js");
  const liveAt = html.indexOf("/static/live.js");
  const workbenchAt = html.indexOf("/static/workbench.js");
  const visualizationAt = html.indexOf("/static/visualization.js");
  assert.ok(geometryAt > 0 && liveAt > 0);
  assert.ok(geometryAt < workbenchAt);
  assert.ok(liveAt < workbenchAt);
  assert.ok(liveAt < visualizationAt);
});

test("only live.js owns the /ws/visual socket", () => {
  assert.match(liveSource, /\/ws\/visual/);
  assert.doesNotMatch(visualization, /\/ws\/visual|new WebSocket/);
  assert.equal((workbench.match(/new WebSocket/g) || []).length, 1);
  assert.match(workbench, /\/ws\/map/);
  assert.match(visualization, /S100Live\.subscribe/);
  assert.match(workbench, /S100Live\.subscribe/);
});

test("both frontend modules are served without stale caches", () => {
  assert.ok(appSource.includes("'/static/live.js'"));
  assert.ok(appSource.includes("'/static/geometry.js'"));
});

test("the backend keeps the full 540-point frame", () => {
  assert.match(streamsSource, /MAX_SCAN_POINTS = 560/);
  assert.match(streamsSource, /540 points per frame/);
});

test("the laser frame contract is locked (laser != laser_link)", () => {
  assert.equal(geo.SCAN_FRAME_ID, "laser");
  assert.equal(geo.URDF_LASER_LINK_FRAME, "laser_link");
  assert.equal(geo.LASER_X, 0.089);
  assert.equal(geo.LASER_Y, 0.001);
  assert.ok(Math.abs(geo.URDF_LASER_LINK_YAW - Math.PI) < 1e-9);
  assert.equal(geo.frameCheck({ frame_id: "laser" }).ok, true);
  const wrong = geo.frameCheck({ frame_id: "laser_link" });
  assert.equal(wrong.ok, false);
  assert.match(wrong.message, /180/);
  assert.equal(geo.frameCheck({ frame_id: "odom" }).ok, false);
});

test("pose usability rejects non-map or non-finite poses", () => {
  assert.equal(geo.poseIsUsable(
    { x: 1, y: 2, yaw: 0, frame_id: "map" }), true);
  assert.equal(geo.poseIsUsable({ x: 1, y: 2, yaw: 0, frame_id: "" }), true);
  assert.equal(geo.poseIsUsable(
    { x: 1, y: 2, yaw: 0, frame_id: "odom" }), false);
  assert.equal(geo.poseIsUsable(
    { x: Number.NaN, y: 2, yaw: 0, frame_id: "map" }), false);
  assert.equal(geo.poseIsUsable(null), false);
});

test("points land in front of the robot, not behind it", () => {
  const scan = {
    frame_id: "laser",
    ranges: [1.0, 1.0, 1.0],
    angle_min: 0,
    angle_increment: Math.PI / 2,
    stride: 1,
    range_min: 0.05,
    range_max: 50,
  };
  const out = new Float32Array(8);
  const count = geo.scanPointsToMap(
    scan, { x: 0, y: 0, yaw: 0, frame_id: "map" }, out);
  assert.equal(count, 3);
  assert.ok(Math.abs(out[0] - 1.089) < 1e-6, `x=${out[0]}`);
  assert.ok(Math.abs(out[1] - 0.001) < 1e-6, `y=${out[1]}`);
  // Half a turn later the point is to the robot's left (+y).
  assert.ok(Math.abs(out[2] - 0.089) < 1e-6, `x=${out[2]}`);
  assert.ok(Math.abs(out[3] - 1.001) < 1e-6, `y=${out[3]}`);
  // A 180-degree flip would put these at -0.911; guard against it explicitly.
  assert.ok(out[0] > 0.5);
});

test("yaw rotates the cloud forward (map <- base <- laser)", () => {
  const scan = {
    frame_id: "laser",
    ranges: [1.0],
    angle_min: 0,
    angle_increment: 0.1,
    stride: 1,
    range_min: 0.05,
    range_max: 50,
  };
  const out = new Float32Array(2);
  const count = geo.scanPointsToMap(
    scan, { x: 5, y: 7, yaw: Math.PI / 2, frame_id: "map" }, out);
  assert.equal(count, 1);
  // cos(pi/2)=0, so the forward 1.089 m becomes -y in the map frame.
  assert.ok(Math.abs(out[0] - 4.999) < 1e-6, `x=${out[0]}`);
  assert.ok(Math.abs(out[1] - 8.089) < 1e-6, `y=${out[1]}`);
});

test("server stride is applied to the original beam index", () => {
  const scan = {
    frame_id: "laser",
    ranges: [1.0, 1.0, 1.0],
    angle_min: 0,
    angle_increment: 0.1,
    stride: 2,
    range_min: 0.05,
    range_max: 50,
  };
  const out = new Float32Array(4);
  const count = geo.scanPointsToMap(
    scan, { x: 0, y: 0, yaw: 0, frame_id: "map" }, out);
  assert.equal(count, 2);
  assert.ok(Math.abs(out[0] - (0.089 + Math.cos(0))) < 1e-6);
  assert.ok(Math.abs(out[2] - (0.089 + Math.cos(0.2))) < 1e-6);
  assert.ok(Math.abs(out[3] - (0.001 + Math.sin(0.2))) < 1e-6);
});

test("density step halves the points without changing geometry", () => {
  const scan = {
    frame_id: "laser",
    ranges: [1, 1, 1, 1, 1],
    angle_min: 0,
    angle_increment: 0.1,
    stride: 1,
    range_min: 0.05,
    range_max: 50,
  };
  const out = new Float32Array(10);
  const full = geo.scanPointsToMap(
    scan, { x: 0, y: 0, yaw: 0, frame_id: "map" }, out);
  const half = geo.scanPointsToMap(
    scan, { x: 0, y: 0, yaw: 0, frame_id: "map" }, out, { step: 2 });
  assert.equal(full, 5);
  assert.equal(half, 3);
});

// ---- V3 S1: scan-stamp pairing -----------------------------------------

const unitScan = () => ({
  frame_id: "laser",
  ranges: [1.0],
  angle_min: 0,
  angle_increment: 0.1,
  stride: 1,
  range_min: 0.05,
  range_max: 50,
});

test("a paired transform already contains the laser offset", () => {
  const out = new Float32Array(2);
  const count = geo.scanPointsWithTransform(
    unitScan(), { x: 5, y: 7, yaw: 0 }, out);
  assert.equal(count, 1);
  // 5 + 1.0, NOT 5 + 1.089: adding LASER_X again would double-count it.
  assert.ok(Math.abs(out[0] - 6.0) < 1e-6, `x=${out[0]}`);
  assert.ok(Math.abs(out[1] - 7.0) < 1e-6, `y=${out[1]}`);
});

test("a paired transform rotates the cloud by its own yaw", () => {
  const out = new Float32Array(2);
  geo.scanPointsWithTransform(
    unitScan(), { x: 5, y: 7, yaw: Math.PI / 2 }, out);
  assert.ok(Math.abs(out[0] - 5.0) < 1e-6, `x=${out[0]}`);
  assert.ok(Math.abs(out[1] - 8.0) < 1e-6, `y=${out[1]}`);
});

test("an unusable pairing yields no transform at all", () => {
  assert.equal(geo.pairedTransform(null), null);
  assert.equal(geo.pairedTransform({ available: false }), null);
  assert.equal(geo.pairedTransform({ available: true, transform: null }), null);
  assert.equal(geo.pairedTransform({
    available: true,
    transform: { scan_to_map: { x: Number.NaN, y: 0, yaw: 0 } },
  }), null);
  assert.deepEqual(
    geo.pairedTransform({
      available: true,
      transform: { scan_to_map: { x: 1, y: 2, yaw: 0.3 } },
    }),
    { x: 1, y: 2, yaw: 0.3 });
});

test("the paired body pose stays a map-frame pose", () => {
  const pose = geo.pairedBodyPose({
    base: { x: 1, y: 2, yaw: 0.5, stamp: 5, age_s: 0.01 },
  });
  assert.equal(pose.frame_id, "map");
  assert.equal(pose.source, "tf");
  assert.equal(geo.poseIsUsable(pose), true);
  assert.equal(geo.pairedBodyPose({ base: null }), null);
  assert.equal(geo.pairedBodyPose(null), null);

  const out = new Float32Array(2);
  assert.equal(
    geo.scanPointsWithTransform(unitScan(), null, out), 0);
});

test("paired mode never falls back to the newest-TF projection", () => {
  // The block is stored (even when unavailable) so the page can tell an old
  // backend from a failed lookup.
  assert.match(workbench, /visual\.pairing = frame\.visual \|\| null/);
  assert.match(workbench, /geo\.pairedTransform\(pairing\)/);
  assert.match(workbench, /geo\.scanPointsWithTransform\(/);
  // The legacy path must remain reachable when the block is absent.
  assert.match(workbench, /geo\.scanPointsToMap\(/);
  assert.match(workbench, /id="wbPairInfo"/);
  assert.match(workbench, /dropReasonText\(/);
  // A frozen /amcl_pose must be visible as an age, not just "stale".
  assert.match(workbench, /poseAgeText\(\)/);
  assert.match(workbench, /amcl_pose \$\{age\} s 未更新/);
});

test("the backend marks paired mode by always sending the visual block", () => {
  // The composition root also passes the conveyor task store now (plan 123);
  // the injection point itself is what this asserts.
  assert.match(appSource, /visual_feed=None[,)]/);
  assert.match(appSource, /pairing = visual_feed\.latest\(\)/);
  assert.match(appSource, /visual_feed\.waiting_payload\(\)/);
  assert.match(appSource, /payload\['visual'\] = pairing/);
  assert.match(appSource, /'pairing_enabled'/);
  assert.match(streamsSource, /'origin_yaw': quaternion_yaw\(/);
});

class FakeSocket {
  static instances = [];

  constructor(url) {
    this.url = url;
    this.closed = false;
    this.listeners = new Map();
    FakeSocket.instances.push(this);
  }

  addEventListener(type, handler) {
    if (!this.listeners.has(type)) this.listeners.set(type, []);
    this.listeners.get(type).push(handler);
  }

  emit(type, detail = {}) {
    for (const handler of this.listeners.get(type) || []) handler(detail);
  }

  close() {
    if (this.closed) return;
    this.closed = true;
    this.emit("close");
  }
}

function makeStream() {
  FakeSocket.instances = [];
  let visible = true;
  const stream = globalThis.S100Live.create({
    url: "ws://board/ws/visual",
    webSocketFactory: (url) => new FakeSocket(url),
    isDocumentVisible: () => visible,
  });
  return {
    stream,
    sockets: FakeSocket.instances,
    setVisible(value) {
      visible = value;
      stream.setVisible(value);
    },
  };
}

test("two subscribers share exactly one socket", () => {
  const { stream, sockets } = makeStream();
  const seen = { first: 0, second: 0 };
  const stopFirst = stream.subscribe(() => { seen.first += 1; });
  const stopSecond = stream.subscribe(() => { seen.second += 1; });
  assert.equal(stream.clientCount, 2);
  assert.equal(sockets.length, 1);

  sockets[0].emit("open");
  sockets[0].emit("message", {
    data: JSON.stringify({ type: "visual", scan: null, pose: null }),
  });
  assert.equal(seen.first, 1);
  assert.equal(seen.second, 1);

  stopFirst();
  assert.equal(stream.clientCount, 1);
  assert.equal(sockets[0].closed, false);

  stopSecond();
  assert.equal(stream.clientCount, 0);
  assert.equal(sockets[0].closed, true);
  assert.equal(stream.getStatus().state, "idle");
});

test("a new subscriber gets the latest frame without a new socket", () => {
  const { stream, sockets } = makeStream();
  const stop = stream.subscribe(() => {});
  sockets[0].emit("open");
  const frame = { type: "visual", scan: { seq: 1 }, pose: null };
  sockets[0].emit("message", { data: JSON.stringify(frame) });

  let replayed = null;
  const stopLate = stream.subscribe((value, meta) => {
    replayed = { value, meta };
  });
  assert.equal(sockets.length, 1);
  assert.equal(replayed.value.scan.seq, 1);
  assert.equal(replayed.meta.replayed, true);
  stop();
  stopLate();
});

test("hidden tabs release the socket and reconnects on return", () => {
  const { stream, sockets, setVisible } = makeStream();
  const stop = stream.subscribe(() => {});
  sockets[0].emit("open");

  setVisible(false);
  assert.equal(sockets[0].closed, true);
  assert.equal(stream.clientCount, 1);
  assert.equal(stream.getStatus().state, "hidden");

  setVisible(true);
  assert.equal(sockets.length, 2);
  assert.equal(stream.getStatus().state, "connecting");
  stop();
});

test("an unexpected close schedules one bounded reconnect", () => {
  const { stream, sockets } = makeStream();
  const stop = stream.subscribe(() => {});
  sockets[0].emit("open");
  sockets[0].emit("close");
  assert.equal(stream.getStatus().state, "reconnecting");
  assert.equal(sockets.length, 1);
  stream.close();
  assert.equal(stream.clientCount, 0);
  stop();
});

test("reciprocal edges are offset to opposite sides", () => {
  const forward = geo.offsetSegment(0, 0, 100, 0, 6);
  const reverse = geo.offsetSegment(100, 0, 0, 0, 6);
  assert.equal(forward.ay, 6);
  assert.equal(reverse.ay, -6);
  assert.equal(geo.pointSegmentDistance(50, 2, 0, 0, 100, 0), 2);
  assert.equal(geo.pointSegmentDistance(-10, 0, 0, 0, 100, 0), 10);
});

test("workbench wires the calibration UI to the safe API", () => {
  for (const id of [
    "wbAlignToggle",
    "wbCloudDensity",
    "wbPoseMode",
    "wbLocate",
    "wbFollowRobot",
    "wbCloudLegend",
    "wbCloudStatus",
    "wbPoseConfirm",
    "wbPoseApply",
    "wbPoseCancel",
    "wbPoseError",
    "wbAlignGate",
    "wbAlignGateText",
    "wbStartLocalization",
    "wbInspectorTitle",
    "wbNodeClearance",
    "wbEdgeForm",
    "wbEdgeHint",
    "wbEdgeDelete",
    "wbEdgeAddReverse",
    "wbEdgeDeleteReverse",
    "wbConnectBidirectional",
    "wbConnectHint",
    "wbGraphNew",
  ]) {
    assert.ok(workbench.includes(`id="${id}"`), id);
  }
  assert.match(workbench, /\/api\/v1\/localization\/initial-pose/);
  assert.match(workbench, /\/api\/v1\/profiles\/localization\/start/);
  assert.match(workbench, /function poseGateReason\(\)/);
  assert.match(workbench, /setPoseError\(/);
  assert.match(workbench, /function clearPlan\(/);
  assert.match(workbench, /function clearanceBlocked\(/);
  assert.match(workbench, /function nearestEdge\(/);
  assert.match(workbench, /function resetCanvasGraph\(/);
  assert.match(workbench, /function createConnection\(/);
  assert.match(workbench, /function updateConnectHint\(/);
  assert.match(workbench, /function drawConnectPreview\(/);
  assert.match(workbench, /function reverseEdgeOf\(/);
  assert.match(workbench, /state\.connectFrom = toNode\.id/);
  assert.match(workbench, /EDGE_PARALLEL_OFFSET/);
  assert.match(workbench, /confirm: true/);
  assert.match(workbench, /map_id: state\.active\.id/);
  assert.match(workbench, /map_revision: state\.active\.revision/);
  assert.match(workbench, /Math\.hypot\(end\.px - start\.px/);
  assert.match(workbench, /frameCheck\(visual\.scan\)/);
  // The calibration page must never gain a velocity output path.
  assert.doesNotMatch(workbench, /Twist|publish\(|\/ws\/teleop/);
});

test("workbench selects a versioned execution profile, never a loose policy", () => {
  // Plan 50 replaces the report 44 checkbox: the mission form names one
  // execution profile and the server expands it.  The old checkbox (which sent
  // arrival_policy by hand) must be gone so a page cannot assemble a
  // combination the server never previewed.
  assert.match(workbench, /id="wbExecutionProfile"/);
  assert.doesNotMatch(workbench, /id="wbArrivalOrdinary"/);
  assert.match(workbench, /value="nav_line_stop_v2"/);
  assert.match(workbench, /value="legacy_v1"/);
  assert.match(workbench, /function missionRequest\(\)/);
  assert.match(workbench, /function updateProfileGate\(\)/);
  assert.match(workbench, /function updateArrivalStatus\(\)/);
  assert.match(workbench, /function profileBlockers\(\)/);
  // Preview and creation share one request builder.
  assert.equal(
    (workbench.match(/missionRequest\(\)/g) || []).length >= 2, true);
  assert.match(workbench, /execution_profile:/);
  assert.match(workbench, /state\.profileTouched = true/);
  // A readiness change may not rewrite the operator's selection.
  assert.doesNotMatch(workbench, /checkbox\.checked = false/);
  assert.match(workbench, /preview_route_hash/);
  assert.match(workbench, /yaw_deg/);
  assert.match(workbench, /ARRIVAL_PHASE_TEXT/);
  assert.match(workbench, /line_stop_v2/);
  assert.match(workbench, /segment_capabilities/);
  assert.match(workbench, /missions\/\$\{encodeURIComponent\(mission\.id\)\}\/evidence/);
  // The page never fabricates a permission, a node list or a rotation flag.
  assert.doesNotMatch(workbench, /ordinary_node_ids\s*=/);
  assert.doesNotMatch(workbench, /spin_allowed\s*=\s*true/);
});

test("workbench offers exactly the two business node types", () => {
  // Plan 72: station/junction are import aliases only; the inspector must not
  // keep offering them, and the old dock_mode/dock_distance form is gone.
  assert.match(workbench, /id="wbNodeKind"/);
  assert.match(workbench, /value="normal">普通节点/);
  assert.match(workbench, /value="dock">码头/);
  assert.doesNotMatch(workbench, /value="station"/);
  assert.doesNotMatch(workbench, /value="junction"/);
  assert.doesNotMatch(workbench, /id="wbNodeDock"/);
  assert.doesNotMatch(workbench, /id="wbNodeDockDistance"/);
  // Every enabled node is routable, not just the old "station" kind.
  assert.match(workbench, /\.filter\(\(node\) => node\.enabled\)/);
  assert.doesNotMatch(workbench, /node\.kind === "station"/);
});

test("dock binding reads the saved config and never posts form values", () => {
  // Plan 72 P1: one click binds the *saved* revision/hash; the 28 parameters
  // stay on the docking page.
  assert.match(workbench, /id="wbDockFields"/);
  assert.match(workbench, /id="wbDockBind"/);
  assert.match(workbench, /id="wbDockHandover"/);
  assert.match(workbench, /id="wbDockTeachYaw"/);
  assert.match(workbench, /id="wbDockReturnSpeed"/);
  assert.match(workbench, /id="wbDockReturnLateral"/);
  assert.match(workbench, /\/api\/v1\/dock-profiles\/from-saved/);
  assert.match(workbench, /expected_source_revision: dock\.revision/);
  assert.match(workbench, /expected_source_hash: dock\.config_hash/);
  assert.match(workbench, /\/api\/v1\/docking"/);
  // Teaching records the live body pose, not a screenshot-derived guess.
  assert.match(workbench, /const pose = bodyPose\(\)/);
  assert.match(workbench, /visual_reverse_experiment/);
  assert.match(workbench, /reverse_only/);
  // Plan 79: the return mode and its own bounds are edited per dock, and the
  // preview states that the experiment does not observe the rear.
  assert.match(workbench, /id="wbDockReturnMode"/);
  assert.match(workbench, /id="wbDockReturnNearSpeed"/);
  assert.match(workbench, /id="wbDockReturnTurnYaw"/);
  assert.match(workbench, /后方不探测/);
});

test("NAV_DOCK is offered only for a dock goal and reports its blockers", () => {
  assert.match(workbench, /function updateMissionKindGate\(\)/);
  assert.match(workbench, /option\.disabled = !isDock/);
  assert.match(workbench, /function goalDockNode\(\)/);
  assert.match(workbench, /id="wbDockMissionHint"/);
  assert.match(workbench, /DOCK_PROFILE_MISSING|未绑定精停配置/);
  assert.match(workbench, /DOCK_HANDOVER_UNTRAINED|未示教交接朝向/);
  // Preview output surfaces the frozen dock identity and return bounds.
  assert.match(workbench, /result\.dock/);
  assert.match(workbench, /dock\.return\.mode/);
});

test("P3 keeps exactly three main entries and deletes the old cards", () => {
  // Plan 72 §6.1 A: 地图与任务 / 精停调试 / 系统状态.
  const pages = [...html.matchAll(/data-app-page="([a-z]+)"/g)]
    .map((match) => match[1]);
  assert.deepEqual(pages, ["map", "docking", "system"]);
  for (const id of ["pageMap", "pageDocking", "pageSystem"]) {
    assert.equal((html.match(new RegExp(`id="${id}"`, "g")) || []).length, 1);
  }
  // The A/B/C station cards, the old task-control card and its direct fine
  // docking button are gone, with no empty residue.
  assert.doesNotMatch(html, /data-station=/);
  assert.doesNotMatch(html, /选择工作站|运行操作|直接精停/);
  assert.doesNotMatch(html, /class="(?:station|control)-section"/);
  assert.doesNotMatch(appJs, /stationButtons|fineButton|data-station/);
  // One shared operation bar carries the safety actions.
  assert.match(html, /id="operationBar"/);
  for (const id of ["cancelButton", "stopButton", "resetButton"]) {
    assert.match(html, new RegExp(`id="${id}"`));
  }
  // The migrated actions keep the original shared endpoints.
  assert.match(appJs, /cancelButton\.addEventListener[\s\S]{0,120}\/api\/tasks\/cancel/);
  assert.match(appJs, /stopButton\.addEventListener[\s\S]{0,120}\/api\/emergency-stop/);
  assert.match(appJs, /resetButton\.addEventListener[\s\S]{0,120}\/api\/emergency-stop\/reset/);
  // The docking page lives in the main navigation, not inside the workbench.
  assert.equal((html.match(/id="dockingPage"/g) || []).length, 1);
  const workbenchAt = html.indexOf('id="workbenchSection"');
  const dockingAt = html.indexOf('id="dockingPage"');
  assert.ok(workbenchAt > 0 && dockingAt > workbenchAt);
  // The workbench must not keep a second "精确停靠调试" tab/panel.
  assert.doesNotMatch(workbench, /data-wb-tab="docking"/);
  assert.doesNotMatch(workbench, /data-wb-panel="docking"/);
});

test("app.js owns the page router and the seven dock stages", () => {
  assert.match(appJs, /function setPage\(/);
  assert.match(appJs, /CustomEvent\("s100:page"/);
  assert.match(appJs, /const DOCK_STEPS/);
  assert.match(appJs, /id="dockProgress"|dockProgress/);
  // Plan 123 C06: the conveyor stage is a first-class segment between the
  // docking stop and the return, in both the odom and the visual lists.
  for (const label of ["粗导航", "等标签", "精停", "精停停车", "传送带执行", "倒车返航", "返航停车"]) {
    assert.ok(appJs.includes(label), `missing dock stage ${label}`);
  }
  assert.match(appJs, /CONVEYOR_TASK: 4/);
  assert.match(appJs, /CONVEYOR_TASK: 4,\n  VISUAL_RETREAT: 5/);
  // Docking completion is explicitly not task completion.
  assert.match(appJs, /精停已达标，仍待传送带执行与倒车返航；整项未完成/);
  assert.match(appJs, /整项完成（已回到交接点）/);
  assert.match(appJs, /正在执行传送带流程；完成且输出停止后才会倒车/);
  // An unknown phase must not be rendered as the first stage.
  assert.match(appJs, /当前阶段无法识别/);
  // Plan 79 adds the visual retreat and the optional handover-area turn.
  for (const label of ["视觉倒退", "倒退停车", "交接区转向"]) {
    assert.ok(appJs.includes(label), `missing visual stage ${label}`);
  }
  assert.match(appJs, /const DOCK_VISUAL_PHASE_INDEX/);
  assert.match(appJs, /RETREAT_STOP_CONFIRM/);
  assert.match(appJs, /交接区转向中（标签可能离开画面，属正常）/);
  assert.match(appJs, /visual_reverse/);
});

test("docking page is normal document flow, not a sticky overlay", () => {
  // Plan 72 §6.1 C: .dock-bar must not cover the camera.
  assert.doesNotMatch(dockingCss, /position:\s*(?:sticky|fixed)/);
  assert.match(dockingCss, /#dockingPage\s*\{/);
  assert.match(dockingCss, /\.dock-bar\s*\{[\s\S]*?display:\s*grid/);
  assert.match(dockingCss, /@media \(max-width: 1050px\)/);
  // One status line / one reason line / one result; the rest is folded.
  assert.match(dockingSource, /id="dockReason"/);
  assert.match(dockingSource, /id="dockPrepDetails"/);
  assert.match(dockingSource, /id="dockResult"/);
  assert.equal((dockingSource.match(/id="dockResult"/g) || []).length, 1);
  // Export of the saved run record is kept.
  assert.match(dockingSource, /id="dockExport"/);
  assert.match(dockingSource, /\/api\/v1\/docking\/report/);
  // It reacts to the main-entry page switch, never to a workbench panel.
  assert.match(dockingSource, /s100:page/);
  assert.doesNotMatch(dockingSource, /data-wb-panel/);
});

test("workbench shows seven dock segments and a real dock readiness summary", () => {
  assert.match(workbench, /DOCK_MISSION_STEPS/);
  assert.match(workbench, /appendMissionProgress/);
  // Plan 123 C06: both stage lists carry the conveyor stage, and an unknown
  // phase is reported instead of being back-filled as "粗导航".
  assert.match(workbench, /label: "传送带执行", phases: \["CONVEYOR_TASK"\]/);
  assert.equal((workbench.match(/label: "传送带执行"/g) || []).length, 2);
  assert.match(workbench, /精停已达标，仍待传送带执行与倒车返航；整项未完成/);
  assert.match(workbench, /正在执行传送带流程；完成且输出停止后才会倒车/);
  assert.match(workbench, /阶段无法识别/);
  assert.doesNotMatch(workbench, /found < 0 \? 0 : found/);
  assert.match(workbench, /id="wbDockReadiness"/);
  assert.match(workbench, /交接朝向：/);
  assert.match(workbench, /仅倒车（后方雷达）/);
  // Plan 79: the visual experiment has its own nine-segment history.
  assert.match(workbench, /DOCK_VISUAL_MISSION_STEPS/);
  assert.match(workbench, /视觉倒退/);
  assert.match(workbench, /交接区转向/);
  assert.match(workbench, /精停已达标，仍待传送带执行与视觉倒退；整项未完成/);
  // Only the map page may keep the map/visual sockets open.
  assert.match(workbench, /state\.pageVisible/);
  assert.match(workbench, /pageVisible\s*\n?\s*&&\s*state\.tab === "mapping"/);
});
