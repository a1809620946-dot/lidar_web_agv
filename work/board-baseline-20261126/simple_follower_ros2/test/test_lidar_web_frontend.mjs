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
const workbench = read("workbench.js");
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
  assert.match(appSource, /visual_feed=None\)/);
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

test("workbench offers the ordinary-node arrival policy as an explicit opt-in", () => {
  // The option exists but is off by default: unchecked must send exactly the
  // historical request (report 44 section 7.2).
  assert.match(workbench, /id="wbArrivalOrdinary"/);
  assert.match(workbench, /id="wbArrivalHint"/);
  assert.match(workbench, /id="wbArrivalState"/);
  assert.match(workbench, /function arrivalPolicyRequest\(\)/);
  assert.match(workbench, /function updateArrivalGate\(\)/);
  assert.match(workbench, /function updateArrivalStatus\(\)/);
  // Preview and creation share one request builder.
  assert.equal(
    (workbench.match(/arrivalPolicyRequest\(\)/g) || []).length >= 2, true);
  assert.match(workbench, /arrival_policy = "incoming_heading_v1"/);
  assert.match(workbench, /body\.pilot_version = "navigation_v3"/);
  assert.match(workbench, /preview_route_hash/);
  assert.match(workbench, /yaw_deg/);
  assert.match(workbench, /ARRIVAL_PHASE_TEXT/);
  assert.match(workbench, /ordinary_stop/);
  // The page never fabricates a permission or repairs an empty node list.
  assert.doesNotMatch(workbench, /ordinary_node_ids\s*=/);
  assert.doesNotMatch(workbench, /spin_allowed\s*=\s*true/);
});
