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
