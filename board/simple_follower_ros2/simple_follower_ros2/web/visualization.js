import * as THREE from "three";
import { OrbitControls } from "/static/vendor/OrbitControls.js";
import { STLLoader } from "/static/vendor/STLLoader.js";

const MAX_RENDERED_POINTS = 560;
const FOLLOW_CAMERA_OFFSET = new THREE.Vector3(-3.4, -4.2, 3.2);
const FOLLOW_TARGET_OFFSET = new THREE.Vector3(0.35, 0, 0.18);
const elements = {
  canvas: document.querySelector("#visualCanvas"),
  stage: document.querySelector("#visualStage"),
  status: document.querySelector("#visualStatus"),
  mapName: document.querySelector("#visualMap"),
  pointCount: document.querySelector("#visualPointCount"),
  pose: document.querySelector("#visualPose"),
  range: document.querySelector("#visualRange"),
  pause: document.querySelector("#visualPause"),
  viewButtons: [...document.querySelectorAll("[data-visual-view]")],
};

let renderer;
let scene;
let camera;
let controls;
let robot;
let pointPositions;
let pointGeometry;
let latestFrame = null;
let rangeLimit = Number(elements.range.value);
let unsubscribeFrames = null;
let paused = false;
let renderQueued = false;
let visualView = "follow";
let lastMapPose = null;
let lastFollowPoseSequence = null;
let visualConfig = null;
let mapMesh = null;
let mapGrid = null;
let activeMapKey = "";
let mapCenter = { x: 0, y: 0, size: 20 };

const DEFAULT_VISUAL_CONFIG = {
  map: { image: "/static/assets/WHEELTEC.pgm", resolution: 0.05, origin: [-20, -20, 0] },
  laser: { offset: [0.08874, 0.00067, 0.11102] },
  model: { meshes: [] },
};

function setStatus(text, state = "waiting") {
  elements.status.textContent = text;
  elements.status.dataset.state = state;
}

function requestRender() {
  if (renderQueued || document.visibilityState !== "visible") return;
  renderQueued = true;
  requestAnimationFrame(() => {
    renderQueued = false;
    controls.update();
    renderer.render(scene, camera);
  });
}

async function loadVisualizationConfig() {
  try {
    const response = await fetch("/static/assets/visualization.json", { cache: "no-store" });
    if (!response.ok) throw new Error("可视化清单不可用");
    const config = await response.json();
    if (!config.map || !config.laser || !config.model?.meshes) throw new Error("可视化清单无效");
    visualConfig = config;
  } catch (error) {
    visualConfig = DEFAULT_VISUAL_CONFIG;
    setStatus("使用默认可视化配置", "waiting");
  }
}

function createRobotGroup() {
  const group = new THREE.Group();
  group.userData.modelReady = false;
  return group;
}

async function loadActualRobotModel() {
  const loader = new STLLoader();
  const materials = {
    base: new THREE.MeshStandardMaterial({ color: 0xe1e8e4, metalness: 0.18, roughness: 0.46 }),
    wheel: new THREE.MeshStandardMaterial({ color: 0xbde6f4, metalness: 0.08, roughness: 0.52 }),
    sensor: new THREE.MeshStandardMaterial({ color: 0x606c69, metalness: 0.5, roughness: 0.3 }),
  };
  try {
    const loaded = await Promise.all(visualConfig.model.meshes.map(async (meshConfig) => {
      const geometry = await loader.loadAsync(
        `${visualConfig.model.asset_base}/${meshConfig.file}`);
      const material = materials[meshConfig.material] ?? materials.base;
      const mesh = new THREE.Mesh(geometry, material);
      mesh.position.set(...meshConfig.position);
      mesh.rotation.set(...meshConfig.rotation);
      return mesh;
    }));
    loaded.forEach((mesh) => robot.add(mesh));
    robot.userData.modelReady = true;
    requestRender();
  } catch (error) {
    setStatus("小车模型加载失败", "error");
  }
}

function parsePgm(buffer) {
  const bytes = new Uint8Array(buffer);
  let index = 0;
  const readToken = () => {
    while (index < bytes.length && /\s/.test(String.fromCharCode(bytes[index]))) index += 1;
    while (bytes[index] === 35) {
      while (index < bytes.length && bytes[index] !== 10) index += 1;
      while (index < bytes.length && /\s/.test(String.fromCharCode(bytes[index]))) index += 1;
    }
    const start = index;
    while (index < bytes.length && !/\s/.test(String.fromCharCode(bytes[index]))) index += 1;
    return new TextDecoder().decode(bytes.slice(start, index));
  };
  const magic = readToken();
  const width = Number(readToken());
  const height = Number(readToken());
  const maximum = Number(readToken());
  while (index < bytes.length && /\s/.test(String.fromCharCode(bytes[index]))) index += 1;
  if (magic !== "P5" || maximum !== 255 || !width || !height) throw new Error("地图格式不受支持");
  return { width, height, pixels: bytes.slice(index, index + width * height) };
}

async function loadMap() {
  try {
    const response = await fetch(visualConfig.map.image, { cache: "force-cache" });
    if (!response.ok) throw new Error("地图文件不可用");
    const { width, height, pixels } = parsePgm(await response.arrayBuffer());
    applyMapTexture(
      width, height, pixels,
      Number(visualConfig.map.resolution),
      visualConfig.map.origin,
    );
    elements.mapName.textContent = "内置地图";
    setStatus("内置地图（未连接活动地图）", "waiting");
  } catch (error) {
    setStatus("地图加载失败", "error");
  }
}

function applyMapTexture(width, height, pixels, resolution, origin) {
  const rgba = new Uint8Array(width * height * 4);
  for (let source = 0, target = 0; source < pixels.length; source += 1, target += 4) {
    const value = pixels[source];
    rgba[target] = value;
    rgba[target + 1] = value;
    rgba[target + 2] = value;
    rgba[target + 3] = 235;
  }
  const texture = new THREE.DataTexture(rgba, width, height, THREE.RGBAFormat);
  texture.magFilter = THREE.NearestFilter;
  texture.minFilter = THREE.NearestFilter;
  texture.flipY = true;
  texture.needsUpdate = true;
  const mapWidth = width * resolution;
  const mapHeight = height * resolution;
  const [originX, originY, originZ] = origin;
  if (mapMesh) {
    scene.remove(mapMesh);
    mapMesh.geometry.dispose();
    mapMesh.material.map.dispose();
    mapMesh.material.dispose();
  }
  mapMesh = new THREE.Mesh(
    new THREE.PlaneGeometry(mapWidth, mapHeight),
    new THREE.MeshBasicMaterial({ map: texture, transparent: true, opacity: 0.9 }),
  );
  mapMesh.position.set(
    originX + mapWidth / 2, originY + mapHeight / 2, originZ - 0.012);
  scene.add(mapMesh);
  mapCenter = { x: originX + mapWidth / 2, y: originY + mapHeight / 2,
    size: Math.max(mapWidth, mapHeight) };
  updateGrid(mapCenter);
  if (visualView === "map") setCameraView("map");
  requestRender();
}

function updateGrid(center) {
  if (mapGrid) {
    scene.remove(mapGrid);
    mapGrid.geometry.dispose();
    mapGrid.material.dispose();
  }
  const size = Math.max(20, Math.ceil(center.size * 1.2 / 2) * 2);
  mapGrid = new THREE.GridHelper(size, Math.max(10, Math.round(size)), 0x61736b, 0x345047);
  mapGrid.rotation.x = Math.PI / 2;
  mapGrid.position.set(center.x, center.y, -0.005);
  scene.add(mapGrid);
}

// The 3D floor always follows the active map, never the baked-in asset.
async function loadActiveMap() {
  let payload = null;
  try {
    const response = await fetch("/api/v1/maps", { cache: "no-store" });
    if (response.ok) payload = await response.json();
  } catch (error) {
    payload = null;
  }
  const active = payload?.active;
  if (!active) {
    if (!activeMapKey) await loadMap();
    return;
  }
  const key = `${active.id}:${active.revision}`;
  if (key === activeMapKey) return;
  try {
    const image = await fetch(
      `/api/v1/maps/${active.id}/${active.revision}/image`,
      { cache: "no-store" });
    if (!image.ok) throw new Error("地图图像不可用");
    const { width, height, pixels } = parsePgm(await image.arrayBuffer());
    applyMapTexture(
      width, height, pixels,
      Number(active.resolution),
      [Number(active.origin_x), Number(active.origin_y), 0],
    );
    activeMapKey = key;
    elements.mapName.textContent =
      `${active.name || active.id} · r${active.revision}`;
    setStatus(`${active.name || active.id} · r${active.revision}`, "live");
  } catch (error) {
    if (!activeMapKey) await loadMap();
    setStatus("活动地图不可用，显示内置地图", "waiting");
  }
}

function setupScene() {
  renderer = new THREE.WebGLRenderer({ canvas: elements.canvas, antialias: true, powerPreference: "low-power" });
  renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
  renderer.outputColorSpace = THREE.SRGBColorSpace;
  scene = new THREE.Scene();
  scene.background = new THREE.Color(0x15201c);
  camera = new THREE.PerspectiveCamera(45, 16 / 9, 0.05, 80);
  camera.up.set(0, 0, 1);
  camera.position.set(8.2, -8.2, 9.3);
  controls = new OrbitControls(camera, elements.canvas);
  controls.target.set(0, 0, 0);
  controls.enableDamping = false;
  controls.enablePan = false;
  controls.minDistance = 1.4;
  controls.maxDistance = 32;
  controls.maxPolarAngle = Math.PI / 2;
  controls.mouseButtons = {
    LEFT: THREE.MOUSE.ROTATE,
    MIDDLE: THREE.MOUSE.DOLLY,
    RIGHT: null,
  };
  controls.touches = {
    ONE: THREE.TOUCH.ROTATE,
    TWO: THREE.TOUCH.DOLLY_PAN,
  };
  controls.addEventListener("change", requestRender);
  scene.add(new THREE.HemisphereLight(0xe8f2ee, 0x263630, 2.1));
  const light = new THREE.DirectionalLight(0xffffff, 1.7);
  light.position.set(5, -4, 8);
  scene.add(light);
  updateGrid(mapCenter);
  robot = createRobotGroup();
  scene.add(robot);
  pointPositions = new Float32Array(MAX_RENDERED_POINTS * 3);
  pointGeometry = new THREE.BufferGeometry();
  pointGeometry.setAttribute("position", new THREE.BufferAttribute(pointPositions, 3));
  pointGeometry.setDrawRange(0, 0);
  const points = new THREE.Points(pointGeometry, new THREE.PointsMaterial({ color: 0x43d5c4, size: 0.065, sizeAttenuation: true }));
  points.position.fromArray(visualConfig.laser.offset);
  robot.add(points);
  new ResizeObserver(() => {
    const { width, height } = elements.stage.getBoundingClientRect();
    renderer.setSize(Math.max(1, width), Math.max(1, height), false);
    camera.aspect = width / Math.max(1, height);
    camera.updateProjectionMatrix();
    requestRender();
  }).observe(elements.stage);
  elements.canvas.addEventListener("contextmenu", (event) => event.preventDefault());
  setCameraView("follow");
}

function setCameraView(nextView) {
  visualView = nextView;
  for (const button of elements.viewButtons) {
    const selected = button.dataset.visualView === visualView;
    button.classList.toggle("is-selected", selected);
    button.setAttribute("aria-pressed", String(selected));
  }
  if (visualView === "map") {
    camera.position.set(
      mapCenter.x, mapCenter.y - 0.001, Math.max(18, mapCenter.size * 1.4));
    controls.target.set(mapCenter.x, mapCenter.y, 0);
  } else {
    syncFollowCamera();
  }
  controls.update();
  requestRender();
}

function syncFollowCamera() {
  if (!robot) return;
  const offset = FOLLOW_CAMERA_OFFSET.clone().applyAxisAngle(
    new THREE.Vector3(0, 0, 1), robot.rotation.z);
  const targetOffset = FOLLOW_TARGET_OFFSET.clone().applyAxisAngle(
    new THREE.Vector3(0, 0, 1), robot.rotation.z);
  camera.position.copy(robot.position).add(offset);
  controls.target.copy(robot.position).add(targetOffset);
}

function applyFrame(frame) {
  latestFrame = frame;
  const { pose, scan } = frame;
  const hasMapPose = pose && pose.frame_id === "map"
    && Number.isFinite(pose.x) && Number.isFinite(pose.y) && Number.isFinite(pose.yaw);
  if (hasMapPose) {
    lastMapPose = pose;
    robot.position.set(pose.x, pose.y, 0);
    robot.rotation.z = pose.yaw;
    elements.pose.textContent = pose.stale
      ? `${pose.x.toFixed(2)}, ${pose.y.toFixed(2)} m · 待更新`
      : `${pose.x.toFixed(2)}, ${pose.y.toFixed(2)} m`;
    if (visualView === "follow" && pose.seq !== lastFollowPoseSequence) {
      syncFollowCamera();
      lastFollowPoseSequence = pose.seq;
    }
  } else if (lastMapPose) {
    robot.position.set(lastMapPose.x, lastMapPose.y, 0);
    robot.rotation.z = lastMapPose.yaw;
    elements.pose.textContent = `${lastMapPose.x.toFixed(2)}, ${lastMapPose.y.toFixed(2)} m · 待更新`;
  } else {
    elements.pose.textContent = "等待 AMCL";
  }
  let visible = 0;
  if (scan) {
    for (let index = 0; index < scan.ranges.length && visible < MAX_RENDERED_POINTS; index += 1) {
      const distance = scan.ranges[index];
      if (distance === null || distance > rangeLimit) continue;
      const angle = scan.angle_min + index * scan.stride * scan.angle_increment;
      pointPositions[visible * 3] = distance * Math.cos(angle);
      pointPositions[visible * 3 + 1] = distance * Math.sin(angle);
      pointPositions[visible * 3 + 2] = 0.02;
      visible += 1;
    }
    setStatus(`${scan.frame_id} · ${visible} 点`, "live");
  } else {
    setStatus("雷达无数据", "waiting");
  }
  pointGeometry.setDrawRange(0, visible);
  pointGeometry.attributes.position.needsUpdate = true;
  elements.pointCount.textContent = `${visible} / ${MAX_RENDERED_POINTS}`;
  requestRender();
}

function applyStreamFrame(frame) {
  applyFrame(frame);
}

function subscribeFrames() {
  if (paused || unsubscribeFrames) return;
  if (!window.S100Live || !window.S100Live.stream) {
    setStatus("视觉流模块未加载", "error");
    return;
  }
  unsubscribeFrames = window.S100Live.subscribe(applyStreamFrame);
}

function unsubscribeFramesNow() {
  if (!unsubscribeFrames) return;
  unsubscribeFrames();
  unsubscribeFrames = null;
}

function setPaused(nextPaused) {
  paused = nextPaused;
  elements.pause.setAttribute("aria-pressed", String(paused));
  elements.pause.textContent = paused ? "▶" : "Ⅱ";
  elements.pause.title = paused ? "继续雷达视图" : "暂停雷达视图";
  if (paused) unsubscribeFramesNow();
  else subscribeFrames();
}

// The shared connection reports its own state; surface it without touching
// the per-frame "laser · N 点" text while data is flowing.
window.addEventListener("s100:visual-status", (event) => {
  const status = event.detail || {};
  if (status.state === "reconnecting" || status.state === "hidden") {
    setStatus(`${status.message || "视觉流已断开"}…`, "waiting");
  } else if (status.state === "open" && !latestFrame) {
    setStatus("视觉流已连接，等待雷达数据", "waiting");
  }
});

elements.range.addEventListener("change", () => {
  rangeLimit = Number(elements.range.value);
  if (latestFrame) applyFrame(latestFrame);
});
elements.pause.addEventListener("click", () => setPaused(!paused));
for (const button of elements.viewButtons) {
  button.addEventListener("click", () => setCameraView(button.dataset.visualView));
}
document.addEventListener("visibilitychange", () => {
  if (document.visibilityState === "visible") {
    if (!paused) subscribeFrames();
    requestRender();
  }
});

async function initializeVisualization() {
  await loadVisualizationConfig();
  setupScene();
  await Promise.all([loadActiveMap(), loadActualRobotModel()]);
  subscribeFrames();
  requestRender();
}

// Switching the active map in the workbench must move the 3D floor too.
window.addEventListener("s100:status-update", (event) => {
  const status = event.detail?.status;
  if (!status) return;
  const key = status.active_map_id
    ? `${status.active_map_id}:${status.active_map_revision}` : "";
  if (key && key !== activeMapKey) loadActiveMap();
});
setInterval(loadActiveMap, 15000);

initializeVisualization();
