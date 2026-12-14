const stateLabels = {
  STARTING: "启动中",
  IDLE: "待命",
  PREPARING: "准备中",
  COARSE: "粗导航",
  FINE: "视觉精停",
  DOCK_ALIGN: "码头对齐",
  DOCK_WAIT: "等待标签",
  DOCKING: "视觉精停",
  STOPPING: "停车确认",
  CONVEYOR_TASK: "传送带执行",
  RETURN: "倒车返航",
  RETREAT_VISUAL: "视觉倒退退出",
  RETURN_TURN: "交接区转向",
  DOCKED: "已到站",
  CANCELING: "正在取消",
  ESTOP: "急停锁定",
  FAULT: "停车未确认 · FAULT",
  ERROR: "服务异常",
  MAPPING: "建图中",
  CALIBRATING: "IMU 校准",
};

const moduleStateLabels = {
  running: "运行中",
  starting: "启动中",
  external: "外部运行",
  stopped: "已停止",
  failed: "异常",
};

// Plan 72 §6.2 B: one NAV_DOCK task always reports these seven segments.  A
// docking success is an intermediate result, never the end of the task.
// Plan 123 C06: the conveyor step sits between the docking stop and the return,
// so a mission that ran a belt task can never look like it went straight from
// "精停停车" to "倒车返航".
const DOCK_STEPS = [
  { phase: "NAVIGATING", label: "粗导航" },
  { phase: "WAIT_MARKER", label: "等标签" },
  { phase: "DOCKING", label: "精停" },
  { phase: "DOCK_STOP_CONFIRM", label: "精停停车" },
  { phase: "CONVEYOR_TASK", label: "传送带执行" },
  { phase: "RETURN_REVERSE", label: "倒车返航" },
  { phase: "AT_DOCK", label: "返航停车" },
];

// Plan 79: the visual experiment adds a retreat, an optional handover-area turn
// and two separate stop proofs.  The step list is chosen from the frozen return
// mode of the running mission, never guessed from the phase alone.
const DOCK_VISUAL_STEPS = [
  { phase: "NAVIGATING", label: "粗导航" },
  { phase: "WAIT_MARKER", label: "等标签" },
  { phase: "DOCKING", label: "精停" },
  { phase: "DOCK_STOP_CONFIRM", label: "精停停车" },
  { phase: "CONVEYOR_TASK", label: "传送带执行" },
  { phase: "VISUAL_RETREAT", label: "视觉倒退" },
  { phase: "RETREAT_STOP_CONFIRM", label: "倒退停车" },
  { phase: "RETURN_TURN", label: "交接区转向" },
  { phase: "AT_DOCK", label: "完成" },
];

const DOCK_PHASE_INDEX = {
  COARSE: 0,
  NAVIGATING: 0,
  DOCK_GATE_ALIGN: 1,
  WAIT_MARKER: 1,
  DOCKING: 2,
  DOCK_STOP_CONFIRM: 3,
  CONVEYOR_TASK: 4,
  RETURN_REVERSE: 5,
  RETURN_STOP_CONFIRM: 6,
  AT_DOCK: 6,
};

const DOCK_VISUAL_PHASE_INDEX = {
  COARSE: 0,
  NAVIGATING: 0,
  DOCK_GATE_ALIGN: 1,
  WAIT_MARKER: 1,
  DOCKING: 2,
  DOCK_STOP_CONFIRM: 3,
  CONVEYOR_TASK: 4,
  VISUAL_RETREAT: 5,
  RETREAT_STOP_CONFIRM: 6,
  RETURN_TURN: 7,
  RETURN_STOP_CONFIRM: 8,
  AT_DOCK: 8,
};

// Controller states that own a mission or a motion slot; only these may offer
// "cancel".  MAPPING is deliberately absent: it is not a navigation task.
const ACTIVE_MOTION_STATES = new Set([
  "PREPARING", "COARSE", "FINE", "CANCELING", "STOPPING",
  "DOCK_ALIGN", "DOCK_WAIT", "DOCKING", "CONVEYOR_TASK", "RETURN",
  "RETREAT_VISUAL", "RETURN_TURN",
]);

const PAGES = ["map", "docking", "system"];

const elements = {
  connection: document.querySelector("#connection"),
  connectionText: document.querySelector("#connectionText"),
  stateValue: document.querySelector("#stateValue"),
  targetValue: document.querySelector("#targetValue"),
  batteryVoltage: document.querySelector("#batteryVoltage"),
  distanceValue: document.querySelector("#distanceValue"),
  markerValue: document.querySelector("#markerValue"),
  statusMessage: document.querySelector("#statusMessage"),
  dockProgress: document.querySelector("#dockProgress"),
  navStatus: document.querySelector("#navStatus"),
  pageButtons: [...document.querySelectorAll("[data-app-page]")],
  pagePanels: [...document.querySelectorAll("[data-app-panel]")],
  moduleRows: [...document.querySelectorAll("[data-module]")],
  startAllButton: document.querySelector("#startAllButton"),
  stopAllButton: document.querySelector("#stopAllButton"),
  moduleLogDialog: document.querySelector("#moduleLogDialog"),
  moduleLogTitle: document.querySelector("#moduleLogTitle"),
  moduleLogOutput: document.querySelector("#moduleLogOutput"),
  closeLogButton: document.querySelector("#closeLogButton"),
  refreshLogButton: document.querySelector("#refreshLogButton"),
  cancelButton: document.querySelector("#cancelButton"),
  resetButton: document.querySelector("#resetButton"),
  stopButton: document.querySelector("#stopButton"),
  clearLogButton: document.querySelector("#clearLogButton"),
  activityLog: document.querySelector("#activityLog"),
  toast: document.querySelector("#toast"),
};

let connected = false;
let currentStatus = null;
let previousSignature = "";
let reconnectTimer = null;
let toastTimer = null;
let modulePollTimer = null;
let moduleStatus = null;
let activeLogModule = null;
let automationBlockedByTeleop = false;
let currentPage = "map";
const busyModules = new Set();
const activities = [];

function setConnection(isConnected) {
  connected = isConnected;
  elements.connection.classList.toggle("connected", isConnected);
  elements.connection.classList.toggle("disconnected", !isConnected);
  elements.connectionText.textContent = isConnected ? "已连接" : "连接中断";
  if (!isConnected) elements.batteryVoltage.textContent = "--";
  updateControls();
  renderModules();
  window.dispatchEvent(new CustomEvent("s100:status-connection", {
    detail: { connected: isConnected },
  }));
}

function showToast(message, isError = false) {
  clearTimeout(toastTimer);
  elements.toast.textContent = message;
  elements.toast.classList.toggle("error", isError);
  elements.toast.classList.add("visible");
  toastTimer = setTimeout(() => elements.toast.classList.remove("visible"), 2600);
}

function addActivity(message) {
  if (!message) return;
  activities.unshift({
    time: new Date().toLocaleTimeString("zh-CN", { hour12: false }),
    message,
  });
  activities.splice(30);
  renderActivities();
}

function renderActivities() {
  elements.activityLog.replaceChildren();
  if (activities.length === 0) {
    const item = document.createElement("li");
    item.className = "empty-log";
    item.textContent = "暂无事件";
    elements.activityLog.append(item);
    return;
  }

  for (const activity of activities) {
    const item = document.createElement("li");
    const time = document.createElement("time");
    const message = document.createElement("span");
    time.textContent = activity.time;
    message.textContent = activity.message;
    item.append(time, message);
    elements.activityLog.append(item);
  }
}

// Plan 72 §6.1 A/B: 地图与任务 / 精停调试 / 系统状态 are the only three main
// entries.  The hash keeps a reload on the same page; no page launches motion.
function setPage(page, { persist = true } = {}) {
  const next = PAGES.includes(page) ? page : "map";
  const changed = currentPage !== next;
  currentPage = next;
  for (const button of elements.pageButtons) {
    const selected = button.dataset.appPage === next;
    button.classList.toggle("is-selected", selected);
    button.setAttribute("aria-selected", String(selected));
  }
  for (const panel of elements.pagePanels) {
    panel.hidden = panel.dataset.appPanel !== next;
  }
  if (persist && location.hash !== `#${next}`) {
    history.replaceState(null, "", `#${next}`);
  }
  // Switching entries starts at the top; otherwise a long docking page would
  // leave the map page scrolled past its own header.
  if (changed && typeof window.scrollTo === "function") window.scrollTo(0, 0);
  window.dispatchEvent(new CustomEvent("s100:page", { detail: { page: next } }));
}

function pageFromHash() {
  return (location.hash || "").replace(/^#/, "") || "map";
}

function updateControls() {
  const state = currentStatus?.state ?? "STARTING";
  const active = ACTIVE_MOTION_STATES.has(state);
  const estop = Boolean(currentStatus?.estop_active);
  const hasMission = Boolean(currentStatus?.mission_id) || active;

  elements.cancelButton.disabled =
    !connected || (!hasMission && state !== "DOCKED");
  const fault = state === "FAULT" && !estop;
  elements.resetButton.textContent = fault ? "复核停车" : "复位急停";
  elements.resetButton.disabled = !connected || (fault ? !currentStatus.base_fresh : !estop);
  elements.stopButton.disabled = !connected;
}

function renderModules(payload = moduleStatus) {
  if (payload) moduleStatus = payload;
  const modules = new Map((moduleStatus?.modules ?? []).map((item) => [item.name, item]));

  for (const row of elements.moduleRows) {
    const name = row.dataset.module;
    const module = modules.get(name);
    const state = module?.state ?? "stopped";
    const busy = busyModules.has(name);
    const navLocksModule = Boolean(moduleStatus?.nav_available) && ["base", "lidar"].includes(name);
    row.dataset.state = state;
    row.querySelector("[data-module-state]").textContent = moduleStateLabels[state] ?? "未知";

    const startButton = row.querySelector('[data-module-action="start"]');
    const stopButton = row.querySelector('[data-module-action="stop"]');
    const restartButton = row.querySelector('[data-module-action="restart"]');
    const logButton = row.querySelector('[data-module-action="logs"]');
    startButton.disabled =
      !connected || busy || automationBlockedByTeleop
      || ["running", "starting", "external"].includes(state);
    stopButton.disabled =
      !connected || busy || automationBlockedByTeleop || !module?.managed || navLocksModule;
    restartButton.disabled =
      !connected || busy || automationBlockedByTeleop || !module?.managed || navLocksModule;
    logButton.disabled = !connected;
  }

  const managedCount = (moduleStatus?.modules ?? []).filter((item) => item.managed).length;
  const startableCount = (moduleStatus?.modules ?? []).filter(
    (item) => ["stopped", "failed"].includes(item.state),
  ).length;
  elements.startAllButton.disabled =
    !connected || automationBlockedByTeleop || busyModules.has("all") || startableCount === 0;
  elements.stopAllButton.disabled =
    !connected || automationBlockedByTeleop || busyModules.has("all")
    || managedCount === 0 || Boolean(moduleStatus?.nav_available);
}

async function refreshModules({ silent = true } = {}) {
  try {
    const payload = await api("/api/modules", { method: "GET" });
    renderModules(payload);
  } catch (error) {
    if (!silent) showToast(error.message, true);
  }
}

function scheduleModulePoll() {
  clearTimeout(modulePollTimer);
  modulePollTimer = setTimeout(async () => {
    if (document.visibilityState === "visible") await refreshModules();
    scheduleModulePoll();
  }, 2500);
}

async function runModuleAction(name, action) {
  busyModules.add(name);
  renderModules();
  try {
    const label = name === "all"
      ? "全部模块"
      : elements.moduleRows.find((row) => row.dataset.module === name)
        ?.querySelector(".module-identity strong").textContent;
    const path = name === "all"
      ? `/api/modules/all/${action}`
      : `/api/modules/${name}/${action}`;
    await api(path);
    const actionLabel = { start: "启动", stop: "停止", restart: "重启" }[action];
    showToast(`${label}${actionLabel}命令已发送`);
    addActivity(`${label}${actionLabel}命令已发送`);
  } catch (error) {
    showToast(error.message, true);
  } finally {
    busyModules.delete(name);
    await new Promise((resolve) => setTimeout(resolve, 600));
    await refreshModules();
  }
}

async function refreshModuleLogs() {
  if (!activeLogModule) return;
  elements.moduleLogOutput.textContent = "正在读取";
  try {
    const payload = await api(`/api/modules/${activeLogModule}/logs?lines=120`, {
      method: "GET",
    });
    elements.moduleLogOutput.textContent = payload.logs.trim() || "暂无日志";
    elements.moduleLogOutput.scrollTop = elements.moduleLogOutput.scrollHeight;
  } catch (error) {
    elements.moduleLogOutput.textContent = error.message;
  }
}

async function openModuleLogs(name) {
  activeLogModule = name;
  const row = elements.moduleRows.find((item) => item.dataset.module === name);
  elements.moduleLogTitle.textContent = `${row.querySelector(".module-identity strong").textContent}日志`;
  elements.moduleLogDialog.showModal();
  await refreshModuleLogs();
}

function renderDockProgress(status) {
  const bar = elements.dockProgress;
  const dock = status?.dock_mission;
  const kind = status?.mission_kind;
  // ``dock_mission`` is cleared on success/failure; after that the mission
  // history owns the six-step record, not the live bar.  While the failure is
  // being written, do not fall back to "粗导航" for a task that already ended.
  const terminal = ["FAILED", "CANCELED", "ESTOP"].includes(status?.state);
  const isDockMission = Boolean(dock)
    || (kind === "NAV_DOCK" && Boolean(status?.mission_id) && !terminal);
  if (!isDockMission) {
    bar.hidden = true;
    bar.replaceChildren();
    return;
  }
  bar.hidden = false;
  bar.replaceChildren();

  const visual = dock?.return_mode === "visual_reverse";
  const steps = visual ? DOCK_VISUAL_STEPS : DOCK_STEPS;
  const indexMap = visual ? DOCK_VISUAL_PHASE_INDEX : DOCK_PHASE_INDEX;
  const state = status?.state ?? "";
  const raw = dock?.phase
    || (status?.mission_id ? "NAVIGATING" : (state === "SUCCEEDED" ? "AT_DOCK" : "NAVIGATING"));
  const failed = raw === "FAILED" || state === "FAILED";
  const failurePhase = dock?.failure?.phase;
  // Plan 123 C06: a phase this build does not know must not silently claim the
  // task is still in "粗导航".  -1 means "recognised nothing", which renders no
  // current step and an explicit note instead of a wrong one.
  const failureKnown = failed && failurePhase
    && indexMap[failurePhase] !== undefined;
  const rawKnown = indexMap[raw] !== undefined;
  const index = failureKnown ? indexMap[failurePhase]
    : (rawKnown ? indexMap[raw] : -1);
  const complete = raw === "AT_DOCK" && state === "SUCCEEDED";

  steps.forEach((step, position) => {
    const item = document.createElement("span");
    item.className = "dock-step";
    if (complete || (index >= 0 && position < index)) item.classList.add("is-done");
    if (!complete && position === index) item.classList.add("is-current");
    if (failed && position === index) item.classList.add("is-failed");
    item.dataset.step = step.phase;
    item.textContent = `${position + 1} ${step.label}`;
    bar.append(item);
  });

  const note = document.createElement("span");
  note.className = "dock-progress-note";
  if (failed) {
    note.classList.add("is-error");
    note.textContent = `已中止于${steps[index]?.label || "未知阶段"}`
      + (dock?.failure?.code ? `（${dock.failure.code}）` : "");
  } else if (complete) {
    note.textContent = visual
      ? (dock?.turn?.target_deg !== null && dock?.turn?.target_deg !== undefined
        ? "整项完成（已回到交接区并转向停稳）"
        : "整项完成（已回到交接区并停稳）")
      : "整项完成（已回到交接点）";
  } else if (index < 0) {
    note.classList.add("is-error");
    note.textContent = `当前阶段无法识别（${raw}），可能页面与控制器版本不一致`;
  } else if (index === 3) {
    // The docking success is real but the task is not: say so explicitly
    // instead of showing a completed progress bar (plan 72 §6.2 B).
    note.textContent = visual
      ? "精停已达标，仍待传送带执行与视觉倒退；整项未完成"
      : "精停已达标，仍待传送带执行与倒车返航；整项未完成";
  } else if (index === 4) {
    // Plan 123 C06: the belt flow is its own stage and must never look like
    // the vehicle is already reversing.
    note.textContent = "正在执行传送带流程；完成且输出停止后才会倒车";
  } else if (raw === "RETURN_STOP_CONFIRM"
      || raw === "RETREAT_STOP_CONFIRM") {
    note.textContent = visual ? "倒退停车确认中" : "返航停车确认中";
  } else if (visual && raw === "RETURN_TURN") {
    note.textContent = "交接区转向中（标签可能离开画面，属正常）";
  }
  if (note.textContent) bar.append(note);
  bar.dataset.phase = raw;
  bar.dataset.failed = failed ? "1" : "";
}

function renderStatus(status) {
  currentStatus = status;
  const state = status.state ?? "ERROR";
  const stateLabel = stateLabels[state] ?? state;
  const target = status.target_station ? status.target_station.toUpperCase() : "--";
  const markerSeen = status.fine_marker_seen || status.marker_visible;

  elements.stateValue.textContent = stateLabel;
  elements.stateValue.className = `state-value state-${state.toLowerCase()}`;
  elements.targetValue.textContent = target;
  elements.batteryVoltage.textContent = Number.isFinite(status.battery_voltage_v)
    ? `${status.battery_voltage_v.toFixed(2)} V`
    : "--";
  elements.distanceValue.textContent = markerSeen
    ? `${Number(status.marker_distance).toFixed(3)} m`
    : "--";
  if (!status.camera_available) {
    elements.markerValue.textContent = "相机未连接";
  } else if (!status.aruco_available) {
    elements.markerValue.textContent = "检测器未连接";
  } else {
    elements.markerValue.textContent = status.marker_visible ? "已识别" : "等待标签";
  }
  elements.statusMessage.textContent = status.last_message ?? "";
  if (state === "FAULT") {
    const failure = status.failure || {};
    const age = failure.feedback?.odom_age_s;
    elements.statusMessage.textContent = [
      failure.failure_phase, failure.trigger_code, failure.root_cause,
      Number.isFinite(age) ? `故障时轮速年龄 ${age} s` : "",
      status.last_message?.includes("复核") ? status.last_message : "",
      status.base_fresh ? "确认车体和传送带静止后，由管理员复核停车" : "等待底盘里程计恢复",
    ].filter(Boolean).join(" · ");
  }
  elements.navStatus.textContent = status.nav_available ? "NAV2 就绪" : "NAV2 未连接";
  elements.navStatus.classList.toggle("ready", Boolean(status.nav_available));

  const signature = `${state}|${target}|${status.last_message}`;
  if (signature !== previousSignature) {
    addActivity(status.last_message || `${stateLabel} · ${target}`);
    previousSignature = signature;
  }
  renderDockProgress(status);
  updateControls();
  window.dispatchEvent(new CustomEvent("s100:status-update", {
    detail: { status },
  }));
}

async function api(path, options = {}) {
  if (window.s100Api) {
    return window.s100Api(path, {
      ...options,
      method: options.method ?? "POST",
    });
  }
  const response = await fetch(path, {
    method: options.method ?? "POST",
    headers: { "Content-Type": "application/json" },
    body: options.body ? JSON.stringify(options.body) : undefined,
  });
  const payload = await response.json().catch(() => ({}));
  if (!response.ok) {
    throw new Error(payload.message || `请求失败 (${response.status})`);
  }
  return payload;
}

async function runCommand(path, message, body) {
  try {
    await api(path, { body });
    showToast(message);
  } catch (error) {
    showToast(error.message, true);
  }
}

for (const button of elements.pageButtons) {
  button.addEventListener("click", () => setPage(button.dataset.appPage));
}
window.addEventListener("hashchange", () => setPage(pageFromHash(), { persist: false }));

for (const row of elements.moduleRows) {
  for (const button of row.querySelectorAll("[data-module-action]")) {
    button.addEventListener("click", () => {
      const action = button.dataset.moduleAction;
      if (action === "logs") {
        openModuleLogs(row.dataset.module);
      } else {
        runModuleAction(row.dataset.module, action);
      }
    });
  }
}

elements.startAllButton.addEventListener("click", () => runModuleAction("all", "start"));
elements.stopAllButton.addEventListener("click", () => runModuleAction("all", "stop"));
elements.closeLogButton.addEventListener("click", () => elements.moduleLogDialog.close());
elements.refreshLogButton.addEventListener("click", refreshModuleLogs);
elements.moduleLogDialog.addEventListener("click", (event) => {
  if (event.target === elements.moduleLogDialog) elements.moduleLogDialog.close();
});

elements.cancelButton.addEventListener("click", () => {
  runCommand("/api/tasks/cancel", "正在取消任务");
});

elements.stopButton.addEventListener("click", () => {
  runCommand("/api/emergency-stop", "急停已发送");
});

elements.resetButton.addEventListener("click", () => {
  if (currentStatus?.state === "FAULT" && !currentStatus.estop_active) {
    runCommand("/api/v1/stop/recheck", "正在复核停车，请等待待命状态");
    return;
  }
  runCommand("/api/emergency-stop/reset", "正在复位急停");
});

elements.clearLogButton.addEventListener("click", () => {
  activities.length = 0;
  renderActivities();
});

window.addEventListener("s100:teleop-state", (event) => {
  automationBlockedByTeleop = Boolean(event.detail?.blocking);
  updateControls();
  renderModules();
});

function connectStatusSocket() {
  clearTimeout(reconnectTimer);
  const protocol = location.protocol === "https:" ? "wss" : "ws";
  const socket = new WebSocket(`${protocol}://${location.host}/ws/status`);

  socket.addEventListener("open", () => {
    setConnection(true);
    refreshModules();
  });
  socket.addEventListener("message", (event) => {
    try {
      renderStatus(JSON.parse(event.data));
    } catch (error) {
      showToast("状态数据解析失败", true);
    }
  });
  socket.addEventListener("close", () => {
    setConnection(false);
    reconnectTimer = setTimeout(connectStatusSocket, 1500);
  });
  socket.addEventListener("error", () => socket.close());
}

setPage(pageFromHash(), { persist: false });
renderActivities();
connectStatusSocket();
refreshModules();
scheduleModulePoll();
