const stateLabels = {
  STARTING: "启动中",
  IDLE: "待命",
  COARSE: "粗导航",
  FINE: "视觉精停",
  DOCKED: "已到站",
  CANCELING: "正在取消",
  ESTOP: "急停锁定",
  ERROR: "服务异常",
};

const phaseTitles = {
  STARTING: "服务启动中",
  IDLE: "车辆待命",
  COARSE: "正在前往目标站",
  FINE: "正在视觉精停",
  DOCKED: "车辆已到站",
  CANCELING: "正在取消任务",
  ESTOP: "车辆急停",
  ERROR: "服务异常",
};

const moduleStateLabels = {
  running: "运行中",
  starting: "启动中",
  external: "外部运行",
  stopped: "已停止",
  failed: "异常",
};

const elements = {
  connection: document.querySelector("#connection"),
  connectionText: document.querySelector("#connectionText"),
  statusTitle: document.querySelector("#statusTitle"),
  stateValue: document.querySelector("#stateValue"),
  targetValue: document.querySelector("#targetValue"),
  distanceValue: document.querySelector("#distanceValue"),
  markerValue: document.querySelector("#markerValue"),
  statusMessage: document.querySelector("#statusMessage"),
  navStatus: document.querySelector("#navStatus"),
  moduleRows: [...document.querySelectorAll("[data-module]")],
  startAllButton: document.querySelector("#startAllButton"),
  stopAllButton: document.querySelector("#stopAllButton"),
  moduleLogDialog: document.querySelector("#moduleLogDialog"),
  moduleLogTitle: document.querySelector("#moduleLogTitle"),
  moduleLogOutput: document.querySelector("#moduleLogOutput"),
  closeLogButton: document.querySelector("#closeLogButton"),
  refreshLogButton: document.querySelector("#refreshLogButton"),
  stationButtons: [...document.querySelectorAll("[data-station]")],
  fineButton: document.querySelector("#fineButton"),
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
const busyModules = new Set();
const activities = [];

function setConnection(isConnected) {
  connected = isConnected;
  elements.connection.classList.toggle("connected", isConnected);
  elements.connection.classList.toggle("disconnected", !isConnected);
  elements.connectionText.textContent = isConnected ? "已连接" : "连接中断";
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

function updateControls() {
  const state = currentStatus?.state ?? "STARTING";
  const busy = ["COARSE", "FINE", "CANCELING"].includes(state);
  const estop = Boolean(currentStatus?.estop_active);
  const navReady = Boolean(currentStatus?.nav_available);

  for (const button of elements.stationButtons) {
    button.disabled = !connected || busy || estop || !navReady || automationBlockedByTeleop;
  }
  elements.fineButton.disabled = !connected || busy || estop || automationBlockedByTeleop;
  elements.cancelButton.disabled = !connected || (!busy && state !== "DOCKED");
  elements.resetButton.disabled = !connected || !estop;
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

function renderStatus(status) {
  currentStatus = status;
  const state = status.state ?? "ERROR";
  const stateLabel = stateLabels[state] ?? state;
  const target = status.target_station ? status.target_station.toUpperCase() : "--";
  const markerSeen = status.fine_marker_seen || status.marker_visible;

  elements.statusTitle.textContent = phaseTitles[state] ?? "车辆状态";
  elements.stateValue.textContent = stateLabel;
  elements.stateValue.className = `state-value state-${state.toLowerCase()}`;
  elements.targetValue.textContent = target;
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
  elements.navStatus.textContent = status.nav_available ? "NAV2 就绪" : "NAV2 未连接";
  elements.navStatus.classList.toggle("ready", Boolean(status.nav_available));

  const signature = `${state}|${target}|${status.last_message}`;
  if (signature !== previousSignature) {
    addActivity(status.last_message || `${stateLabel} · ${target}`);
    previousSignature = signature;
  }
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

for (const button of elements.stationButtons) {
  button.addEventListener("click", () => {
    if (automationBlockedByTeleop) return;
    const station = button.dataset.station;
    runCommand("/api/tasks", `已发送站点 ${station.toUpperCase()}`, { station });
  });
}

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

elements.fineButton.addEventListener("click", () => {
  if (automationBlockedByTeleop) return;
  runCommand("/api/tasks/fine", "已请求直接精停");
});

elements.cancelButton.addEventListener("click", () => {
  runCommand("/api/tasks/cancel", "正在取消任务");
});

elements.stopButton.addEventListener("click", () => {
  runCommand("/api/emergency-stop", "急停已发送");
});

elements.resetButton.addEventListener("click", () => {
  runCommand("/api/emergency-stop/reset", "正在复位急停");
});

elements.clearLogButton.addEventListener("click", () => {
  activities.length = 0;
  renderActivities();
});

window.addEventListener("s100:teleop-state", (event) => {
  automationBlockedByTeleop = Boolean(event.detail?.blocking);
  updateControls();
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

renderActivities();
connectStatusSocket();
refreshModules();
scheduleModulePoll();
