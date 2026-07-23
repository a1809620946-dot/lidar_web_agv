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
const activities = [];

function setConnection(isConnected) {
  connected = isConnected;
  elements.connection.classList.toggle("connected", isConnected);
  elements.connection.classList.toggle("disconnected", !isConnected);
  elements.connectionText.textContent = isConnected ? "已连接" : "连接中断";
  updateControls();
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
    button.disabled = !connected || busy || estop || !navReady;
  }
  elements.fineButton.disabled = !connected || busy || estop;
  elements.cancelButton.disabled = !connected || (!busy && state !== "DOCKED");
  elements.resetButton.disabled = !connected || !estop;
  elements.stopButton.disabled = !connected;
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
}

async function api(path, options = {}) {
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
    const station = button.dataset.station;
    runCommand("/api/tasks", `已发送站点 ${station.toUpperCase()}`, { station });
  });
}

elements.fineButton.addEventListener("click", () => {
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

function connectStatusSocket() {
  clearTimeout(reconnectTimer);
  const protocol = location.protocol === "https:" ? "wss" : "ws";
  const socket = new WebSocket(`${protocol}://${location.host}/ws/status`);

  socket.addEventListener("open", () => setConnection(true));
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
