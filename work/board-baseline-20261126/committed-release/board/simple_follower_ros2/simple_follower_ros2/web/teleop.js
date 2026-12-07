const TELEOP_INTERVAL_MS = 100;
const MAX_BUFFERED_BYTES = 4096;
const CONTROL_CODES = new Set(["KeyW", "KeyA", "KeyS", "KeyD", "Space"]);
const KEY_DIRECTIONS = {
  KeyW: "forward",
  KeyA: "left",
  KeyS: "backward",
  KeyD: "right",
};

const teleopElements = {
  toggle: document.querySelector("#teleopToggle"),
  panel: document.querySelector("#teleopPanel"),
  outputBadge: document.querySelector("#teleopOutputBadge"),
  state: document.querySelector("#teleopState"),
  command: document.querySelector("#teleopCommand"),
  deadman: document.querySelector("#teleopDeadman"),
  deadmanState: document.querySelector("#teleopDeadmanState"),
  exit: document.querySelector("#teleopExit"),
  directionButtons: [...document.querySelectorAll("[data-teleop-direction]")],
};

const teleopErrorLabels = {
  controller_busy: "另一个页面正在使用手动驾驶",
  output_ack_required: "实车速度输出未确认",
  base_unavailable: "底盘未就绪，不能启用手动驾驶",
  nav_available: "NAV2 正在运行，请先停止 NAV2",
  robot_busy: "车辆任务未结束，不能启用手动驾驶",
  estop_active: "急停已锁定，请先复位",
  ros_graph_unavailable: "ROS 图状态不可用",
  claim_timeout: "控制权申请超时",
  claim_required: "控制协议不匹配",
  invalid_json: "控制消息格式异常",
  invalid_message: "控制消息格式异常",
  invalid_input: "方向输入不合法",
  invalid_deadman: "安全按键状态不合法",
  invalid_sequence: "控制序号不合法",
  stale_sequence: "控制消息顺序异常",
  rate_limited: "控制消息过于频繁，已自动释放",
  lease_required: "手动驾驶控制权已释放",
  unknown_message: "控制协议不匹配",
};

let statusConnected = document.querySelector("#connection")?.classList.contains("connected") ?? false;
let teleopSocket = null;
let socketGeneration = 0;
let connectTimer = null;
let controlTimer = null;
let teleopClaimed = false;
let teleopBlocksAutomation = false;
let sequence = 0;
let panelState = "closed";
let verifiedOutputMode = null;
let lastIntentSignature = "";
const pressedKeys = new Set();
const pointerDirections = new Map();

function setPanelState(state, message) {
  panelState = state;
  teleopElements.panel.dataset.state = state;
  if (teleopElements.state.textContent !== message) {
    teleopElements.state.textContent = message;
  }
  updateToggle();
}

function setOutputBadge(state, message) {
  teleopElements.outputBadge.dataset.state = state;
  teleopElements.outputBadge.textContent = message;
}

function outputModeFromPayload(payload) {
  if (payload.mode === "live" && payload.output_enabled === true) return "live";
  if (payload.mode === "dry_run" && payload.output_enabled === false) return "dry_run";
  return null;
}

function showOutputMode(mode) {
  if (mode === "live") {
    setOutputBadge("live", "实车控制 · 速度已启用");
  } else if (mode === "dry_run") {
    setOutputBadge("safe", "模拟控制 · 不输出速度");
  }
}

function setClaimed(claimed) {
  teleopClaimed = claimed;
  teleopBlocksAutomation = claimed;
  for (const button of teleopElements.directionButtons) {
    button.disabled = !claimed;
  }
  teleopElements.toggle.classList.toggle("is-selected", claimed);
  teleopElements.toggle.setAttribute("aria-pressed", String(claimed));
  window.dispatchEvent(new CustomEvent("s100:teleop-state", {
    detail: { claimed, blocking: teleopBlocksAutomation },
  }));
  updateToggle();
}

function setAutomationBlocked(blocked) {
  teleopBlocksAutomation = blocked;
  window.dispatchEvent(new CustomEvent("s100:teleop-state", {
    detail: { claimed: teleopClaimed, blocking: blocked },
  }));
}

function updateToggle() {
  const waiting = panelState === "connecting" || panelState === "claiming";
  teleopElements.toggle.disabled = !statusConnected || waiting;
}

function openPanel() {
  teleopElements.panel.hidden = false;
  teleopElements.toggle.setAttribute("aria-expanded", "true");
}

function hidePanel() {
  teleopElements.panel.hidden = true;
  teleopElements.toggle.setAttribute("aria-expanded", "false");
}

function isTypingTarget(target) {
  return target instanceof HTMLElement && (
    target.matches("input, textarea, select") || target.isContentEditable
  );
}

function clampAxis(value) {
  return Math.max(-1, Math.min(1, value));
}

function currentIntent(forceStop = false) {
  if (forceStop) {
    return { forward: 0, turn: 0, deadman: false };
  }

  const keyboardDeadman = pressedKeys.has("Space");
  let forward = 0;
  let turn = 0;
  if (keyboardDeadman) {
    forward += Number(pressedKeys.has("KeyW")) - Number(pressedKeys.has("KeyS"));
    turn += Number(pressedKeys.has("KeyA")) - Number(pressedKeys.has("KeyD"));
  }

  for (const { direction } of pointerDirections.values()) {
    if (direction === "forward") forward += 1;
    if (direction === "backward") forward -= 1;
    if (direction === "left") turn += 1;
    if (direction === "right") turn -= 1;
  }

  return {
    forward: clampAxis(forward),
    turn: clampAxis(turn),
    deadman: keyboardDeadman || pointerDirections.size > 0,
  };
}

function intentLabel(intent) {
  if (!intent.deadman || (intent.forward === 0 && intent.turn === 0)) return "停止";
  const parts = [];
  if (intent.forward > 0) parts.push("前进");
  if (intent.forward < 0) parts.push("后退");
  if (intent.turn > 0) parts.push("左转");
  if (intent.turn < 0) parts.push("右转");
  return parts.join(" + ");
}

function renderIntent(intent = currentIntent()) {
  teleopElements.command.textContent = intentLabel(intent);
  const keyboardDeadman = pressedKeys.has("Space");
  const touchDeadman = pointerDirections.size > 0;
  teleopElements.deadman.dataset.active = String(intent.deadman);
  teleopElements.deadmanState.textContent = keyboardDeadman
    ? "已按下"
    : touchDeadman ? "触控按下" : "未按下";

  const activeDirections = new Set();
  if (keyboardDeadman) {
    for (const [code, direction] of Object.entries(KEY_DIRECTIONS)) {
      if (pressedKeys.has(code)) activeDirections.add(direction);
    }
  }
  for (const { direction } of pointerDirections.values()) {
    activeDirections.add(direction);
  }
  for (const button of teleopElements.directionButtons) {
    const active = activeDirections.has(button.dataset.teleopDirection);
    button.dataset.active = String(active);
    button.setAttribute("aria-pressed", String(active));
  }
}

function sendOn(socket, payload) {
  if (socket?.readyState !== WebSocket.OPEN || socket.bufferedAmount > MAX_BUFFERED_BYTES) {
    return false;
  }
  try {
    socket.send(JSON.stringify(payload));
    return true;
  } catch (_error) {
    return false;
  }
}

function nextSequence() {
  const value = sequence;
  sequence += 1;
  return value;
}

function handleBlockedTransport() {
  releaseTeleop("控制连接阻塞，已自动释放", { hide: false, releaseLease: false });
}

function sendIntent({ force = false, forceStop = false } = {}) {
  const intent = currentIntent(forceStop);
  renderIntent(intent);
  const signature = `${intent.forward}|${intent.turn}|${intent.deadman}`;
  if (!teleopClaimed || (!force && signature === lastIntentSignature)) return true;
  const sent = sendOn(teleopSocket, {
    type: "input",
    seq: nextSequence(),
    ...intent,
  });
  if (!sent) {
    handleBlockedTransport();
    return false;
  }
  lastIntentSignature = signature;
  return true;
}

function sendHeartbeat() {
  if (!teleopClaimed) return;
  if (!sendOn(teleopSocket, { type: "heartbeat", seq: nextSequence() })) {
    handleBlockedTransport();
  }
}

function startControlTimer() {
  clearInterval(controlTimer);
  controlTimer = setInterval(() => {
    const intent = currentIntent();
    if (intent.deadman) {
      sendIntent({ force: true });
    } else {
      sendHeartbeat();
    }
  }, TELEOP_INTERVAL_MS);
}

function stopControlTimer() {
  clearInterval(controlTimer);
  controlTimer = null;
}

function stopConnectTimer() {
  clearTimeout(connectTimer);
  connectTimer = null;
}

function clearInputState() {
  pressedKeys.clear();
  const pointers = [...pointerDirections.entries()];
  pointerDirections.clear();
  for (const [pointerId, { button }] of pointers) {
    try {
      if (button.hasPointerCapture(pointerId)) button.releasePointerCapture(pointerId);
    } catch (_error) {
      // Pointer capture can already be gone after a system gesture.
    }
  }
  lastIntentSignature = "";
  renderIntent({ forward: 0, turn: 0, deadman: false });
}

function releasePointer(event) {
  if (!pointerDirections.delete(event.pointerId)) return;
  event.preventDefault();
  sendIntent();
}

function releaseTeleop(message, { hide = false, releaseLease = true } = {}) {
  const socket = teleopSocket;
  const heldLease = teleopClaimed;

  if (heldLease && socket?.readyState === WebSocket.OPEN) {
    const stopped = sendOn(socket, {
      type: "input",
      seq: nextSequence(),
      forward: 0,
      turn: 0,
      deadman: false,
    });
    if (stopped && releaseLease) sendOn(socket, { type: "release" });
  }

  stopConnectTimer();
  stopControlTimer();
  clearInputState();
  setClaimed(false);
  teleopSocket = null;
  socketGeneration += 1;
  if (socket && socket.readyState < WebSocket.CLOSING) {
    try {
      socket.close(1000, "client_release");
    } catch (_error) {
      // The server watchdog remains the final release path.
    }
  }

  setPanelState("released", message);
  if (hide) hidePanel();
}

function failClosed(socket, message) {
  verifiedOutputMode = null;
  setOutputBadge("error", "输出配置不安全");
  setPanelState("error", message);
  stopConnectTimer();
  stopControlTimer();
  clearInputState();
  setClaimed(false);
  if (socket.readyState < WebSocket.CLOSING) socket.close(4002, "unsafe_output_mode");
}

function connectTeleop() {
  if (!statusConnected || teleopSocket) return;
  openPanel();
  verifiedOutputMode = null;
  sequence = 0;
  lastIntentSignature = "";
  setOutputBadge("waiting", "输出状态待确认");
  setPanelState("connecting", "正在连接手动驾驶");
  setAutomationBlocked(true);
  teleopElements.panel.focus({ preventScroll: true });

  const protocol = location.protocol === "https:" ? "wss" : "ws";
  const generation = ++socketGeneration;
  let socket;
  try {
    socket = new WebSocket(`${protocol}://${location.host}/ws/teleop`);
  } catch (_error) {
    setClaimed(false);
    setPanelState("error", "无法建立手动驾驶连接");
    return;
  }
  teleopSocket = socket;
  connectTimer = setTimeout(() => {
    if (generation === socketGeneration && socket === teleopSocket && !teleopClaimed) {
      releaseTeleop("手动驾驶连接超时，已自动释放", {
        hide: false,
        releaseLease: false,
      });
    }
  }, 3000);
  let terminalState = "released";
  let terminalMessage = "控制连接已释放";

  socket.addEventListener("open", () => {
    if (generation !== socketGeneration || socket !== teleopSocket) return;
    setPanelState("claiming", "正在申请手动控制权");
    if (!sendOn(socket, { type: "claim", accept_output: true })) handleBlockedTransport();
  });

  socket.addEventListener("message", (event) => {
    if (generation !== socketGeneration || socket !== teleopSocket) return;
    stopConnectTimer();
    let payload;
    try {
      payload = JSON.parse(event.data);
    } catch (_error) {
      terminalState = "error";
      terminalMessage = "控制状态解析失败";
      socket.close(4002, "invalid_server_message");
      return;
    }

    if (payload.type === "claimed") {
      const outputMode = outputModeFromPayload(payload);
      if (!outputMode || payload.owner !== true) {
        terminalState = "error";
        terminalMessage = "服务端输出模式不明确，控制已拒绝";
        failClosed(socket, terminalMessage);
        return;
      }
      verifiedOutputMode = outputMode;
      showOutputMode(outputMode);
      setClaimed(true);
      setPanelState(
        "claimed",
        outputMode === "live" ? "实车手动控制权已获取" : "模拟控制权已获取",
      );
      clearInputState();
      if (sendIntent({ force: true, forceStop: true })) startControlTimer();
      teleopElements.panel.focus({ preventScroll: true });
      return;
    }

    const payloadOutputMode = outputModeFromPayload(payload);
    if (!payloadOutputMode || (verifiedOutputMode && payloadOutputMode !== verifiedOutputMode)) {
      terminalState = "error";
      terminalMessage = "服务端输出模式发生变化，控制已释放";
      failClosed(socket, terminalMessage);
      return;
    }

    if (payload.type === "state") {
      if (!payload.owner) {
        terminalState = "released";
        terminalMessage = "手动控制权已由服务端释放";
        socket.close(4000, "lease_released");
        return;
      }
      const message = payload.active
        ? (verifiedOutputMode === "live" ? "手动速度指令已接收" : "模拟指令已接收")
        : (verifiedOutputMode === "live" ? "实车手动控制权已获取" : "模拟控制权已获取");
      setPanelState("claimed", message);
      return;
    }

    if (payload.type === "released") {
      terminalState = "released";
      terminalMessage = payload.reason === "watchdog_timeout"
        ? "控制心跳超时，已自动释放"
        : teleopErrorLabels[payload.reason] || "手动控制权已释放";
      stopControlTimer();
      clearInputState();
      setClaimed(false);
      setPanelState(terminalState, terminalMessage);
      teleopSocket = null;
      socketGeneration += 1;
      if (socket.readyState < WebSocket.CLOSING) socket.close(1000, "server_release");
      return;
    }

    if (payload.type === "error") {
      terminalState = payload.code === "controller_busy" ? "busy" : "error";
      terminalMessage = teleopErrorLabels[payload.code] || payload.message || "手动驾驶连接异常";
      stopControlTimer();
      clearInputState();
      setClaimed(false);
      setPanelState(terminalState, terminalMessage);
      if (socket.readyState < WebSocket.CLOSING) socket.close(4002, "protocol_error");
      return;
    }

    terminalState = "error";
    terminalMessage = "服务端控制状态不完整，已自动释放";
    if (socket.readyState < WebSocket.CLOSING) socket.close(4002, "unknown_server_message");
  });

  socket.addEventListener("error", () => {
    if (generation !== socketGeneration || socket !== teleopSocket) return;
    stopConnectTimer();
    terminalState = "error";
    terminalMessage = "手动驾驶连接异常";
    if (socket.readyState < WebSocket.CLOSING) socket.close();
  });

  socket.addEventListener("close", () => {
    if (generation !== socketGeneration || socket !== teleopSocket) return;
    stopConnectTimer();
    stopControlTimer();
    clearInputState();
    setClaimed(false);
    teleopSocket = null;
    if (!teleopElements.panel.hidden) {
      showOutputMode(verifiedOutputMode);
      setPanelState(terminalState, terminalMessage);
    }
  });
}

function updateInputFromKeyboard(event, pressed) {
  if (!teleopClaimed) return;
  if (!CONTROL_CODES.has(event.code)) return;
  if (pressed && (event.isComposing || isTypingTarget(event.target))) return;
  event.preventDefault();
  if (pressed) {
    pressedKeys.add(event.code);
  } else {
    pressedKeys.delete(event.code);
  }
  sendIntent();
}

teleopElements.toggle.addEventListener("click", () => {
  if (teleopElements.panel.hidden || (!teleopClaimed && !teleopSocket)) {
    connectTeleop();
  } else {
    releaseTeleop("已退出手动驾驶", { hide: true });
  }
});

teleopElements.exit.addEventListener("click", () => {
  releaseTeleop("已退出手动驾驶", { hide: true });
});

teleopElements.panel.addEventListener("keydown", (event) => {
  updateInputFromKeyboard(event, true);
});

teleopElements.panel.addEventListener("keyup", (event) => {
  updateInputFromKeyboard(event, false);
});

teleopElements.panel.addEventListener("focusout", (event) => {
  setTimeout(() => {
    if (teleopClaimed && !teleopElements.panel.contains(document.activeElement)) {
      releaseTeleop("控制区域失去焦点，已自动释放", { hide: false });
    }
  }, 0);
});

for (const button of teleopElements.directionButtons) {
  button.addEventListener("pointerdown", (event) => {
    if (!teleopClaimed) return;
    if (event.button !== undefined && event.button !== 0) return;
    event.preventDefault();
    pointerDirections.set(event.pointerId, {
      direction: button.dataset.teleopDirection,
      button,
    });
    try {
      button.setPointerCapture(event.pointerId);
      if (!button.hasPointerCapture(event.pointerId)) {
        pointerDirections.delete(event.pointerId);
        sendIntent();
        return;
      }
    } catch (_error) {
      pointerDirections.delete(event.pointerId);
      sendIntent();
      return;
    }
    sendIntent();
  });

  button.addEventListener("pointerup", releasePointer);
  button.addEventListener("pointercancel", releasePointer);
  button.addEventListener("lostpointercapture", releasePointer);
  button.addEventListener("pointerleave", (event) => {
    if (event.pointerType !== "mouse") releasePointer(event);
  });
}

window.addEventListener("pointerup", releasePointer);
window.addEventListener("pointercancel", releasePointer);

window.addEventListener("blur", () => {
  if (teleopClaimed || teleopSocket) {
    releaseTeleop("窗口失去焦点，已自动释放", { hide: false });
  }
});

document.addEventListener("visibilitychange", () => {
  if (document.visibilityState === "hidden" && (teleopClaimed || teleopSocket)) {
    releaseTeleop("页面已隐藏，控制已自动释放", { hide: false });
  }
});

window.addEventListener("pagehide", () => {
  if (teleopClaimed || teleopSocket) {
    releaseTeleop("页面已离开，控制已自动释放", { hide: false });
  }
});

window.addEventListener("s100:status-connection", (event) => {
  statusConnected = Boolean(event.detail?.connected);
  if (!statusConnected && (teleopClaimed || teleopSocket)) {
    releaseTeleop("主状态连接中断，控制已自动释放", { hide: false });
  }
  updateToggle();
});

window.addEventListener("s100:status-update", (event) => {
  if (!teleopClaimed || verifiedOutputMode !== "live") return;
  const status = event.detail?.status;
  let message = null;
  if (status?.estop_active) message = "急停已锁定，手动控制已释放";
  else if (!status?.base_available) message = "底盘连接中断，手动控制已释放";
  else if (status?.nav_available) message = "NAV2 已启动，手动控制已释放";
  else if (!["IDLE", "DOCKED"].includes(status?.state)) {
    message = `车辆状态变为 ${status?.state ?? "未知"}，手动控制已释放`;
  }
  if (message) releaseTeleop(message, { hide: false });
});

renderIntent();
setClaimed(false);
