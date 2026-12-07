import assert from "node:assert/strict";
import path from "node:path";
import test from "node:test";
import { fileURLToPath, pathToFileURL } from "node:url";

class FakeClassList {
  constructor(names = []) {
    this.names = new Set(names);
  }

  contains(name) {
    return this.names.has(name);
  }

  toggle(name, force) {
    const enabled = force === undefined ? !this.names.has(name) : force;
    if (enabled) this.names.add(name);
    else this.names.delete(name);
    return enabled;
  }
}

class FakeElement extends EventTarget {
  constructor(id, classNames = []) {
    super();
    this.id = id;
    this.attributes = new Map();
    this.capturedPointers = new Set();
    this.children = new Set();
    this.classList = new FakeClassList(classNames);
    this.dataset = {};
    this.disabled = false;
    this.hidden = false;
    this.isContentEditable = false;
    this.textContent = "";
  }

  setAttribute(name, value) {
    this.attributes.set(name, String(value));
  }

  getAttribute(name) {
    return this.attributes.get(name) ?? null;
  }

  matches() {
    return false;
  }

  focus() {
    fakeDocument.activeElement = this;
  }

  contains(element) {
    return element === this || this.children.has(element);
  }

  setPointerCapture(pointerId) {
    this.capturedPointers.add(pointerId);
  }

  hasPointerCapture(pointerId) {
    return this.capturedPointers.has(pointerId);
  }

  releasePointerCapture(pointerId) {
    this.capturedPointers.delete(pointerId);
  }
}

class FakeDocument extends EventTarget {
  constructor() {
    super();
    this.activeElement = null;
    this.visibilityState = "visible";
    this.elements = new Map();
    this.directionButtons = [];
  }

  querySelector(selector) {
    return this.elements.get(selector) ?? null;
  }

  querySelectorAll(selector) {
    return selector === "[data-teleop-direction]" ? this.directionButtons : [];
  }
}

class FakeWebSocket extends EventTarget {
  static CONNECTING = 0;
  static OPEN = 1;
  static CLOSING = 2;
  static CLOSED = 3;
  static instances = [];
  static claimMode = "ok";
  static outputMode = "live";

  constructor(url) {
    super();
    this.url = url;
    this.bufferedAmount = 0;
    this.readyState = FakeWebSocket.CONNECTING;
    this.sent = [];
    this.serverIntent = { forward: 0, turn: 0, deadman: false };
    FakeWebSocket.instances.push(this);
    queueMicrotask(() => {
      this.readyState = FakeWebSocket.OPEN;
      this.dispatchEvent(new Event("open"));
    });
  }

  send(text) {
    const message = JSON.parse(text);
    this.sent.push(message);
    if (message.type === "claim") {
      if (FakeWebSocket.claimMode === "busy") {
        this.respond({
          type: "error",
          code: "controller_busy",
          message: "controller busy",
        });
      } else if (FakeWebSocket.claimMode === "ok") {
        this.respond({ type: "claimed", owner: true });
      }
    } else if (message.type === "input") {
      this.serverIntent = {
        forward: message.deadman ? message.forward : 0,
        turn: message.deadman ? message.turn : 0,
        deadman: message.deadman,
      };
      this.respond({
        type: "state",
        owner: true,
        active: message.deadman && Boolean(message.forward || message.turn),
      });
    } else if (message.type === "heartbeat") {
      this.respond({
        type: "state",
        owner: true,
        active: this.serverIntent.deadman
          && Boolean(this.serverIntent.forward || this.serverIntent.turn),
      });
    }
  }

  respond(payload) {
    queueMicrotask(() => {
      if (this.readyState !== FakeWebSocket.OPEN) return;
      this.dispatchEvent(new MessageEvent("message", {
        data: JSON.stringify({
          mode: FakeWebSocket.outputMode,
          output_enabled: FakeWebSocket.outputMode === "live",
          linear_speed: 0.1,
          angular_speed: 0.35,
          ...payload,
        }),
      }));
    });
  }

  close() {
    if (this.readyState >= FakeWebSocket.CLOSING) return;
    this.readyState = FakeWebSocket.CLOSING;
    queueMicrotask(() => {
      this.readyState = FakeWebSocket.CLOSED;
      this.dispatchEvent(new Event("close"));
    });
  }
}

const fakeWindow = new EventTarget();
const fakeDocument = new FakeDocument();
const selectors = [
  "#teleopToggle",
  "#teleopPanel",
  "#teleopOutputBadge",
  "#teleopState",
  "#teleopCommand",
  "#teleopDeadman",
  "#teleopDeadmanState",
  "#teleopExit",
  "#connection",
];
for (const selector of selectors) {
  fakeDocument.elements.set(selector, new FakeElement(selector.slice(1)));
}
fakeDocument.elements.get("#teleopToggle").disabled = true;
fakeDocument.elements.get("#teleopPanel").hidden = true;
fakeDocument.elements.get("#connection").classList = new FakeClassList(["disconnected"]);

for (const direction of ["forward", "left", "backward", "right"]) {
  const button = new FakeElement(`direction-${direction}`);
  button.dataset.teleopDirection = direction;
  fakeDocument.directionButtons.push(button);
  fakeDocument.elements.get("#teleopPanel").children.add(button);
}
fakeDocument.elements.get("#teleopPanel").children.add(
  fakeDocument.elements.get("#teleopExit"),
);

globalThis.window = fakeWindow;
globalThis.document = fakeDocument;
globalThis.HTMLElement = FakeElement;
globalThis.WebSocket = FakeWebSocket;
globalThis.location = { protocol: "http:", host: "127.0.0.1:8766" };

function dispatchKeyboard(type, code, isComposing = false) {
  const event = new Event(type, { cancelable: true });
  Object.defineProperties(event, {
    code: { value: code },
    isComposing: { value: isComposing },
  });
  fakeDocument.elements.get("#teleopPanel").dispatchEvent(event);
}

function dispatchPointer(element, type, pointerId, button = 0) {
  const event = new Event(type, { cancelable: true });
  Object.defineProperties(event, {
    pointerId: { value: pointerId },
    pointerType: { value: "touch" },
    button: { value: button },
  });
  element.dispatchEvent(event);
}

function click(element) {
  element.dispatchEvent(new Event("click"));
}

function delay(milliseconds) {
  return new Promise((resolve) => setTimeout(resolve, milliseconds));
}

test("live keyboard, touch, status, and focus release stay fail-closed", async () => {
  const teleopPath = path.resolve(
    path.dirname(fileURLToPath(import.meta.url)),
    "..",
    "simple_follower_ros2",
    "web",
    "teleop.js",
  );
  await import(pathToFileURL(teleopPath));

  const toggle = fakeDocument.elements.get("#teleopToggle");
  const panel = fakeDocument.elements.get("#teleopPanel");
  const badge = fakeDocument.elements.get("#teleopOutputBadge");
  let automationBlocked = false;
  fakeWindow.addEventListener("s100:teleop-state", (event) => {
    automationBlocked = Boolean(event.detail.blocking);
  });
  fakeWindow.dispatchEvent(new CustomEvent("s100:status-connection", {
    detail: { connected: true },
  }));
  assert.equal(toggle.disabled, false);

  click(toggle);
  assert.equal(automationBlocked, true);
  await delay(5);
  const socket = FakeWebSocket.instances[0];
  assert.equal(panel.hidden, false);
  assert.equal(toggle.getAttribute("aria-pressed"), "true");
  assert.equal(badge.textContent, "实车控制 · 速度已启用");
  assert.deepEqual(socket.sent[0], { type: "claim", accept_output: true });
  assert.deepEqual(socket.sent[1], {
    type: "input",
    seq: 0,
    forward: 0,
    turn: 0,
    deadman: false,
  });

  const beforeDirection = socket.sent.length;
  dispatchKeyboard("keydown", "KeyW");
  assert.equal(socket.sent.length, beforeDirection);
  dispatchKeyboard("keydown", "Space");
  assert.deepEqual(socket.sent.at(-1), {
    type: "input",
    seq: 1,
    forward: 1,
    turn: 0,
    deadman: true,
  });
  dispatchKeyboard("keydown", "KeyA");
  assert.deepEqual(socket.sent.at(-1), {
    type: "input",
    seq: 2,
    forward: 1,
    turn: 1,
    deadman: true,
  });
  dispatchKeyboard("keyup", "Space", true);
  assert.deepEqual(socket.sent.at(-1), {
    type: "input",
    seq: 3,
    forward: 0,
    turn: 0,
    deadman: false,
  });
  dispatchKeyboard("keyup", "KeyW");
  dispatchKeyboard("keyup", "KeyA");

  const forward = fakeDocument.directionButtons.find(
    (button) => button.dataset.teleopDirection === "forward",
  );
  dispatchPointer(forward, "pointerdown", 17);
  assert.equal(socket.sent.at(-1).forward, 1);
  assert.equal(socket.sent.at(-1).deadman, true);
  dispatchPointer(forward, "pointercancel", 17);
  assert.equal(socket.sent.at(-1).deadman, false);

  const beforeRightClick = socket.sent.length;
  dispatchPointer(forward, "pointerdown", 18, 2);
  assert.equal(socket.sent.length, beforeRightClick);

  dispatchKeyboard("keydown", "KeyW");
  dispatchKeyboard("keydown", "Space");
  fakeDocument.activeElement = toggle;
  const focusOut = new Event("focusout");
  Object.defineProperty(focusOut, "relatedTarget", { value: toggle });
  panel.dispatchEvent(focusOut);
  await delay(5);
  assert.equal(toggle.getAttribute("aria-pressed"), "false");
  assert.equal(automationBlocked, false);
  assert.equal(forward.disabled, true);
  assert.equal(socket.sent.at(-2).type, "input");
  assert.equal(socket.sent.at(-2).deadman, false);
  assert.equal(socket.sent.at(-1).type, "release");

  const sentAfterRelease = socket.sent.length;
  await delay(120);
  assert.equal(socket.sent.length, sentAfterRelease);

  FakeWebSocket.claimMode = "hang";
  click(toggle);
  await delay(5);
  const stalledSocket = FakeWebSocket.instances.at(-1);
  assert.equal(automationBlocked, true);
  socket.dispatchEvent(new Event("error"));
  await delay(3100);
  assert.equal(stalledSocket.readyState, FakeWebSocket.CLOSED);
  assert.equal(automationBlocked, false);
  assert.equal(
    fakeDocument.elements.get("#teleopState").textContent,
    "手动驾驶连接超时，已自动释放",
  );

  FakeWebSocket.claimMode = "ok";
  click(toggle);
  await delay(5);
  const statusSocket = FakeWebSocket.instances.at(-1);
  fakeWindow.dispatchEvent(new CustomEvent("s100:status-update", {
    detail: {
      status: {
        state: "IDLE",
        base_available: true,
        nav_available: true,
        estop_active: false,
      },
    },
  }));
  await delay(5);
  assert.equal(automationBlocked, false);
  assert.equal(statusSocket.sent.at(-2).deadman, false);
  assert.equal(statusSocket.sent.at(-1).type, "release");

  FakeWebSocket.claimMode = "busy";
  click(toggle);
  await delay(5);
  assert.equal(toggle.getAttribute("aria-pressed"), "false");
  assert.equal(
    fakeDocument.elements.get("#teleopState").textContent,
    "另一个页面正在使用手动驾驶",
  );
});
