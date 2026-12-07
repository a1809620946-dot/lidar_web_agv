/* Single shared /ws/visual connection with reference counting.
 *
 * Both the 3D view (visualization.js) and the topology overlay
 * (workbench.js) subscribe here.  One page therefore uses exactly one
 * server-side visual client, no matter how many widgets are visible.
 * The socket is closed when the last subscriber leaves or the tab is hidden,
 * which is what keeps the board CPU and the MAX_VISUAL_CLIENTS slot free.
 */
(function attachLive(global) {
  const MIN_BACKOFF_MS = 500;
  const MAX_BACKOFF_MS = 10000;
  const REPLAY_MAX_AGE_MS = 2000;

  function browserUrl() {
    const protocol = global.location && global.location.protocol === "https:"
      ? "wss" : "ws";
    const host = global.location ? global.location.host : "127.0.0.1:8088";
    return `${protocol}://${host}/ws/visual`;
  }

  function create(options) {
    const settings = options || {};
    const now = settings.now || (() => Date.now());
    const setTimeoutImpl = settings.setTimeout
      || ((callback, delay) => setTimeout(callback, delay));
    const clearTimeoutImpl = settings.clearTimeout
      || ((timer) => clearTimeout(timer));
    const wsFactory = settings.webSocketFactory
      || ((target) => new global.WebSocket(target));
    const url = settings.url || browserUrl();
    const isDocumentVisible = settings.isDocumentVisible
      || (() => true);
    const dispatch = settings.dispatch
      || ((name, detail) => {
        if (!global.dispatchEvent || typeof global.CustomEvent !== "function") {
          return;
        }
        global.dispatchEvent(new global.CustomEvent(name, { detail }));
      });

    const subscribers = new Set();
    const statusListeners = new Set();
    let socket = null;
    let reconnectTimer = null;
    let backoff = MIN_BACKOFF_MS;
    let latest = null;
    let status = {
      state: "idle",
      message: "视觉流未连接",
      clients: 0,
      maxClients: 0,
      reconnects: 0,
    };

    function publish(patch) {
      status = Object.assign({}, status, patch);
      const snapshot = Object.assign({}, status);
      statusListeners.forEach((listener) => {
        try {
          listener(snapshot);
        } catch (error) {
          // A broken UI listener must never break the data path.
        }
      });
      dispatch("s100:visual-status", snapshot);
    }

    function cancelReconnect() {
      if (reconnectTimer !== null) {
        clearTimeoutImpl(reconnectTimer);
        reconnectTimer = null;
      }
    }

    function scheduleReconnect() {
      if (reconnectTimer !== null || subscribers.size === 0) return;
      if (!isDocumentVisible()) {
        publish({ state: "hidden", message: "页面不可见，视觉流已断开" });
        return;
      }
      publish({
        state: "reconnecting",
        message: "视觉流断开，正在重连",
        reconnects: status.reconnects + 1,
      });
      reconnectTimer = setTimeoutImpl(() => {
        reconnectTimer = null;
        connect();
      }, backoff);
      backoff = Math.min(MAX_BACKOFF_MS, backoff * 2);
    }

    function handleMessage(event) {
      let frame;
      try {
        frame = JSON.parse(event.data);
      } catch (error) {
        return;
      }
      if (!frame || frame.type !== "visual") return;
      latest = { frame, at: now() };
      subscribers.forEach((handler) => {
        try {
          handler(frame, null);
        } catch (error) {
          // One failing canvas must not starve the other subscriber.
        }
      });
    }

    function attach(target) {
      socket = target;
      target.addEventListener("open", () => {
        backoff = MIN_BACKOFF_MS;
        publish({ state: "open", message: "视觉流已连接" });
      });
      target.addEventListener("message", handleMessage);
      target.addEventListener("error", () => {
        try {
          target.close();
        } catch (error) {
          // ignore
        }
      });
      target.addEventListener("close", () => {
        if (socket !== target) return;
        socket = null;
        if (subscribers.size === 0) {
          publish({ state: "idle", message: "视觉流已断开" });
          return;
        }
        scheduleReconnect();
      });
    }

    function connect() {
      if (socket !== null || subscribers.size === 0) return;
      if (!isDocumentVisible()) {
        publish({ state: "hidden", message: "页面不可见，视觉流已断开" });
        return;
      }
      cancelReconnect();
      publish({ state: "connecting", message: "正在连接视觉流" });
      let target;
      try {
        target = wsFactory(url);
      } catch (error) {
        socket = null;
        scheduleReconnect();
        return;
      }
      attach(target);
    }

    function closeSocket() {
      cancelReconnect();
      if (socket !== null) {
        const target = socket;
        socket = null;
        try {
          target.close();
        } catch (error) {
          // ignore
        }
      }
    }

    function subscribe(handler) {
      subscribers.add(handler);
      publish({ clients: subscribers.size });
      if (latest && now() - latest.at <= REPLAY_MAX_AGE_MS) {
        try {
          handler(latest.frame, { replayed: true });
        } catch (error) {
          // ignore
        }
      }
      connect();
      let active = true;
      return function unsubscribe() {
        if (!active) return;
        active = false;
        subscribers.delete(handler);
        if (subscribers.size === 0) {
          latest = null;
          closeSocket();
          publish({ state: "idle", message: "视觉流已断开", clients: 0 });
        } else {
          publish({ clients: subscribers.size });
        }
      };
    }

    function setVisible(visible) {
      if (visible) {
        if (subscribers.size > 0) connect();
        return;
      }
      closeSocket();
      latest = null;
      if (subscribers.size > 0) {
        publish({ state: "hidden", message: "页面不可见，视觉流已断开" });
      }
    }

    function close() {
      subscribers.clear();
      latest = null;
      closeSocket();
      publish({
        state: "idle",
        message: "视觉流已断开",
        clients: 0,
      });
    }

    return {
      subscribe,
      setVisible,
      close,
      getLatest: () => (latest ? latest.frame : null),
      getStatus: () => Object.assign({}, status),
      addStatusListener(listener) {
        statusListeners.add(listener);
        listener(Object.assign({}, status));
        return () => statusListeners.delete(listener);
      },
      get clientCount() {
        return subscribers.size;
      },
      get socketOpen() {
        return socket !== null;
      },
    };
  }

  const browserStream = (typeof window !== "undefined"
    && typeof document !== "undefined"
    && typeof window.WebSocket === "function")
    ? create({
      isDocumentVisible: () => document.visibilityState === "visible",
    })
    : null;

  if (browserStream) {
    document.addEventListener("visibilitychange", () => {
      browserStream.setVisible(document.visibilityState === "visible");
    });
  }

  global.S100Live = {
    create,
    stream: browserStream,
    subscribe(handler) {
      if (!browserStream) return () => {};
      return browserStream.subscribe(handler);
    },
    addStatusListener(listener) {
      if (!browserStream) return () => {};
      return browserStream.addStatusListener(listener);
    },
    getStatus() {
      return browserStream
        ? browserStream.getStatus()
        : { state: "idle", clients: 0, maxClients: 0, message: "" };
    },
  };
}(typeof globalThis === "undefined" ? window : globalThis));
