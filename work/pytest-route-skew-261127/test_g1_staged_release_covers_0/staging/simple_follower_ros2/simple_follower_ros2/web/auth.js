/* Session bootstrap, login overlay, and authenticated fetch helper. */
(function bootstrapAuth() {
  const state = {
    enabled: false,
    role: "admin",
    user: "local",
    csrf: "",
    loaded: false,
  };
  window.S100_AUTH = state;

  function showLogin(message = "") {
    let overlay = document.querySelector("#authOverlay");
    if (overlay && !overlay.hidden) return;
    if (!overlay) {
      overlay = document.createElement("div");
      overlay.id = "authOverlay";
      overlay.className = "auth-overlay";
      overlay.innerHTML = `
        <form id="loginForm" class="auth-card" autocomplete="on">
          <span class="eyebrow">S100 控制台</span>
          <h2>登录</h2>
          <label>用户名<input id="loginUser" name="user" autocomplete="username" required></label>
          <label>密码<input id="loginPassword" name="password" type="password" autocomplete="current-password" required></label>
          <button type="submit" class="compact-button primary">登录</button>
          <p id="loginError" class="auth-error" role="alert"></p>
        </form>`;
      document.body.append(overlay);
      overlay.querySelector("#loginForm").addEventListener("submit", async (event) => {
        event.preventDefault();
        const button = event.currentTarget.querySelector('button[type="submit"]');
        if (button.disabled) return;
        const error = overlay.querySelector("#loginError");
        error.textContent = "";
        button.disabled = true;
        try {
          const response = await fetch("/api/v1/auth/login", {
            method: "POST",
            headers: { "Content-Type": "application/json" },
            body: JSON.stringify({
              user: overlay.querySelector("#loginUser").value,
              password: overlay.querySelector("#loginPassword").value,
            }),
          });
          const payload = await response.json().catch(() => ({}));
          if (!response.ok) throw new Error(payload.message || "登录失败");
          window.location.reload();
        } catch (failure) {
          error.textContent = failure.message;
          button.disabled = false;
        }
      });
    }
    overlay.hidden = false;
    overlay.querySelector("#loginError").textContent = message;
    overlay.querySelector("#loginUser").focus();
  }

  async function refreshSession() {
    try {
      const response = await fetch("/api/v1/auth/session", { cache: "no-store" });
      if (response.status === 401) {
        showLogin();
        return;
      }
      const payload = await response.json();
      state.enabled = Boolean(payload.enabled);
      state.role = payload.role || state.role;
      state.user = payload.user || state.user;
      state.csrf = payload.csrf_token || "";
      state.loaded = true;
      window.dispatchEvent(new CustomEvent("s100:auth", { detail: { ...state } }));
    } catch (error) {
      showLogin("无法读取登录状态");
    }
  }

  window.s100ShowLogin = showLogin;
  window.s100Api = async function s100Api(path, options = {}) {
    const method = options.method || "GET";
    const headers = { ...(options.headers || {}) };
    let body = options.body;
    if (body !== undefined && body !== null && !(body instanceof FormData)) {
      headers["Content-Type"] = "application/json";
      body = typeof body === "string" ? body : JSON.stringify(body);
    }
    if (state.enabled && method !== "GET" && method !== "HEAD" && state.csrf) {
      headers["X-CSRF-Token"] = state.csrf;
    }
    const response = await fetch(path, { method, headers, body });
    const payload = await response.json().catch(() => ({}));
    if (response.status === 401) {
      showLogin(payload.message || "登录已失效");
    }
    if (!response.ok) {
      const error = new Error(payload.message || `请求失败 (${response.status})`);
      error.status = response.status;
      error.payload = payload;
      throw error;
    }
    return payload;
  };

  state.refresh = refreshSession;
  refreshSession();
})();
