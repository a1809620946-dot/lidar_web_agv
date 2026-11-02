/* Explicit commissioning workflow: observe -> save -> confirm -> test. */
(function dockingWorkbench() {
  const root = document.querySelector('[data-wb-panel="docking"]');
  if (!root) return;
  root.innerHTML = `
    <div class="dock-intro">
      <div><span class="eyebrow">ARUCO · 前向精停联调</span><h3>先看清标签，再低速逼近</h3></div>
      <span id="dockPhase" class="dock-badge">仅观察</span>
    </div>
    <p class="hint">本页参数仅用于下方「开始精停测试」。拓扑节点自动精停仍使用原配置；倒车回 n3 尚未接入。</p>
    <div class="dock-layout">
      <div class="dock-observe">
        <div class="workbench-card">
          <div class="dock-card-head"><h3>相机画面</h3><label><input id="dockPreview" type="checkbox" checked>实时预览</label></div>
          <div class="dock-camera"><img id="dockImage" alt="相机实时画面" hidden><p id="dockCameraHint">打开此页后读取画面</p></div>
          <p class="hint">原始彩色画面，无检测框叠加。约 4 帧/秒；切换标签页后暂停拉流。</p>
          <div class="button-row">
            <button id="dockCameraStart" class="compact-button" type="button">启动相机</button>
            <button id="dockDetectorStart" class="compact-button" type="button">启动标签识别</button>
            <button id="dockDetectorStop" class="compact-button" type="button">停止本页识别</button>
          </div>
          <p id="dockSensorInfo" class="hint">等待相机与检测器状态</p>
        </div>
        <div class="workbench-card">
          <h3>识别与误差</h3>
          <div class="dock-metrics">
            <div><span>距离 / 误差</span><strong id="dockDistance">—</strong></div>
            <div><span>横向位置 / 误差</span><strong id="dockLateral">—</strong></div>
            <div><span>法线角度 / 误差</span><strong id="dockYaw">—</strong></div>
            <div><span>标签新鲜度</span><strong id="dockAge">未识别</strong></div>
          </div>
          <p id="dockReadiness" class="dock-notice">等待控制器状态</p>
          <p id="dockRuntimeMessage" class="hint"></p>
          <label class="dock-confirm"><input id="dockConfirm" type="checkbox">已核对标签尺寸、相机方向及外壳净空，现场允许本次低速前进测试</label>
          <div class="button-row">
            <button id="dockStart" class="compact-button primary" type="button" disabled>开始精停测试</button>
            <button id="dockCancel" class="compact-button" type="button">停止测试</button>
            <button id="dockEstop" class="compact-button danger" type="button">急停</button>
          </div>
          <p class="hint">只向前逼近，不倒车、不原地旋转。接近后仍未对齐会停车退出。关闭网页不会取消已启动的测试，请使用停止或急停。</p>
        </div>
      </div>
      <div class="workbench-card dock-settings">
        <div class="dock-card-head"><h3>调试参数</h3><span id="dockRevision" class="hint">未读取</span></div>
        <p class="hint">582 标签建议黑色外边长 100 mm，实际打印尺寸必须与参数一致。目标距离从相机光心量到标签平面，并非车壳间隙。</p>
        <form id="dockForm"><fieldset id="dockFields" disabled></fieldset>
          <div class="button-row">
            <button id="dockSave" class="compact-button primary" type="submit">保存并应用</button>
            <button id="dockReload" class="compact-button" type="button">重新读取</button>
            <button id="dockDefaults" class="compact-button" type="button">填入默认值</button>
          </div>
        </form>
        <p id="dockMessage" class="dock-notice" role="status" aria-live="polite">等待参数</p>
        <details><summary>参数与精度说明</summary>
          <p>正横向表示标签在画面右侧。角度是标签法线相对相机的估算；本版用它判断是否达标，转向仍由横向偏差控制，不适合大角度起步。</p>
          <p>默认 0.04 m/s、目标距离 0.40 m，用于先跑通。20 mm / 3° 是软件验收阈值，不代表实际对接精度。不要先把阈值改成毫米级来代替标定。</p>
          <p>雷达停车距离以雷达为基准，须覆盖外壳与输送带突出部分。只检查前方 ±40°，不能代替现场净空确认。</p>
          <p>现有检测器沿用原始图像输入和 rectified=true；若镜头畸变非零，需要后续校正与实尺验证，当前不能保证毫米级测距。</p>
        </details>
      </div>
    </div>`;
  const $ = (id) => root.querySelector(`#${id}`);
  const api = (path, method = "GET", body) => window.s100Api(path, { method, body });
  let fields = null, saved = null, runtime = null, dirty = false, pending = null;
  let revision = null, robot = {}, online = false, polling = false, busy = false;
  let lastResponseAt = 0;
  let cameraTimer = null, cameraRequest = null, cameraUrl = null, cameraEpoch = 0;
  const visible = () => !root.hidden && !document.hidden;
  const role = () => window.S100_AUTH?.role || "viewer";
  const admin = () => role() === "admin";
  const operator = () => ["admin", "operator"].includes(role());
  const say = (text) => { $("dockMessage").textContent = text; };
  function updateButtons() {
    const idle = ["IDLE", "DOCKED"].includes(robot.state) && !robot.teleop_claimed && !robot.estop_active;
    const edit = online && idle && admin() && !pending && !busy;
    $("dockFields").disabled = !edit;
    for (const id of ["dockSave", "dockDefaults", "dockCameraStart", "dockDetectorStart", "dockDetectorStop"]) $(id).disabled = !edit;
    $("dockReload").disabled = !online || Boolean(pending) || busy;
    $("dockStart").disabled = !(online && idle && operator() && !busy && !dirty && !pending &&
      runtime && !runtime.start_blocked && !runtime.error && $("dockConfirm").checked &&
      ["TOPOLOGY", "LEGACY_NAV"].includes(robot.mode));
    $("dockCancel").disabled = !operator();
  }
  function fill(config) {
    for (const key of Object.keys(fields)) $("dockFields").querySelector(`[name="${key}"]`).value = config[key];
  }
  function formValue() {
    return Object.fromEntries(Object.keys(fields).map((key) => [key, Number($("dockFields").querySelector(`[name="${key}"]`).value)]));
  }
  function buildFields(specs) {
    fields = specs;
    for (const [key, spec] of Object.entries(specs)) {
      const label = document.createElement("label"); label.textContent = spec.label;
      const input = document.createElement("input");
      Object.assign(input, { type: "number", name: key, min: spec.min, max: spec.max, step: spec.step, required: true });
      input.title = `范围 ${spec.min} ～ ${spec.max}；建议调节步长 ${spec.step}`;
      label.append(input); $("dockFields").append(label);
    }
  }
  function renderRuntime() {
    const r = runtime || {}, c = saved || {}, s = r.sample;
    const fresh = online && s && s.age <= c.lost_timeout;
    const metric = (id, value, target, digits, unit) => {
      $(id).textContent = fresh ? `${value.toFixed(digits)} ${unit} / ${(value - target).toFixed(digits)}` : "—";
    };
    metric("dockDistance", s?.distance, c.target_distance, 3, "m");
    metric("dockLateral", s?.lateral, c.target_lateral, 3, "m");
    metric("dockYaw", s?.yaw_deg, c.target_yaw_deg, 1, "°");
    $("dockAge").textContent = !online ? "状态失联" : s ? `${Math.round(s.age * 1000)} ms${fresh ? " · 有效" : " · 已失效"}` : "未识别";
    $("dockPhase").textContent = r.active ? "精停测试中" : r.phase === "docked" ? "测试达标" : "仅观察";
    $("dockReadiness").textContent = !online ? "控制器状态失联；暂不可开始" : r.start_blocked ||
      (!["TOPOLOGY", "LEGACY_NAV"].includes(robot.mode) ? "请先切换到拓扑模式，再开始测试" : "传感器检查通过；待现场确认后开始");
    $("dockRuntimeMessage").textContent = r.message || "";
    const cam = r.camera || {}, detector = r.detector || {};
    $("dockSensorInfo").textContent = `相机：${r.camera_fresh ? `${cam.width}×${cam.height} · ${cam.frame}` : "未就绪"}；检测器：${r.detector_fresh ? `ID ${detector.marker_id} / ${Math.round(detector.marker_size * 1000)} mm` : "等待参数"}。${cam.distortion_nonzero ? "检测到非零畸变，精度须另行标定。" : ""}`;
    updateButtons();
  }
  async function refresh(force = false) {
    if (polling || (!visible() && !force)) return;
    polling = true;
    try {
      const data = await api("/api/v1/docking");
      lastResponseAt = Date.now();
      if (!fields) buildFields(data.fields);
      saved = data.config; revision = data.revision; runtime = data.runtime;
      robot = data.robot || robot;
      online = Boolean(runtime && data.runtime_fresh);
      if (!dirty && !pending) fill(saved);
      if (pending && data.last_request === pending.id) {
        pending = null;
        if (data.error) say(`应用失败：${data.error}`);
        else { dirty = false; fill(saved); say("参数已保存并应用。ID／尺寸变更后，请停止并重新启动标签识别。"); }
      } else if (pending && Date.now() - pending.at > 6000) {
        pending = null; dirty = true; say("尚未收到应用确认，请重新读取核对；不要重复开始测试。");
      }
      $("dockRevision").textContent = `已应用版本 ${revision}${dirty ? " · 有未保存修改" : ""}`;
      if (data.error) say(data.error);
      else if (!dirty && !pending && $("dockMessage").textContent === "等待参数") say("参数已读取，打开页面不会启动车辆。");
    } catch (error) { online = false; say(`读取失败：${error.message}`); }
    finally { polling = false; renderRuntime(); }
  }
  function clearImage() {
    $("dockImage").hidden = true; $("dockImage").removeAttribute("src");
    if (cameraUrl) URL.revokeObjectURL(cameraUrl);
    cameraUrl = null;
  }
  function stopPreview() {
    cameraEpoch++; clearTimeout(cameraTimer); cameraRequest?.abort(); cameraRequest = null;
    clearImage(); $("dockCameraHint").hidden = false; $("dockCameraHint").textContent = "预览已暂停";
  }
  async function preview(epoch) {
    if (epoch !== cameraEpoch || !visible() || !$("dockPreview").checked) return;
    const request = new AbortController();
    cameraRequest = request;
    const timeout = setTimeout(() => request.abort(), 1500);
    try {
      const response = await fetch("/api/v1/docking/camera.jpg", { cache: "no-store", signal: request.signal });
      if (!response.ok) throw new Error(response.status === 401 ? "请先登录" : "等待新鲜画面，请确认相机已启动");
      const blob = await response.blob();
      if (epoch !== cameraEpoch) return;
      clearImage(); cameraUrl = URL.createObjectURL(blob);
      $("dockImage").src = cameraUrl; $("dockImage").hidden = false; $("dockCameraHint").hidden = true;
    } catch (error) {
      if (epoch !== cameraEpoch) return;
      clearImage(); $("dockCameraHint").hidden = false;
      $("dockCameraHint").textContent = error.name === "AbortError" ? "画面超时，正在重试" : error.message;
    } finally {
      clearTimeout(timeout);
      if (epoch === cameraEpoch) cameraTimer = setTimeout(() => preview(epoch), 250);
    }
  }
  function syncVisibility() {
    stopPreview();
    if (visible()) { refresh(); if ($("dockPreview").checked) preview(cameraEpoch); }
  }
  async function action(path, body, text) {
    busy = true; updateButtons();
    try { await api(path, "POST", body); say(text || "命令已提交，请查看状态是否生效。"); }
    catch (error) { say(error.message); }
    finally { busy = false; updateButtons(); refresh(); }
  }
  $("dockFields").addEventListener("input", () => {
    dirty = true; $("dockConfirm").checked = false; say("有未保存修改，请先保存并等待生效。"); updateButtons();
  });
  $("dockForm").addEventListener("submit", async (event) => {
    event.preventDefault(); if (!$("dockForm").reportValidity() || busy || pending) return;
    busy = true; updateButtons();
    try {
      const data = await api("/api/v1/docking/config", "PUT", formValue());
      pending = { id: data.request_id, at: Date.now() }; $("dockConfirm").checked = false;
      say("已提交参数，等待控制线程确认……");
    } catch (error) { say(error.message); }
    finally { busy = false; updateButtons(); refresh(); }
  });
  $("dockDefaults").addEventListener("click", () => {
    fill(Object.fromEntries(Object.entries(fields).map(([k, v]) => [k, v.default])));
    dirty = true; $("dockConfirm").checked = false; say("已填入默认值，尚未保存。"); updateButtons();
  });
  $("dockReload").addEventListener("click", () => {
    if (dirty && !window.confirm("放弃本页未保存修改，重新读取板卡参数？")) return;
    dirty = false; $("dockConfirm").checked = false; refresh(true);
  });
  $("dockConfirm").addEventListener("change", updateButtons);
  $("dockCameraStart").addEventListener("click", () => action("/api/modules/camera/start"));
  $("dockDetectorStart").addEventListener("click", () => {
    if (dirty || pending) return say("请先保存参数并等待应用，再启动标签识别。");
    action("/api/v1/docking/detector/start");
  });
  $("dockDetectorStop").addEventListener("click", () => action("/api/v1/docking/detector/stop"));
  $("dockStart").addEventListener("click", () => {
    if ($("dockStart").disabled) return;
    $("dockConfirm").checked = false;
    action("/api/v1/docking/start", { confirm_motion: true, revision }, "测试请求已提交，请观察车辆及实时状态。");
  });
  $("dockCancel").addEventListener("click", () => action("/api/tasks/cancel", undefined, "停止请求已提交。"));
  $("dockEstop").addEventListener("click", () => action("/api/emergency-stop", undefined, "急停请求已提交。"));
  $("dockPreview").addEventListener("change", syncVisibility);
  window.addEventListener("s100:workbench-tab", syncVisibility);
  document.addEventListener("visibilitychange", syncVisibility);
  window.addEventListener("s100:auth", () => { updateButtons(); refresh(); });
  window.addEventListener("s100:status-update", (event) => { robot = event.detail.status || {}; updateButtons(); });
  window.addEventListener("pagehide", stopPreview);
  setInterval(() => {
    if (online && Date.now() - lastResponseAt > 2500) {
      online = false;
      $("dockConfirm").checked = false;
      renderRuntime();
    }
    refresh();
  }, 1000);
  updateButtons();
  // The tab may be opened before this deferred script finishes loading.
  // Reconcile current visibility so that an early click is never lost.
  syncVisibility();
})();
