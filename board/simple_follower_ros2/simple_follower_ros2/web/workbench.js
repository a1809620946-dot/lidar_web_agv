/* Mode/map/topology/mission/diagnostics workbench. */
(function buildWorkbench() {
  const root = document.querySelector("#workbenchSection");
  if (!root) return;
  root.hidden = false;
  root.innerHTML = `
    <div class="workbench-head">
      <div>
        <span class="eyebrow">一体化工作台</span>
        <h2>模式、地图、拓扑与任务</h2>
      </div>
      <div class="workbench-mode">
        <span id="wbMode">IDLE</span>
        <span id="wbProfile">无 profile</span>
        <span id="wbRole">viewer</span>
        <span id="wbRobotState" class="robot-state" data-state="waiting">底盘/雷达未启动</span>
        <button class="compact-button" id="wbStartRobot" type="button" hidden>启动机器人</button>
      </div>
    </div>
    <nav class="workbench-tabs" role="tablist">
      <button data-wb-tab="mapping" class="is-selected" type="button">建图与地图</button>
      <button data-wb-tab="topology" type="button">拓扑编辑器</button>
      <button data-wb-tab="missions" type="button">任务</button>
      <button data-wb-tab="docking" type="button">精确停靠调试</button>
      <button data-wb-tab="diagnostics" type="button">诊断</button>
    </nav>
    <p id="wbMessage" class="workbench-message" role="status"></p>

    <section data-wb-panel="docking" class="workbench-panel" hidden></section>
    <section data-wb-panel="mapping" class="workbench-panel">
      <div class="mapping-layout">
        <div class="workbench-card mapping-live-card">
          <div class="mapping-live-head">
            <h3>实时建图</h3>
            <span id="wbMappingState" class="mapping-badge" data-state="idle">未建图</span>
          </div>
          <canvas id="wbLiveMap" width="720" height="540"
                  aria-label="SLAM 实时地图"></canvas>
          <div class="mapping-live-foot">
            <span id="wbLiveMapStatus" class="hint">等待 /map：先点「开始建图」</span>
            <span id="wbLiveMapStats" class="hint"></span>
          </div>
        </div>
        <div class="mapping-side">
          <div class="workbench-card">
            <h3>建图控制</h3>
            <p id="wbMappingHint" class="hint">当前模式 IDLE</p>
            <div class="button-row">
              <button id="wbStartMapping" class="compact-button primary"
                      type="button">开始建图</button>
              <button id="wbStopMapping" class="compact-button"
                      type="button">停止建图</button>
            </div>
            <ol class="mapping-steps">
              <li>开始建图会先停 localization，模式切到 MAPPING</li>
              <li>让车低速走一圈，左边实时出图（车头箭头是当前位置）</li>
              <li>走完先「保存到板卡」，再停建图（停止会丢未保存的图）</li>
              <li>保存成功后到下面「地图版本」点「激活替换」</li>
              <li>激活后要重新初始定位，拓扑点位要在新图上重标</li>
            </ol>
            <div id="wbProfiles" class="profile-list compact"></div>
          </div>
          <div class="workbench-card">
            <h3>保存地图</h3>
            <form id="wbSaveMapForm" class="stack-form">
              <label>地图名称
                <input id="wbSaveMapName" placeholder="site_20261030"
                       pattern="[A-Za-z0-9][A-Za-z0-9_-]*" required>
              </label>
              <button class="compact-button primary" type="submit">保存到板卡</button>
            </form>
            <p id="wbSaveState" class="hint">保存后是 candidate，激活才会被定位使用。</p>
          </div>
          <div class="workbench-card">
            <h3>导入外部地图</h3>
            <form id="wbUploadForm" class="stack-form">
              <input id="wbUploadName" placeholder="地图名称（可选）">
              <label>map.yaml<input id="wbUploadYaml" type="file"
                     accept=".yaml,.yml" required></label>
              <label>map.pgm<input id="wbUploadPgm" type="file"
                     accept=".pgm" required></label>
              <button class="compact-button primary" type="submit">上传候选地图</button>
            </form>
          </div>
        </div>
      </div>
      <div class="workbench-card mapping-maps-card">
        <h3>地图版本</h3>
        <p class="hint">激活会把板卡当前的定位地图换成这一版（<code>active_map.yaml</code>），
          旧图仍保留在列表里可切回。</p>
        <div id="wbMapList" class="map-grid"></div>
      </div>
    </section>

    <section data-wb-panel="topology" class="workbench-panel" hidden>
      <div class="workbench-toolbar">
        <button class="compact-button is-selected" data-wb-tool="select" type="button">选择</button>
        <button class="compact-button" data-wb-tool="add" type="button">添加节点</button>
        <button class="compact-button" data-wb-tool="connect" type="button">连接有向边</button>
        <label class="inline-check connect-mode"
               title="勾选后一次点击同时建立 A→B 与 B→A 两条边">
          <input id="wbConnectBidirectional" type="checkbox">双向
        </label>
        <button class="compact-button" id="wbGraphSave" type="button">保存图</button>
        <button class="compact-button" id="wbGraphNew" type="button"
                title="清空当前画布；保存后生成新的图 revision">新建空图</button>
        <button class="compact-button" id="wbGraphReload" type="button">重新加载</button>
        <button class="compact-button" id="wbImportLegacy" type="button">导入旧站点</button>
        <span class="align-group">
          <button class="compact-button" id="wbAlignToggle" type="button"
                  aria-pressed="false" title="叠加实时激光点云与车体位姿">实时对齐</button>
          <label class="inline-select">点云
            <select id="wbCloudDensity" title="点云密度">
              <option value="full" selected>全量</option>
              <option value="half">半量</option>
            </select>
          </label>
          <button class="compact-button" id="wbPoseMode" type="button"
                  title="在图上点住车的位置并拖出车头方向">设置初始位姿</button>
          <button class="compact-button" id="wbLocate" type="button">定位到车</button>
          <label class="checkbox-row inline-check">
            <input id="wbFollowRobot" type="checkbox">跟随车
          </label>
        </span>
        <span class="zoom-group">
          <button class="compact-button" id="wbZoomOut" type="button" aria-label="缩小">−</button>
          <span id="wbZoomLabel" class="hint">100%</span>
          <button class="compact-button" id="wbZoomIn" type="button" aria-label="放大">+</button>
          <button class="compact-button" id="wbZoomFit" type="button">适应</button>
        </span>
        <span id="wbCursor" class="hint"></span>
        <span id="wbGraphInfo" class="hint"></span>
      </div>
      <div id="wbAlignGate" class="align-gate" hidden>
        <span id="wbAlignGateText"></span>
        <button class="compact-button primary" id="wbStartLocalization"
                type="button">启动 localization</button>
      </div>
      <div class="topology-layout">
        <div class="topology-stage">
          <canvas id="wbGraphCanvas" width="760" height="520"
                  aria-label="拓扑图编辑画布"></canvas>
          <div id="wbCloudLegend" class="cloud-legend" hidden>
            <span><i class="legend-dot"></i>激光</span>
            <span><i class="legend-arrow"></i>车体</span>
            <span id="wbCloudStatus" class="cloud-status">等待雷达数据</span>
            <span id="wbCloudCount" class="hint">0 点</span>
          </div>
          <div id="wbAlignHint" class="align-hint" hidden></div>
          <div id="wbConnectHint" class="connect-hint" role="status"
               aria-live="polite" hidden></div>
        </div>
        <div class="workbench-card inspector">
          <h3 id="wbInspectorTitle">节点属性</h3>
          <p id="wbNodeHint" class="hint">选择一个节点或边</p>
          <p id="wbNodeClearance" class="hint"></p>
          <form id="wbNodeForm" class="stack-form" hidden>
            <label>ID<input id="wbNodeId" required></label>
            <label>标签<input id="wbNodeLabel"></label>
            <label>类型
              <select id="wbNodeKind"><option value="station">station</option><option value="junction">junction</option></select>
            </label>
            <label>X<input id="wbNodeX" type="number" step="0.01" required></label>
            <label>Y<input id="wbNodeY" type="number" step="0.01" required></label>
            <label>终点朝向 yaw<input id="wbNodeYaw" type="number" step="0.01"></label>
            <label>精停方式
              <select id="wbNodeDock"><option value="">默认</option><option value="nav">nav</option><option value="aruco">aruco</option></select>
            </label>
            <label>精停距离 m<input id="wbNodeDockDistance" type="number" step="0.01"></label>
            <label class="checkbox-row"><input id="wbNodeEnabled" type="checkbox" checked>启用</label>
            <div class="button-row">
              <button class="compact-button primary" type="submit">应用</button>
              <button class="compact-button danger" id="wbNodeDelete" type="button">删除节点</button>
            </div>
          </form>
          <form id="wbEdgeForm" class="stack-form" hidden>
            <p id="wbEdgeHint" class="hint"></p>
            <div class="button-row">
              <button class="compact-button" id="wbEdgeAddReverse"
                      type="button">补反向边</button>
              <button class="compact-button" id="wbEdgeDeleteReverse"
                      type="button">删除反向边</button>
              <button class="compact-button danger" id="wbEdgeDelete"
                      type="button">删除这条边</button>
            </div>
          </form>
        </div>
      </div>
      <div id="wbPoseConfirm" class="pose-confirm" hidden>
        <span id="wbPoseText"></span>
        <button class="compact-button primary" id="wbPoseApply" type="button">确认</button>
        <button class="compact-button" id="wbPoseCancel" type="button">取消</button>
        <span id="wbPoseError" class="pose-error" hidden></span>
      </div>
      <p class="hint">边是有向直线。「连接有向边」点起点→终点建立一条，建立后起点自动接到终点，
        可继续点下一个节点连成路径；点回上一个节点即生成反向边，勾选「双向」可一次建两条。
        也可以从一个节点按住拖到另一个节点。Esc/右键/空白处结束连线。
        右侧「边属性」可补反向边、删反向边或删整条边。保存前后端会校验 ID、端点、自环、重复边和过短边。
        画布：滚轮缩放、按住拖拽平移、单击加点/选点。打开「实时对齐」可叠加激光点云与车体位姿；
        「设置初始位姿」只告诉 AMCL 车在哪里，不会让车移动。</p>
    </section>

    <section data-wb-panel="missions" class="workbench-panel" hidden>
      <div class="workbench-card">
        <h3>运动准备</h3>
        <p id="wbReadinessBadge" class="readiness-badge" data-ready="unknown">未知</p>
        <ul id="wbReadinessBlockers" class="readiness-list"></ul>
        <div class="readiness-actions">
          <button class="compact-button" id="wbImuCalibrate" type="button">确认静止并校准</button>
          <button class="compact-button" id="wbImuCancel" type="button">取消校准</button>
          <button class="compact-button" id="wbResidualAllow" type="button">允许残差收敛</button>
          <button class="compact-button" id="wbResidualRevoke" type="button">撤销残差授权</button>
        </div>
      </div>
      <div class="workbench-card">
        <div class="mission-form">
          <label>起点<select id="wbStartNode"></select></label>
          <label>终点<select id="wbGoalNode"></select></label>
          <label>类型<select id="wbMissionKind">
            <option value="NAV_ONLY">仅导航到目标</option>
            <option value="NAV_DOCK">导航 + 视觉精停</option>
          </select></label>
          <button class="compact-button primary" id="wbPlanRoute" type="button">预览路线</button>
          <button class="compact-button" id="wbCreateMission" type="button">创建并启动</button>
          <button class="compact-button" id="wbCancelMission" type="button">取消当前任务</button>
        </div>
        <p id="wbMissionGate" class="hint error" hidden></p>
        <pre id="wbPlan" class="plan-output">选择起点和终点后预览。</pre>
      </div>
      <div class="workbench-card">
        <h3>任务历史</h3>
        <div id="wbMissionList" class="mission-list"></div>
      </div>
      <div class="workbench-card">
        <h3>初始定位（切图后必须）</h3>
        <form id="wbPoseForm" class="inline-form">
          <input id="wbPoseX" type="number" step="0.01" placeholder="x" required>
          <input id="wbPoseY" type="number" step="0.01" placeholder="y" required>
          <input id="wbPoseYaw" type="number" step="0.01" placeholder="yaw" required>
          <button class="compact-button primary" type="submit">发布并确认</button>
        </form>
      </div>
    </section>

    <section data-wb-panel="diagnostics" class="workbench-panel" hidden>
      <div class="workbench-columns">
        <div class="workbench-card">
          <h3>资源</h3>
          <pre id="wbResources" class="plan-output">加载中</pre>
          <button class="compact-button" id="wbRefreshDiagnostics" type="button">刷新</button>
          <button class="compact-button" id="wbLogout" type="button" hidden>退出登录</button>
        </div>
        <div class="workbench-card">
          <h3>事件</h3>
          <div id="wbEvents" class="event-list"></div>
        </div>
      </div>
    </section>`;

  const state = {
    tab: "mapping",
    profile: null,
    graph: null,
    map: null,
    maps: [],
    image: null,
    imageKey: "",
    tool: "select",
    selected: null,
    connectFrom: null,
    connectHover: null,
    connectPoint: null,
    connectBidirectional: false,
    plan: null,
    status: null,
    counter: 1,
    zoom: 1,
    panX: 0,
    panY: 0,
    limits: {
      robot_radius: 0.22,
      clearance_margin: 0.05,
      min_edge_length: 0.1,
    },
    visual: {
      enabled: false,
      unsubscribe: null,
      status: { state: "idle", message: "" },
      frameAt: 0,
      scan: null,
      pose: null,
      density: "full",
      follow: false,
      followSeq: null,
      mode: "idle",
      pending: null,
      dragStart: null,
      dragEnd: null,
      baselineSeq: null,
      waitTimer: null,
      pointCount: 0,
      points: new Float32Array(560 * 2),
    },
    mapping: {
      wantSocket: false,
      socket: null,
      retryTimer: null,
      busy: false,
      frame: null,
      loaded: null,
      view: null,
      stats: { occupied: 0, free: 0, unknown: 0, area: 0 },
      saveName: "",
      saveStartedAt: 0,
      watchTimer: null,
      newMapKey: "",
      lastSaveState: "idle",
    },
  };
  let suppressClick = false;
  let dragState = null;
  let connectDrag = null;
  let drawQueued = false;

  const el = (id) => document.getElementById(id);

  function setMessage(text, isError = false) {
    const node = el("wbMessage");
    node.textContent = text || "";
    node.classList.toggle("error", Boolean(isError));
  }

  async function api(path, options = {}) {
    if (window.s100Api) return window.s100Api(path, options);
    const response = await fetch(path, {
      method: options.method || "GET",
      headers: options.body ? { "Content-Type": "application/json" } : {},
      body: options.body ? JSON.stringify(options.body) : undefined,
    });
    const payload = await response.json().catch(() => ({}));
    if (!response.ok) throw new Error(payload.message || response.status);
    return payload;
  }

  function setTab(tab) {
    const changed = state.tab !== tab;
    state.tab = tab;
    document.querySelectorAll("[data-wb-tab]").forEach((button) => {
      button.classList.toggle("is-selected", button.dataset.wbTab === tab);
    });
    document.querySelectorAll("[data-wb-panel]").forEach((panel) => {
      panel.hidden = panel.dataset.wbPanel !== tab;
    });
    window.dispatchEvent(new CustomEvent("s100:workbench-tab", { detail: { tab } }));
    // Refresh on open instead of waiting for the 6 s background poll.
    if (changed) {
      if (tab === "topology") refreshMaps().then(drawGraph);
      else if (tab === "mapping") {
        refreshMaps();
        refreshProfiles();
        updateMappingPanel();
        if (state.mapping.loaded) renderLiveMap();
      } else if (tab === "missions") refreshMissions();
      else if (tab === "diagnostics") refreshDiagnostics();
    }
    syncVisualSubscription();
    syncMapSocket();
    updateAlignGate();
    if (tab !== "topology" && state.connectFrom) resetConnectState();
    updateConnectHint();
    if (tab === "topology") drawGraph();
  }

  document.querySelectorAll("[data-wb-tab]").forEach((button) => {
    button.addEventListener("click", () => setTab(button.dataset.wbTab));
  });

  function updateStatusHeader(status) {
    state.status = status;
    el("wbMode").textContent = status.mode || "IDLE";
    el("wbProfile").textContent = status.profile || "无 profile";
    el("wbRole").textContent = window.S100_AUTH?.role || "viewer";
    // The topology tab has its own gate banner and inline error area; a generic
    // message here would overwrite the actionable text the operator needs.
    if (status.pose_required && !status.pose_confirmed
        && state.tab !== "topology") {
      setMessage("地图已切换：需要发布新的初始定位并等待 AMCL 位姿。", false);
    }
    updateAlignGate();
    updateMappingPanel();
    updateMissionGate();
    updateRobotState();
    if (state.tab === "mapping" && state.mapping.loaded) renderLiveMap();
  }

  window.addEventListener("s100:status-update", (event) => {
    if (event.detail?.status) updateStatusHeader(event.detail.status);
  });
  window.addEventListener("s100:auth", (event) => {
    const role = event.detail?.role || "viewer";
    el("wbRole").textContent = role;
    el("wbLogout").hidden = !event.detail?.enabled;
  });

  // Mission start needs a live map pose.  The gate is re-armed whenever
  // localization restarts (starting the TOPOLOGY profile does that), so say so
  // before the operator hits a controller-side TF error.
  function updateMissionGate() {
    const button = el("wbCreateMission");
    const hint = el("wbMissionGate");
    if (!button || !hint) return;
    const status = state.status || {};
    const blocked = Boolean(status.pose_required) && !status.pose_confirmed;
    button.disabled = blocked || !state.active;
    const text = !state.active
      ? "没有活动地图：先在「建图与地图」激活一张图。"
      : (blocked
        ? "定位门控未通过：拓扑页「设置初始位姿」并等 AMCL 出位姿后再创建任务。"
        : "");
    hint.textContent = text;
    hint.hidden = !text;
  }

  // Chassis/lidar are started by the Web service itself at boot; this badge
  // and button make that visible and repeatable after a manual stop.
  function updateRobotState() {
    const status = state.status || {};
    const badge = el("wbRobotState");
    const button = el("wbStartRobot");
    if (!badge || !button) return;
    const base = Boolean(status.base_available);
    const lidar = Boolean(status.lidar_available);
    const ready = base && lidar;
    let text = "底盘/雷达就绪";
    if (!base && !lidar) text = "底盘/雷达未启动";
    else if (!base) text = "底盘未启动";
    else if (!lidar) text = "雷达未启动";
    if (badge.textContent !== text) badge.textContent = text;
    badge.dataset.state = ready ? "ready" : "waiting";
    button.hidden = ready;
    const role = window.S100_AUTH?.role || "admin";
    button.disabled = role !== "admin";
    button.title = role === "admin"
      ? "通过 Web 服务启动 base / lidar（不会让车移动）"
      : "需要 admin 角色";
  }

  async function startRobotModules() {
    const status = state.status || {};
    const targets = [];
    if (!status.base_available) targets.push("base");
    if (!status.lidar_available) targets.push("lidar");
    if (!targets.length) {
      updateRobotState();
      return;
    }
    for (const name of targets) {
      try {
        setMessage(`正在启动 ${name}…`);
        await api(`/api/v1/modules/${name}/start`, {
          method: "POST",
          body: {},
        });
      } catch (error) {
        setMessage(`${name} 启动失败：${error.message}`, true);
        return;
      }
    }
    setMessage(
      "已请求启动 " + targets.join(" + ") + "；等 /odom、/scan 就绪即可建图或定位");
    refreshProfiles();
  }

  function formatTimestamp(value) {
    if (!value) return "—";
    const date = new Date(Number(value) * 1000);
    if (Number.isNaN(date.getTime())) return "—";
    return date.toLocaleString("zh-CN", { hour12: false });
  }

  // Match the canvas backing store to the map aspect ratio: a 400x562 grid in
  // a 4:3 canvas wastes half the area on black bars.
  function sizeLiveCanvas(image) {
    const canvas = el("wbLiveMap");
    if (!canvas || !image || !image.width || !image.height) return;
    const factor = Math.min(
      1.8, 760 / image.width, 900 / image.height);
    const width = Math.max(240, Math.round(image.width * factor));
    const height = Math.max(240, Math.round(image.height * factor));
    if (canvas.width !== width || canvas.height !== height) {
      canvas.width = width;
      canvas.height = height;
    }
  }

  function renderLiveMap() {
    const canvas = el("wbLiveMap");
    if (!canvas) return;
    const context = canvas.getContext("2d");
    context.fillStyle = "#101814";
    context.fillRect(0, 0, canvas.width, canvas.height);
    const mapping = state.mapping;
    const loaded = mapping.loaded;
    if (!loaded) {
      mapping.view = null;
      return;
    }
    const { image, frame } = loaded;
    sizeLiveCanvas(image);
    const scale = Math.min(
      canvas.width / image.width, canvas.height / image.height);
    const dx = (canvas.width - image.width * scale) / 2;
    const dy = (canvas.height - image.height * scale) / 2;
    context.imageSmoothingEnabled = false;
    context.drawImage(image, dx, dy, image.width * scale, image.height * scale);
    mapping.view = {
      dx,
      dy,
      scale,
      image,
      frame,
      step: Math.max(1, Number(frame.scale) || 1),
    };
    drawSlamPose(context, mapping.view);
  }

  // SLAM pose (map -> base_footprint) comes from the backend status; AMCL is
  // not running in MAPPING mode, so /ws/visual has no pose to draw.
  function drawSlamPose(context, view) {
    const pose = state.status?.slam_pose;
    if (!pose || !view) return;
    const { frame, step, dx, dy, scale } = view;
    const cols = Math.max(1, Math.floor(frame.width / step));
    const rows = Math.max(1, Math.floor(frame.height / step));
    if (cols < 1 || rows < 1) return;
    const px = dx + ((pose.x - frame.origin_x) / (frame.resolution * step)) * scale;
    const py = dy + (rows - (pose.y - frame.origin_y) / (frame.resolution * step)) * scale;
    if (!Number.isFinite(px) || !Number.isFinite(py)) return;
    if (px < dx - 20 || px > dx + cols * scale + 20
        || py < dy - 20 || py > dy + rows * scale + 20) {
      return;
    }
    const radius = Math.min(22, Math.max(11,
      (0.30 / (frame.resolution * step)) * scale));
    context.save();
    context.translate(px, py);
    context.rotate(-(Number(pose.yaw) || 0));
    context.fillStyle = "rgba(255, 214, 102, 0.94)";
    context.beginPath();
    context.moveTo(radius * 1.15, 0);
    context.lineTo(-radius * 0.7, radius * 0.7);
    context.lineTo(-radius * 0.35, 0);
    context.lineTo(-radius * 0.7, -radius * 0.7);
    context.closePath();
    context.fill();
    context.strokeStyle = "#1b2a22";
    context.lineWidth = 1.5;
    context.stroke();
    context.restore();
    context.font = "12px system-ui, sans-serif";
    context.fillStyle = "rgba(255, 214, 102, 0.94)";
    context.fillText("车", px + radius + 4, py - radius);
  }

  function updateLiveMapStats(frame, image) {
    const canvas = document.createElement("canvas");
    canvas.width = image.width;
    canvas.height = image.height;
    const context = canvas.getContext("2d", { willReadFrequently: true });
    context.drawImage(image, 0, 0);
    const pixels = context.getImageData(0, 0, image.width, image.height).data;
    let occupied = 0;
    let free = 0;
    let unknown = 0;
    for (let index = 0; index < pixels.length; index += 4) {
      const shade = pixels[index];
      if (shade === 0) occupied += 1;
      else if (shade === 254) free += 1;
      else unknown += 1;
    }
    const step = Math.max(1, Number(frame.scale) || 1);
    const cell = Number(frame.resolution) * step;
    const area = free * cell * cell;
    state.mapping.stats = { occupied, free, unknown, area };
    el("wbLiveMapStats").textContent = [
      `空闲 ${area.toFixed(1)} m²`,
      `墙 ${occupied} 格`,
      `未知 ${unknown} 格`,
    ].join(" · ");
    el("wbLiveMapStatus").textContent =
      `seq ${frame.seq} · ${frame.width}×${frame.height} 格 · `
      + `更新 ${new Date().toLocaleTimeString("zh-CN", { hour12: false })}`;
  }

  function drawLiveMap(frame) {
    if (!frame || frame.type === "error") return;
    if (!frame.png) {
      el("wbLiveMapStatus").textContent = "地图帧没有图像数据";
      return;
    }
    const mapping = state.mapping;
    mapping.frame = frame;
    const image = new Image();
    image.addEventListener("load", () => {
      mapping.loaded = { image, frame };
      renderLiveMap();
      updateLiveMapStats(frame, image);
    });
    image.addEventListener("error", () => {
      el("wbLiveMapStatus").textContent = "地图图像解码失败";
    });
    image.src = `data:image/png;base64,${frame.png}`;
  }

  function connectMapSocket() {
    const mapping = state.mapping;
    if (!("WebSocket" in window)) return;
    if (!mapping.wantSocket || mapping.socket) return;
    const protocol = location.protocol === "https:" ? "wss" : "ws";
    const socket = new WebSocket(`${protocol}://${location.host}/ws/map`);
    mapping.socket = socket;
    socket.addEventListener("message", (event) => {
      try {
        const frame = JSON.parse(event.data);
        if (frame.type === "map") {
          mapping.busy = false;
          drawLiveMap(frame);
        }
        if (frame.type === "error") {
          // The board allows one map client.  Right after a page refresh the
          // previous socket can still be counted for a moment, so retry fast
          // instead of showing "busy" for five seconds.
          mapping.busy = frame.code === "map_client_full";
          el("wbLiveMapStatus").textContent = mapping.busy
            ? "地图流被旧页面占用，正在重试…"
            : (frame.message || "地图流繁忙");
        }
      } catch (error) {
        el("wbLiveMapStatus").textContent = "地图数据解析失败";
      }
    });
    socket.addEventListener("close", () => {
      mapping.socket = null;
      if (mapping.wantSocket && document.visibilityState === "visible") {
        const delay = mapping.busy ? 700 : 5000;
        mapping.busy = false;
        if (delay > 1000) {
          el("wbLiveMapStatus").textContent = "地图流断开，5 秒后重连";
        }
        mapping.retryTimer = setTimeout(connectMapSocket, delay);
      }
    });
    socket.addEventListener("error", () => socket.close());
  }

  // /ws/map allows one client and every frame costs board CPU, so only hold it
  // while the mapping tab is actually visible.
  function syncMapSocket() {
    const mapping = state.mapping;
    const should = state.tab === "mapping"
      && document.visibilityState === "visible";
    mapping.wantSocket = should;
    if (mapping.retryTimer) {
      clearTimeout(mapping.retryTimer);
      mapping.retryTimer = null;
    }
    if (should) {
      connectMapSocket();
    } else if (mapping.socket) {
      mapping.socket.close();
      mapping.socket = null;
    }
  }

  async function refreshMaps(forceGraph = false) {
    try {
      const payload = await api("/api/v1/maps");
      state.maps = payload.maps || [];
      state.active = payload.active || null;
      renderMaps();
      updateAlignGate();
      const key = state.active
        ? `${state.active.id}:${state.active.revision}` : "";
      if (state.active && (forceGraph || key !== state.graphKey)) {
        const changedMap = Boolean(state.graphKey) && state.graphKey !== key;
        state.graphKey = key;
        if (changedMap) resetVisualForMapChange();
        await loadGraph();
      }
    } catch (error) {
      if (error.status !== 409) setMessage(error.message, true);
    }
  }

  function renderMaps() {
    const list = el("wbMapList");
    // The list is refreshed every 6 s; rebuilding identical DOM would swallow
    // a click that lands mid-render.
    const signature = state.maps
      .map((map) => `${map.id}:${map.revision}:${map.status}`)
      .join("|") + `#${state.mapping.newMapKey}`;
    if (list.dataset.signature === signature) return;
    list.dataset.signature = signature;
    list.replaceChildren();
    if (!state.maps.length) {
      const empty = document.createElement("p");
      empty.className = "hint";
      empty.textContent = "还没有地图：建图后保存，或上传外部 PGM/YAML。";
      list.append(empty);
      return;
    }
    const role = window.S100_AUTH?.role || "admin";
    for (const map of state.maps) {
      const item = document.createElement("article");
      item.className = "map-item";
      item.dataset.active = String(Boolean(map.active));
      item.dataset.fresh = String(
        state.mapping.newMapKey === `${map.id}:${map.revision}`);

      const thumb = document.createElement("img");
      thumb.className = "map-thumb";
      thumb.alt = `${map.name} r${map.revision}`;
      thumb.src = `/api/v1/maps/${map.id}/${map.revision}/preview.png`;

      const body = document.createElement("div");
      body.className = "map-body";
      const title = document.createElement("strong");
      title.textContent = `${map.name} · r${map.revision}`;
      const detail = document.createElement("span");
      detail.textContent =
        `${map.status} · ${Number(map.resolution).toFixed(3)} m/px · `
        + `${formatTimestamp(map.created_at)}`;

      const actions = document.createElement("div");
      actions.className = "button-row map-actions";

      const activate = document.createElement("button");
      activate.className = "compact-button";
      activate.type = "button";
      activate.textContent = map.active ? "活动地图" : "激活替换";
      activate.disabled = Boolean(map.active) || !["admin", "operator"].includes(role);
      activate.addEventListener("click", async () => {
        const question = map.active
          ? ""
          : `把板卡当前地图换成 ${map.name} r${map.revision}？\n\n`
            + "1) 会先停掉当前 profile；\n"
            + "2) 激活后必须重新初始定位；\n"
            + "3) 拓扑点位绑定旧图，需要在新图上重新标定。";
        if (question && !window.confirm(question)) return;
        activate.disabled = true;
        try {
          await api(`/api/v1/maps/${map.id}/${map.revision}/activate`, {
            method: "POST",
            body: {},
          });
          setMessage(
            `已激活 ${map.name} r${map.revision}：请在拓扑页重新初始定位，`
            + "再重建拓扑点位。");
          await refreshMaps(true);
        } catch (error) {
          setMessage(error.message, true);
          activate.disabled = false;
        }
      });

      const download = document.createElement("a");
      download.className = "compact-button";
      download.href = `/api/v1/maps/${map.id}/${map.revision}/download`;
      download.textContent = "下载";
      download.title = "下载 map.yaml + map.pgm 到本机备份";

      actions.append(activate, download);
      body.append(title, detail, actions);
      item.append(thumb, body);
      list.append(item);
    }
  }

  function updateMappingPanel() {
    const status = state.status || {};
    const mode = status.mode || "IDLE";
    const mapping = mode === "MAPPING";
    const role = window.S100_AUTH?.role || "admin";
    const canAdmin = role === "admin";
    const baseReady = status.base_available !== false;
    const lidarReady = status.lidar_available !== false;
    const estop = Boolean(status.estop_active);

    const start = el("wbStartMapping");
    const stop = el("wbStopMapping");
    if (start) {
      start.disabled = mapping || !canAdmin || !baseReady || !lidarReady || estop;
      start.title = canAdmin ? "启动 s100-slam（AMCL/Nav2 会先停止）"
        : "需要 admin 角色";
    }
    if (stop) {
      stop.disabled = !mapping || !canAdmin;
      stop.title = canAdmin ? "停止 s100-slam" : "需要 admin 角色";
    }

    const badge = el("wbMappingState");
    if (badge) {
      badge.textContent = mapping ? "建图中" : mode;
      badge.dataset.state = mapping ? "live" : "idle";
    }

    const reasons = [];
    if (!baseReady) reasons.push("底盘未就绪（/odom 无发布者）");
    if (!lidarReady) reasons.push("雷达未就绪（/scan 无发布者）");
    if (estop) reasons.push("急停锁定中");
    if (!canAdmin) reasons.push("需要 admin 角色才能切换 profile");
    if (mapping) {
      reasons.push("低速行驶；先保存再停止，停止后未保存的图会丢");
    }
    const hint = el("wbMappingHint");
    if (hint) {
      hint.textContent = reasons.length
        ? reasons.join("；")
        : `当前模式 ${mode}`;
      hint.classList.toggle(
        "error", !mapping && (!baseReady || !lidarReady || estop));
    }

    const saveState = status.map_save_state || "idle";
    const line = el("wbSaveState");
    if (line) {
      if (saveState === "saving") {
        line.textContent =
          `正在保存 ${status.map_save_name || ""}（map_saver 最多等 20 s）…`;
      } else if (saveState === "saved") {
        line.textContent =
          `已保存 ${status.map_saved_map_id} r${status.map_saved_map_revision}`
          + `（${formatTimestamp(status.map_saved_at)}）：到底下「地图版本」激活替换。`;
      } else if (saveState === "failed") {
        line.textContent = `保存失败：${status.map_save_message || "未知错误"}`;
      } else {
        line.textContent = "保存后是 candidate，激活才会被定位使用。";
      }
      line.classList.toggle("error", saveState === "failed");
    }

    const form = el("wbSaveMapForm");
    if (form) {
      const submit = form.querySelector("button");
      if (submit) submit.disabled = !mapping || saveState === "saving";
    }
    if (state.mapping.lastSaveState !== saveState) {
      state.mapping.lastSaveState = saveState;
      if (saveState === "saved") handleMapSaved();
    }
  }

  function defaultMapName() {
    const now = new Date();
    const pad = (value) => String(value).padStart(2, "0");
    return `site_${now.getFullYear()}${pad(now.getMonth() + 1)}`
      + `${pad(now.getDate())}_${pad(now.getHours())}${pad(now.getMinutes())}`;
  }

  function handleMapSaved() {
    const status = state.status || {};
    if (!status.map_saved_map_id) return;
    state.mapping.newMapKey =
      `${status.map_saved_map_id}:${status.map_saved_map_revision}`;
    setMessage(
      `地图已保存：${status.map_saved_map_id} r${status.map_saved_map_revision}。`
      + "可以停止建图，然后在地图版本里激活替换。");
    refreshMaps(true);
  }

  async function startMapping() {
    const name = el("wbSaveMapName");
    if (name && !name.value.trim()) name.value = defaultMapName();
    state.mapping.loaded = null;
    state.mapping.frame = null;
    el("wbSaveState").textContent = "开始建图后，走一圈再保存。";
    try {
      await api("/api/v1/profiles/mapping/start", {
        method: "POST",
        body: {},
      });
      setMessage("已请求开始建图：等 slam_toolbox 起来，左侧出现地图即成功");
      await refreshProfiles();
    } catch (error) {
      setMessage(error.message, true);
    }
  }

  async function stopMapping() {
    const saved = (state.status?.map_save_state || "idle") === "saved";
    if (!saved && !window.confirm(
      "这次建的图还没保存。停止建图后未保存的地图会丢失，确定停止？")) {
      return;
    }
    try {
      await api("/api/v1/profiles/active/stop", {
        method: "POST",
        body: {},
      });
      setMessage("已请求停止建图");
      state.mapping.loaded = null;
      state.mapping.frame = null;
      renderLiveMap();
      el("wbLiveMapStatus").textContent = "已停止建图";
      await refreshProfiles();
    } catch (error) {
      setMessage(error.message, true);
    }
  }

  function parsePgmMap(buffer) {
    const bytes = new Uint8Array(buffer);
    let index = 0;
    const tokens = [];
    function skipSpace() {
      while (index < bytes.length) {
        const byte = bytes[index];
        if (byte === 35) {
          while (index < bytes.length && bytes[index] !== 10) index += 1;
        } else if (byte === 32 || byte === 9 || byte === 10 || byte === 13) {
          index += 1;
        } else {
          break;
        }
      }
    }
    function readToken() {
      skipSpace();
      const start = index;
      while (index < bytes.length &&
             ![32, 9, 10, 13, 35].includes(bytes[index])) index += 1;
      return new TextDecoder().decode(bytes.slice(start, index));
    }
    while (tokens.length < 4) tokens.push(readToken());
    if (tokens[0] !== "P5") throw new Error("只支持 P5 PGM");
    const width = Number(tokens[1]);
    const height = Number(tokens[2]);
    if (!width || !height) throw new Error("PGM 尺寸无效");
    if (bytes[index] === 13) index += 1;
    if (bytes[index] === 10) index += 1;
    const canvas = document.createElement("canvas");
    canvas.width = width;
    canvas.height = height;
    const context = canvas.getContext("2d");
    const image = context.createImageData(width, height);
    for (let offset = 0; offset < width * height; offset += 1) {
      const value = bytes[index + offset] ?? 255;
      image.data[offset * 4] = value;
      image.data[offset * 4 + 1] = value;
      image.data[offset * 4 + 2] = value;
      image.data[offset * 4 + 3] = 255;
    }
    context.putImageData(image, 0, 0);
    return canvas;
  }

  async function loadMapImage() {
    if (!state.active) return;
    const key = `${state.active.id}:${state.active.revision}`;
    if (state.imageKey === key) return;
    try {
      const response = await fetch(
        `/api/v1/maps/${state.active.id}/${state.active.revision}/image`,
        { cache: "no-store" });
      if (!response.ok) throw new Error("地图图像不可用");
      state.image = parsePgmMap(await response.arrayBuffer());
      state.imageKey = key;
      clearanceCache.clear();
      resetZoom();
    } catch (error) {
      state.image = null;
      setMessage(error.message, true);
    }
  }

  function baseScale() {
    const canvas = el("wbGraphCanvas");
    return Math.min(
      (canvas.width - 40) / state.image.width,
      (canvas.height - 40) / state.image.height,
    );
  }

  function mapTransform() {
    const canvas = el("wbGraphCanvas");
    if (!state.image || !state.active) {
      return { scale: 30, offsetX: 30, offsetY: 30, width: 0, height: 0 };
    }
    const scale = baseScale() * state.zoom;
    return {
      scale,
      offsetX: (canvas.width - state.image.width * scale) / 2 + state.panX,
      offsetY: (canvas.height - state.image.height * scale) / 2 + state.panY,
      width: state.image.width,
      height: state.image.height,
    };
  }

  function updateZoomLabel() {
    el("wbZoomLabel").textContent = `${Math.round(state.zoom * 100)}%`;
  }

  // Keep the world point under the cursor fixed while zooming.
  function zoomAt(px, py, factor) {
    if (!state.image || !state.active) return;
    const world = canvasToWorld(px, py);
    if (!world) return;
    state.zoom = Math.min(16, Math.max(0.5, state.zoom * factor));
    const canvas = el("wbGraphCanvas");
    const scale = baseScale() * state.zoom;
    const col = (world.x - state.active.origin_x) / state.active.resolution;
    const row = (world.y - state.active.origin_y) / state.active.resolution;
    state.panX = px - col * scale
      - (canvas.width - state.image.width * scale) / 2;
    state.panY = py - (state.image.height - row) * scale
      - (canvas.height - state.image.height * scale) / 2;
    updateZoomLabel();
    drawGraph();
  }

  function resetZoom() {
    state.zoom = 1;
    state.panX = 0;
    state.panY = 0;
    updateZoomLabel();
    drawGraph();
  }

  function worldToCanvas(x, y) {
    if (!state.active) return { x: 0, y: 0 };
    const transform = mapTransform();
    const col = (x - state.active.origin_x) / state.active.resolution;
    const row = (y - state.active.origin_y) / state.active.resolution;
    return {
      x: transform.offsetX + col * transform.scale,
      y: transform.offsetY + (transform.height - row) * transform.scale,
    };
  }

  function canvasToWorld(px, py) {
    if (!state.active || !state.image) return null;
    const transform = mapTransform();
    const col = (px - transform.offsetX) / transform.scale;
    const row = transform.height - (py - transform.offsetY) / transform.scale;
    return {
      x: state.active.origin_x + col * state.active.resolution,
      y: state.active.origin_y + row * state.active.resolution,
    };
  }

  // ---- 实时对齐 ---------------------------------------------------------
  // Everything below shares the single /ws/visual connection owned by
  // live.js.  The grid is the map frame: cloud points are projected with
  // geometry.js (laser offset only, never the 180-degree laser_link yaw).
  const VISUAL_STALE_MS = 2500;
  const VISUAL_RANGE_LIMIT = 25;
  const POSE_WAIT_TIMEOUT_MS = 10000;

  function geometry() {
    return window.S100Geometry || null;
  }

  function usablePose() {
    const geo = geometry();
    if (!geo) return null;
    return geo.poseIsUsable(state.visual.pose) ? state.visual.pose : null;
  }

  function deg(radians) {
    return (radians * 180 / Math.PI).toFixed(1);
  }

  function requestGraphDraw() {
    if (drawQueued) return;
    drawQueued = true;
    requestAnimationFrame(() => {
      drawQueued = false;
      if (state.tab === "topology" && document.visibilityState === "visible") {
        drawGraph();
      }
    });
  }

  function visualStatusText(now) {
    const visual = state.visual;
    if (!visual.enabled) return "";
    if (!state.active) return "先激活地图";
    const streamState = visual.status.state;
    if (streamState === "connecting") return "正在连接视觉流…";
    if (streamState === "reconnecting") return "视觉流断开，正在重连…";
    if (streamState === "hidden") return "页面不可见，视觉流已断开";
    if (!visual.frameAt) return "等待视觉流数据…";
    if (now - visual.frameAt > VISUAL_STALE_MS) return "数据延迟（超过 2.5 s）";
    if (!visual.scan) return "等待雷达数据";
    const geo = geometry();
    if (!geo) return "坐标模块未加载";
    const check = geo.frameCheck(visual.scan);
    if (!check.ok) return check.message;
    if (!usablePose()) {
      const status = state.status;
      if (status && !["LOCALIZATION", "TOPOLOGY"].includes(status.mode)) {
        return "定位未启动：先启动 localization";
      }
      if (status && status.amcl_available === false) {
        return "AMCL 尚未就绪，请稍等…";
      }
      return "无位姿：用「设置初始位姿」拖出车的位置与朝向";
    }
    if (visual.pose && visual.pose.stale) {
      return "位姿 30 s 未更新（静止时可能正常）";
    }
    return "激光与位姿正常";
  }

  function updateVisualStatus() {
    const visual = state.visual;
    el("wbCloudLegend").hidden = !visual.enabled;
    const status = el("wbCloudStatus");
    const text = visualStatusText(Date.now());
    if (status.textContent !== text) status.textContent = text;
    status.dataset.state = text === "激光与位姿正常" ? "live"
      : (/过期|未更新|拒绝|延迟|断开|AMCL 位姿|定位未启动|尚未就绪|无位姿/
        .test(text) ? "warn" : "waiting");
    const lines = visual.scan ? visual.scan.ranges.length : 0;
    const countText =
      `${visual.pointCount} 点 · ${lines} 线 · `
      + (visual.density === "half" ? "半量" : "全量");
    if (el("wbCloudCount").textContent !== countText) {
      el("wbCloudCount").textContent = countText;
    }
    el("wbPoseMode").disabled = !state.active;
    el("wbLocate").disabled = !visual.enabled || !usablePose();
  }

  // What blocks an initial pose right now, in words the operator can act on.
  function poseGateReason() {
    if (!state.active) return "没有活动地图：先在「建图与地图」激活地图。";
    const status = state.status;
    if (!status) return "";
    if (status.base_available === false || status.lidar_available === false) {
      return "底盘或雷达未就绪：先在「系统模块」启动 base / lidar。";
    }
    const mode = status.mode || "IDLE";
    if (mode === "MAPPING" || mode === "LEGACY_NAV") {
      return `当前 ${mode}：请先停止该 profile，再启动 localization。`;
    }
    if (!["LOCALIZATION", "TOPOLOGY"].includes(mode)) {
      return `定位未启动（当前 ${mode}），设置初始位姿会被拒绝。`;
    }
    if (status.amcl_available === false) {
      return "AMCL 尚未就绪，请等 localization 启动完成。";
    }
    return "";
  }

  function updateAlignGate() {
    const gate = el("wbAlignGate");
    if (!gate) return;
    const reason = poseGateReason();
    gate.hidden = !reason;
    const text = el("wbAlignGateText");
    if (text.textContent !== reason) text.textContent = reason;
    const mode = state.status?.mode || "IDLE";
    const role = window.S100_AUTH?.role || "admin";
    const canOfferStart = /定位未启动/.test(reason) && mode === "IDLE";
    const button = el("wbStartLocalization");
    button.hidden = !canOfferStart;
    button.disabled = !canOfferStart || role !== "admin";
    button.title = role === "admin"
      ? "启动 localization（不会让车移动）" : "需要 admin 角色";
  }

  async function startLocalizationFromTopology() {
    const button = el("wbStartLocalization");
    button.disabled = true;
    el("wbAlignGateText").textContent = "正在启动 localization…";
    try {
      await api("/api/v1/profiles/localization/start", {
        method: "POST", body: {},
      });
      setMessage("已请求启动 localization，等待 AMCL 就绪（不会让车移动）");
    } catch (error) {
      el("wbAlignGateText").textContent = `启动失败：${error.message}`;
      button.disabled = false;
    }
  }

  function setPoseError(text) {
    const node = el("wbPoseError");
    node.textContent = text || "";
    node.hidden = !text;
  }

  function updateAlignControls() {
    const toggle = el("wbAlignToggle");
    toggle.classList.toggle("is-selected", state.visual.enabled);
    toggle.setAttribute("aria-pressed", String(state.visual.enabled));
    el("wbPoseMode").classList.toggle(
      "is-selected", state.visual.mode !== "idle");
    updateVisualStatus();
    updateAlignGate();
  }

  function syncVisualSubscription() {
    const should = state.visual.enabled
      && state.tab === "topology"
      && document.visibilityState === "visible";
    if (should && !state.visual.unsubscribe) {
      if (!window.S100Live || !window.S100Live.stream) {
        setMessage("视觉流模块未加载，请刷新页面", true);
        return;
      }
      state.visual.frameAt = 0;
      state.visual.status = window.S100Live.getStatus();
      state.visual.unsubscribe = window.S100Live.subscribe(applyVisualFrame);
    } else if (!should && state.visual.unsubscribe) {
      state.visual.unsubscribe();
      state.visual.unsubscribe = null;
      state.visual.frameAt = 0;
    }
  }

  function applyVisualFrame(frame) {
    const visual = state.visual;
    visual.frameAt = Date.now();
    visual.pose = frame.pose || null;
    visual.scan = frame.scan || null;
    maybeCompletePoseWait(frame);
    followRobot();
    updateVisualStatus();
    requestGraphDraw();
  }

  function followRobot() {
    const visual = state.visual;
    const pose = usablePose();
    if (!visual.follow || !pose || pose.stale) return;
    if (visual.followSeq === pose.seq) return;
    visual.followSeq = pose.seq;
    centerOnRobot(false);
  }

  function centerOnRobot(announce) {
    if (!state.image || !state.active) {
      if (announce) setMessage("先激活地图", true);
      return false;
    }
    const pose = usablePose();
    if (!pose) {
      if (announce) setMessage("还没有 AMCL 位姿", true);
      return false;
    }
    const canvas = el("wbGraphCanvas");
    const position = worldToCanvas(pose.x, pose.y);
    state.panX += canvas.width / 2 - position.x;
    state.panY += canvas.height / 2 - position.y;
    drawGraph();
    return true;
  }

  function drawRobotArrow(context, pose) {
    const position = worldToCanvas(pose.x, pose.y);
    const stale = Boolean(pose.stale);
    context.save();
    context.translate(position.x, position.y);
    // Canvas y grows downwards while map y grows upwards.
    context.rotate(-pose.yaw);
    context.beginPath();
    context.moveTo(15, 0);
    context.lineTo(-9, 8);
    context.lineTo(-4, 0);
    context.lineTo(-9, -8);
    context.closePath();
    context.fillStyle = stale
      ? "rgba(154, 168, 160, 0.85)" : "rgba(95, 219, 138, 0.95)";
    context.fill();
    context.lineWidth = 2;
    context.strokeStyle = stale ? "#9aa8a0" : "#1d6b3f";
    if (stale) context.setLineDash([4, 3]);
    context.stroke();
    context.setLineDash([]);
    context.restore();
    context.beginPath();
    context.arc(position.x, position.y, 2.5, 0, Math.PI * 2);
    context.fillStyle = stale ? "#9aa8a0" : "#eef1ed";
    context.fill();
  }

  function drawVisualOverlay(context) {
    const visual = state.visual;
    visual.pointCount = 0;
    if (!visual.enabled) {
      updateVisualStatus();
      return;
    }
    if (!state.image || !state.active) {
      updateVisualStatus();
      return;
    }
    const geo = geometry();
    const pose = usablePose();
    if (geo && pose && visual.scan && geo.frameCheck(visual.scan).ok) {
      const count = geo.scanPointsToMap(
        visual.scan, pose, visual.points, {
          step: visual.density === "half" ? 2 : 1,
          rangeLimit: VISUAL_RANGE_LIMIT,
        });
      if (count > 0) {
        const transform = mapTransform();
        const resolution = state.active.resolution;
        const originX = state.active.origin_x;
        const originY = state.active.origin_y;
        context.beginPath();
        for (let index = 0; index < count; index += 1) {
          const col = (visual.points[index * 2] - originX) / resolution;
          const row = (visual.points[index * 2 + 1] - originY) / resolution;
          const px = transform.offsetX + col * transform.scale;
          const py = transform.offsetY
            + (transform.height - row) * transform.scale;
          context.rect(px - 1, py - 1, 2.2, 2.2);
        }
        context.fillStyle = "rgba(67, 213, 196, 0.92)";
        context.fill();
      }
      visual.pointCount = count;
    }
    if (pose) drawRobotArrow(context, pose);
    drawPoseDraft(context);
    updateVisualStatus();
  }

  function drawPoseDraft(context) {
    const visual = state.visual;
    let start = null;
    let end = null;
    if (visual.mode === "dragging" && visual.dragStart && visual.dragEnd) {
      start = visual.dragStart.world;
      end = visual.dragEnd.world;
    } else if (visual.pending) {
      start = { x: visual.pending.x, y: visual.pending.y };
      end = {
        x: start.x + Math.cos(visual.pending.yaw) * 1.2,
        y: start.y + Math.sin(visual.pending.yaw) * 1.2,
      };
    }
    if (!start || !end) return;
    const a = worldToCanvas(start.x, start.y);
    const b = worldToCanvas(end.x, end.y);
    const angle = Math.atan2(b.y - a.y, b.x - a.x);
    context.save();
    context.strokeStyle = "#f6c85f";
    context.lineWidth = 2;
    context.setLineDash([6, 4]);
    context.beginPath();
    context.moveTo(a.x, a.y);
    context.lineTo(b.x, b.y);
    context.stroke();
    context.setLineDash([]);
    context.beginPath();
    context.moveTo(b.x, b.y);
    context.lineTo(b.x - 11 * Math.cos(angle - 0.42),
      b.y - 11 * Math.sin(angle - 0.42));
    context.lineTo(b.x - 11 * Math.cos(angle + 0.42),
      b.y - 11 * Math.sin(angle + 0.42));
    context.closePath();
    context.fillStyle = "#f6c85f";
    context.fill();
    context.beginPath();
    context.arc(a.x, a.y, 4, 0, Math.PI * 2);
    context.stroke();
    context.restore();
  }

  function updateAlignHint() {
    const visual = state.visual;
    const hint = el("wbAlignHint");
    if (visual.mode === "armed") {
      hint.hidden = false;
      hint.textContent = "点住车在地图上的位置，拖动给出车头方向（Esc 取消）";
    } else if (visual.mode === "dragging"
        && visual.dragStart && visual.dragEnd) {
      hint.hidden = false;
      const geo = geometry();
      const start = visual.dragStart.world;
      const end = visual.dragEnd.world;
      const yaw = geo ? geo.yawFromDrag(start.x, start.y, end.x, end.y) : 0;
      hint.textContent =
        `x ${start.x.toFixed(2)} · y ${start.y.toFixed(2)} · yaw ${deg(yaw)}°`;
    } else {
      hint.hidden = true;
    }
  }

  function selectTool(tool) {
    state.tool = tool;
    resetConnectState();
    document.querySelectorAll("[data-wb-tool]").forEach((item) => {
      item.classList.toggle("is-selected", item.dataset.wbTool === tool);
    });
    if (tool === "connect") {
      setMessage(state.connectBidirectional
        ? "双向连线：点起点再点终点，一次建立两条相反方向的边；Esc 结束"
        : "单向连线：点起点再点终点；建立后自动接着连，点回上一个节点即补反向边");
    }
  }

  function nextId(prefix) {
    const used = new Set([
      ...(state.graph?.nodes || []).map((node) => node.id),
      ...(state.graph?.edges || []).map((edge) => edge.id),
    ]);
    let id;
    do {
      id = `${prefix}${state.counter++}`;
    } while (used.has(id));
    return id;
  }

  function findEdge(fromNode, toNode) {
    return (state.graph?.edges || []).find(
      (edge) => edge.from_node === fromNode
        && edge.to_node === toNode) || null;
  }

  function reverseEdgeOf(edge) {
    return findEdge(edge.to_node, edge.from_node);
  }

  function addEdge(fromNode, toNode) {
    const edge = {
      id: nextId("e"),
      from_node: fromNode,
      to_node: toNode,
      enabled: true,
    };
    state.graph.edges.push(edge);
    return edge;
  }

  function resetConnectState() {
    state.connectFrom = null;
    state.connectHover = null;
    state.connectPoint = null;
    connectDrag = null;
    updateConnectHint();
  }

  function finishConnect(message) {
    resetConnectState();
    if (message) setMessage(message);
    drawGraph();
  }

  // The connect tool keeps the target as the next source so a corridor is
  // drawn with one click per node; clicking the previous node immediately
  // creates the reverse edge instead of silently hitting a duplicate.
  function updateConnectHint() {
    const hint = el("wbConnectHint");
    if (!hint) return;
    const active = state.tab === "topology" && state.tool === "connect";
    hint.hidden = !active;
    if (!active) return;
    if (state.connectFrom) {
      const mode = state.connectBidirectional ? "双向" : "单向";
      const next = state.connectBidirectional
        ? "点终点一次建两条" : "建一条后以终点为新起点";
      hint.textContent =
        `${mode}连线：起点 ${state.connectFrom} → 下一点；${next} · Esc 结束`;
    } else {
      hint.textContent = state.connectBidirectional
        ? "双向连线：点一个节点作为起点，再点终点一次建两条 · 也可按住拖到终点"
        : "单向连线：点一个节点作为起点，再点终点；建完自动接着连 · 也可按住拖到终点";
    }
  }

  function createConnection(toNode) {
    if (!state.graph || !state.connectFrom || !toNode
        || state.connectFrom === toNode.id) {
      return null;
    }
    const fromId = state.connectFrom;
    const pairs = [[fromId, toNode.id]];
    if (state.connectBidirectional) pairs.push([toNode.id, fromId]);
    const created = [];
    for (const [from, to] of pairs) {
      if (findEdge(from, to)) continue;
      addEdge(from, to);
      created.push(`${from} → ${to}`);
    }
    const forward = findEdge(fromId, toNode.id);
    const backward = findEdge(toNode.id, fromId);
    const both = Boolean(forward && backward);
    let message;
    if (created.length === 2) {
      message = `已双向连接 ${fromId} ⇄ ${toNode.id}`;
    } else if (both && created.length === 1) {
      message = `已连接 ${created[0]}，现为双向 ${fromId} ⇄ ${toNode.id}`;
    } else if (both) {
      message = `${fromId} ⇄ ${toNode.id} 已双向连通`;
    } else if (created.length === 1) {
      message = `已连接 ${created[0]}；起点接续到 ${toNode.id}，`
        + `点 ${fromId} 可补反向边`;
    } else {
      message = `${fromId} → ${toNode.id} 已存在（单向）；`
        + `起点已切到 ${toNode.id}，点 ${fromId} 即补反向边`;
    }
    if (created.length) clearPlan("图已修改：请重新预览路线。");
    state.connectFrom = toNode.id;
    state.connectHover = null;
    state.connectPoint = null;
    selectNode(toNode);
    updateConnectHint();
    setMessage(`${message}。Esc 结束`);
    return { created };
  }

  function enterPoseMode() {
    if (!state.active) {
      setMessage("先激活地图", true);
      return;
    }
    if (!state.visual.enabled) setAlignEnabled(true);
    selectTool("select");
    const visual = state.visual;
    visual.mode = "armed";
    visual.pending = null;
    visual.dragStart = null;
    visual.dragEnd = null;
    el("wbPoseConfirm").hidden = true;
    el("wbGraphCanvas").style.cursor = "crosshair";
    setPoseError("");
    updateAlignControls();
    updateAlignHint();
    setMessage("点住车在地图上的位置，拖动给出车头方向");
    drawGraph();
  }

  function exitPoseMode(message) {
    const visual = state.visual;
    clearPoseWaitTimer();
    visual.mode = "idle";
    visual.pending = null;
    visual.dragStart = null;
    visual.dragEnd = null;
    visual.baselineSeq = null;
    el("wbPoseConfirm").hidden = true;
    el("wbAlignHint").hidden = true;
    el("wbGraphCanvas").style.cursor = "";
    setPoseError("");
    updateAlignControls();
    if (message) setMessage(message);
    drawGraph();
  }

  function clearPoseWaitTimer() {
    if (state.visual.waitTimer) {
      clearTimeout(state.visual.waitTimer);
      state.visual.waitTimer = null;
    }
  }

  function showPoseConfirm(x, y, yaw) {
    const visual = state.visual;
    visual.mode = "confirm";
    visual.pending = { x, y, yaw };
    el("wbPoseText").textContent =
      `设置到 (${x.toFixed(2)}, ${y.toFixed(2)}, ${deg(yaw)}°)？`;
    el("wbPoseConfirm").hidden = false;
    el("wbPoseApply").disabled = false;
    el("wbPoseCancel").disabled = false;
    setPoseError("");
    updateAlignControls();
    updateAlignHint();
    drawGraph();
  }

  function maybeCompletePoseWait(frame) {
    const visual = state.visual;
    if (visual.mode !== "waiting" || !frame.pose || frame.pose.stale) return;
    if (visual.baselineSeq !== null && frame.pose.seq <= visual.baselineSeq) {
      return;
    }
    clearPoseWaitTimer();
    const { x, y, yaw } = frame.pose;
    exitPoseMode();
    setMessage(
      `已对齐：AMCL 位姿更新为 (${Number(x).toFixed(2)}, ` +
      `${Number(y).toFixed(2)}, ${deg(Number(yaw))}°)`);
  }

  async function sendInitialPose() {
    const visual = state.visual;
    if (visual.mode !== "confirm" || !visual.pending || !state.active) return;
    const blocked = poseGateReason();
    if (blocked) {
      setPoseError(`${blocked} 先点上方「启动 localization」。`);
      return;
    }
    const { x, y, yaw } = visual.pending;
    visual.baselineSeq = visual.pose ? visual.pose.seq : null;
    visual.mode = "sending";
    setPoseError("");
    el("wbPoseApply").disabled = true;
    el("wbPoseCancel").disabled = true;
    el("wbPoseText").textContent = "正在发送初始位姿…";
    updateAlignControls();
    try {
      await api("/api/v1/localization/initial-pose", {
        method: "POST",
        body: {
          map_id: state.active.id,
          map_revision: state.active.revision,
          x: Number(x.toFixed(3)),
          y: Number(y.toFixed(3)),
          yaw: Number(yaw.toFixed(5)),
          confirm: true,
        },
      });
      if (visual.mode !== "sending") return;
      visual.mode = "waiting";
      el("wbPoseText").textContent = "已发送，等待新的 AMCL 位姿…";
      updateAlignControls();
      clearPoseWaitTimer();
      visual.waitTimer = setTimeout(() => {
        if (state.visual.mode !== "waiting") return;
        const current = state.visual.pending;
        state.visual.mode = "confirm";
        el("wbPoseApply").disabled = false;
        el("wbPoseCancel").disabled = false;
        el("wbPoseText").textContent = current
          ? `设置到 (${current.x.toFixed(2)}, ${current.y.toFixed(2)}, `
            + `${deg(current.yaw)}°)？` : "设置初始位姿";
        setPoseError(
          "10 s 内没有收到新的 AMCL 位姿；请检查 localization 的 AMCL 是否正常，"
          + "或再确认一次。");
        updateAlignControls();
      }, POSE_WAIT_TIMEOUT_MS);
    } catch (error) {
      if (visual.mode !== "sending") return;
      visual.mode = "confirm";
      el("wbPoseApply").disabled = false;
      el("wbPoseCancel").disabled = false;
      el("wbPoseText").textContent =
        `设置到 (${x.toFixed(2)}, ${y.toFixed(2)}, ${deg(yaw)}°)？`;
      const detail = error.payload?.code === "mode_denied"
        ? `${error.message}：先启动 localization。` : error.message;
      setPoseError(detail);
      updateAlignControls();
    }
  }

  function setAlignEnabled(next) {
    state.visual.enabled = Boolean(next);
    if (!state.visual.enabled) {
      exitPoseMode();
      state.visual.scan = null;
      state.visual.pose = null;
      state.visual.frameAt = 0;
      state.visual.pointCount = 0;
      state.visual.followSeq = null;
    }
    updateAlignControls();
    syncVisualSubscription();
    updateVisualStatus();
    drawGraph();
  }

  function resetVisualForMapChange() {
    const visual = state.visual;
    visual.scan = null;
    visual.pose = null;
    visual.frameAt = 0;
    visual.pointCount = 0;
    visual.followSeq = null;
    if (visual.mode !== "idle") exitPoseMode();
    clearanceCache.clear();
    clearSelection();
    clearPlan("地图已切换：请重新预览路线。");
    updateVisualStatus();
  }

  window.addEventListener("s100:visual-status", (event) => {
    state.visual.status = event.detail || { state: "idle" };
    if (state.visual.enabled) {
      updateVisualStatus();
      if (state.tab === "topology") requestGraphDraw();
    }
  });

  document.addEventListener("visibilitychange", () => {
    syncVisualSubscription();
    syncMapSocket();
    if (document.visibilityState === "visible" && state.tab === "topology") {
      requestGraphDraw();
    }
  });


  function drawGraph() {
    const canvas = el("wbGraphCanvas");
    const context = canvas.getContext("2d");
    context.clearRect(0, 0, canvas.width, canvas.height);
    context.fillStyle = "#101814";
    context.fillRect(0, 0, canvas.width, canvas.height);
    if (!state.image) {
      context.fillStyle = "#94a89c";
      context.font = "14px sans-serif";
      context.fillText("等待活动地图与图数据", 24, 32);
    } else {
      const transform = mapTransform();
      context.globalAlpha = 0.55;
      context.drawImage(
        state.image, transform.offsetX, transform.offsetY,
        transform.width * transform.scale, transform.height * transform.scale);
      context.globalAlpha = 1;
    }
    drawVisualOverlay(context);
    if (!state.graph) return;
    const clearance = clearanceRadius();
    el("wbGraphInfo").textContent =
      `图 r${state.graph.graph_revision} · ` +
      `${state.graph.nodes.length} 节点 / ${state.graph.edges.length} 边` +
      ` · 净空半径 ${clearance.toFixed(2)} m` +
      (state.active
        ? ` · 原点 (${Number(state.active.origin_x).toFixed(2)}, ` +
          `${Number(state.active.origin_y).toFixed(2)}) @ ` +
          `${Number(state.active.resolution).toFixed(3)} m/px`
        : "");
    const nodes = new Map(state.graph.nodes.map((node) => [node.id, node]));
    drawClearance(context);
    drawEdges(context, nodes);
    if (state.plan?.route?.points) {
      context.strokeStyle = "#f6c85f";
      context.lineWidth = 3;
      context.beginPath();
      state.plan.route.points.forEach((point, index) => {
        const position = worldToCanvas(point.x, point.y);
        if (index === 0) context.moveTo(position.x, position.y);
        else context.lineTo(position.x, position.y);
      });
      context.stroke();
    }
    drawConnectPreview(context, nodes);
    for (const node of state.graph.nodes) {
      const position = worldToCanvas(node.x, node.y);
      context.beginPath();
      context.arc(position.x, position.y, NODE_DRAW_RADIUS, 0, Math.PI * 2);
      context.fillStyle = node.enabled
        ? (node.kind === "station" ? "#5fb38a" : "#8bb8d8")
        : "#65736b";
      context.fill();
      if (state.selected?.type === "node" &&
          state.selected.node.id === node.id) {
        context.beginPath();
        context.arc(
          position.x, position.y, NODE_DRAW_RADIUS + 2, 0, Math.PI * 2);
        context.strokeStyle = "#f6c85f";
        context.lineWidth = 3;
        context.stroke();
      }
      if (state.tool === "connect" && state.connectFrom === node.id) {
        context.beginPath();
        context.arc(
          position.x, position.y, NODE_DRAW_RADIUS + 6, 0, Math.PI * 2);
        context.strokeStyle = "#f6c85f";
        context.lineWidth = 2.5;
        context.stroke();
        context.beginPath();
        context.arc(
          position.x, position.y, NODE_DRAW_RADIUS + 10, 0, Math.PI * 2);
        context.strokeStyle = "rgba(246, 200, 95, 0.45)";
        context.lineWidth = 2;
        context.stroke();
      }
      context.fillStyle = "#eef1ed";
      context.font = "12px sans-serif";
      context.fillText(node.label || node.id, position.x + 10, position.y - 8);
    }
  }

  async function loadGraph() {
    try {
      const payload = await api("/api/v1/graph");
      state.graph = payload.graph;
      state.map = payload.map;
      if (payload.limits) state.limits = payload.limits;
      clearanceCache.clear();
      clearSelection();
      clearPlan("图已重新加载：请重新预览路线。");
      fillNodeSelects();
      await loadMapImage();
      drawGraph();
    } catch (error) {
      if (error.status !== 409) setMessage(error.message, true);
    }
  }

  function fillNodeSelects() {
    const stations = (state.graph?.nodes || [])
      .filter((node) => node.kind === "station" && node.enabled);
    for (const id of ["wbStartNode", "wbGoalNode"]) {
      const select = el(id);
      select.replaceChildren();
      for (const node of stations) {
        const option = document.createElement("option");
        option.value = node.id;
        option.textContent = `${node.label || node.id} (${node.id})`;
        select.append(option);
      }
      if (stations.length > 1 && id === "wbGoalNode") select.selectedIndex = 1;
    }
  }

  function nearestNode(px, py, radius = 14) {
    if (!state.graph) return null;
    let best = null;
    let distance = radius;
    for (const node of state.graph.nodes) {
      const position = worldToCanvas(node.x, node.y);
      const current = Math.hypot(position.x - px, position.y - py);
      if (current < distance) {
        best = node;
        distance = current;
      }
    }
    return best;
  }

  const NODE_DRAW_RADIUS = 8;
  const EDGE_TRIM_PX = 12;
  const EDGE_PARALLEL_OFFSET = 6;
  const EDGE_HIT_PX = 9;
  const clearanceCache = new Map();

  function clearanceRadius() {
    return Number(state.limits.robot_radius)
      + Number(state.limits.clearance_margin);
  }

  function freePixelFloor() {
    const threshold = Number(state.active?.thresholds?.free ?? 0.25);
    return Math.ceil((1 - threshold) * 255);
  }

  // Mirrors map_data.circle_clear: an axis-aligned square of cells around the
  // node must be entirely free; unknown cells and map edges count as blocked.
  function clearanceBlocked(node) {
    if (!state.image || !state.active) return null;
    const key = `${Number(node.x).toFixed(3)},${Number(node.y).toFixed(3)}`;
    if (clearanceCache.has(key)) return clearanceCache.get(key);
    const resolution = Number(state.active.resolution);
    const cells = Math.max(0, Math.ceil(clearanceRadius() / resolution));
    const col = Math.floor(
      (Number(node.x) - state.active.origin_x) / resolution);
    const row = state.image.height - 1 - Math.floor(
      (Number(node.y) - state.active.origin_y) / resolution);
    const left = col - cells;
    const top = row - cells;
    const side = 2 * cells + 1;
    let blocked = false;
    if (left < 0 || top < 0
        || left + side > state.image.width
        || top + side > state.image.height) {
      blocked = true;
    } else {
      const data = state.image.getContext("2d")
        .getImageData(left, top, side, side).data;
      const minFree = freePixelFloor();
      for (let index = 0; index < side * side; index += 1) {
        if (data[index * 4] < minFree) {
          blocked = true;
          break;
        }
      }
    }
    clearanceCache.set(key, blocked);
    return blocked;
  }

  function drawClearance(context) {
    if (!state.graph || !state.image || !state.active) return;
    const transform = mapTransform();
    const resolution = Number(state.active.resolution);
    // The backend checks ceil(radius / resolution) cells in every direction,
    // so draw that exact square (slightly larger than the nominal radius).
    const cells = Math.max(0, Math.ceil(clearanceRadius() / resolution));
    const half = (cells + 0.5) * transform.scale;
    if (!(half > 0)) return;
    for (const node of state.graph.nodes) {
      const position = worldToCanvas(node.x, node.y);
      const selected = state.selected?.type === "node"
        && state.selected.node.id === node.id;
      const blocked = node.enabled ? clearanceBlocked(node) : null;
      context.save();
      if (selected || blocked === true) {
        context.fillStyle = blocked
          ? "rgba(214, 86, 74, 0.20)" : "rgba(95, 179, 138, 0.14)";
        context.fillRect(
          position.x - half, position.y - half, half * 2, half * 2);
      }
      context.setLineDash([4, 3]);
      context.lineWidth = selected ? 2 : 1;
      context.strokeStyle = blocked ? "#d6564a"
        : (node.enabled ? "#5fb38a" : "#65736b");
      context.strokeRect(
        position.x - half, position.y - half, half * 2, half * 2);
      context.beginPath();
      context.arc(position.x, position.y, half, 0, Math.PI * 2);
      context.setLineDash([2, 4]);
      context.strokeStyle = blocked ? "rgba(214, 86, 74, 0.85)"
        : "rgba(95, 179, 138, 0.65)";
      context.stroke();
      context.restore();
    }
  }

  function edgeCanvasGeometry(edge, nodes) {
    const from = nodes.get(edge.from_node);
    const to = nodes.get(edge.to_node);
    if (!from || !to) return null;
    const a = worldToCanvas(from.x, from.y);
    const b = worldToCanvas(to.x, to.y);
    const reciprocal = state.graph.edges.some((other) =>
      other.id !== edge.id
      && other.from_node === edge.to_node
      && other.to_node === edge.from_node);
    const seg = window.S100Geometry
      ? window.S100Geometry.offsetSegment(
        a.x, a.y, b.x, b.y, reciprocal ? EDGE_PARALLEL_OFFSET : 0)
      : { ax: a.x, ay: a.y, bx: b.x, by: b.y };
    const dx = seg.bx - seg.ax;
    const dy = seg.by - seg.ay;
    const length = Math.hypot(dx, dy);
    if (!length) return null;
    const ux = dx / length;
    const uy = dy / length;
    const trim = Math.min(EDGE_TRIM_PX, length / 2);
    return {
      ax: seg.ax + ux * trim,
      ay: seg.ay + uy * trim,
      bx: seg.bx - ux * trim,
      by: seg.by - uy * trim,
      ux,
      uy,
      reciprocal,
    };
  }

  function drawEdges(context, nodes) {
    for (const edge of state.graph.edges) {
      const seg = edgeCanvasGeometry(edge, nodes);
      if (!seg) continue;
      const selected = state.selected?.type === "edge"
        && state.selected.edge.id === edge.id;
      const touchingNode = state.selected?.type === "node"
        ? state.selected.node.id
        : (state.tool === "connect" ? state.connectFrom : null);
      const touching = Boolean(touchingNode)
        && (edge.from_node === touchingNode || edge.to_node === touchingNode);
      const color = selected ? "#f6c85f"
        : (!edge.enabled ? "#53635a" : (touching ? "#a8e3c4" : "#d9e8df"));
      context.strokeStyle = color;
      context.lineWidth = selected ? 4 : (touching ? 2.5 : 2);
      if (!edge.enabled) context.setLineDash([5, 4]);
      context.beginPath();
      context.moveTo(seg.ax, seg.ay);
      context.lineTo(seg.bx, seg.by);
      context.stroke();
      context.setLineDash([]);
      const angle = Math.atan2(seg.uy, seg.ux);
      const size = selected ? 12 : 9;
      context.beginPath();
      context.moveTo(seg.bx, seg.by);
      context.lineTo(seg.bx - size * Math.cos(angle - 0.42),
        seg.by - size * Math.sin(angle - 0.42));
      context.lineTo(seg.bx - size * Math.cos(angle + 0.42),
        seg.by - size * Math.sin(angle + 0.42));
      context.closePath();
      context.fillStyle = color;
      context.fill();
    }
  }

  function drawConnectPreview(context, nodes) {
    if (state.tool !== "connect" || !state.connectFrom) return;
    const from = nodes.get(state.connectFrom);
    if (!from) return;
    const a = worldToCanvas(from.x, from.y);
    let target = null;
    if (state.connectHover) {
      const hovered = nodes.get(state.connectHover);
      if (hovered && hovered.id !== from.id) {
        target = worldToCanvas(hovered.x, hovered.y);
      }
    }
    if (!target && state.connectPoint) {
      target = { x: state.connectPoint.px, y: state.connectPoint.py };
    }
    if (!target) return;
    const dx = target.x - a.x;
    const dy = target.y - a.y;
    const length = Math.hypot(dx, dy);
    if (length < 4) return;
    const ux = dx / length;
    const uy = dy / length;
    const trim = Math.min(NODE_DRAW_RADIUS + 3, length / 2);
    const ax = a.x + ux * trim;
    const ay = a.y + uy * trim;
    const bx = target.x - ux * trim;
    const by = target.y - uy * trim;
    const previews = [{ ax, ay, bx, by, reverse: false }];
    if (state.connectBidirectional) {
      previews.push({ ax: bx, ay: by, bx: ax, by: ay, reverse: true });
    }
    for (const preview of previews) {
      const seg = window.S100Geometry
        ? window.S100Geometry.offsetSegment(
          preview.ax, preview.ay, preview.bx, preview.by,
          EDGE_PARALLEL_OFFSET * 0.7)
        : preview;
      context.save();
      context.setLineDash([6, 5]);
      context.lineWidth = 2;
      context.strokeStyle = state.connectBidirectional
        ? (preview.reverse ? "rgba(143, 217, 182, 0.75)" : "#f6c85f")
        : "#f6c85f";
      context.beginPath();
      context.moveTo(seg.ax, seg.ay);
      context.lineTo(seg.bx, seg.by);
      context.stroke();
      context.setLineDash([]);
      const angle = Math.atan2(seg.by - seg.ay, seg.bx - seg.ax);
      const size = 10;
      context.beginPath();
      context.moveTo(seg.bx, seg.by);
      context.lineTo(seg.bx - size * Math.cos(angle - 0.42),
        seg.by - size * Math.sin(angle - 0.42));
      context.lineTo(seg.bx - size * Math.cos(angle + 0.42),
        seg.by - size * Math.sin(angle + 0.42));
      context.closePath();
      context.fillStyle = context.strokeStyle;
      context.fill();
      context.restore();
    }
    if (state.connectHover && state.connectHover !== state.connectFrom) {
      const hovered = nodes.get(state.connectHover);
      if (hovered) {
        const position = worldToCanvas(hovered.x, hovered.y);
        context.save();
        context.beginPath();
        context.arc(position.x, position.y,
          NODE_DRAW_RADIUS + 6, 0, Math.PI * 2);
        context.setLineDash([3, 3]);
        context.lineWidth = 2;
        context.strokeStyle = "#8fd9b6";
        context.stroke();
        context.restore();
      }
    }
  }

  function nearestEdge(px, py) {
    if (!state.graph || !window.S100Geometry) return null;
    const nodes = new Map(state.graph.nodes.map((node) => [node.id, node]));
    let best = null;
    let distance = EDGE_HIT_PX;
    for (const edge of state.graph.edges) {
      const seg = edgeCanvasGeometry(edge, nodes);
      if (!seg) continue;
      const current = window.S100Geometry.pointSegmentDistance(
        px, py, seg.ax, seg.ay, seg.bx, seg.by);
      if (current < distance) {
        best = edge;
        distance = current;
      }
    }
    return best;
  }

  function clearPlan(message) {
    if (!state.plan) return;
    state.plan = null;
    el("wbPlan").textContent =
      message || "图已修改：请重新预览路线。";
  }

  function clearSelection() {
    state.selected = null;
    resetConnectState();
    const title = el("wbInspectorTitle");
    if (title) title.textContent = "节点属性";
    el("wbNodeForm").hidden = true;
    el("wbEdgeForm").hidden = true;
    el("wbNodeHint").textContent = "选择一个节点或边";
    el("wbNodeClearance").textContent = "";
    el("wbNodeClearance").classList.remove("error");
  }

  function selectEdge(edge) {
    state.selected = { type: "edge", edge };
    const nodes = new Map(state.graph.nodes.map((node) => [node.id, node]));
    const from = nodes.get(edge.from_node);
    const to = nodes.get(edge.to_node);
    const length = from && to
      ? Math.hypot(to.x - from.x, to.y - from.y) : 0;
    const reverse = reverseEdgeOf(edge);
    el("wbInspectorTitle").textContent = "边属性";
    el("wbNodeHint").textContent = `${edge.from_node} → ${edge.to_node}`
      + ` · ${length.toFixed(2)} m`
      + (edge.enabled ? "" : " · 已停用")
      + ` · ${reverse ? "双向 ⇄" : "单向 →"}`;
    el("wbNodeClearance").textContent = "";
    el("wbNodeClearance").classList.remove("error");
    el("wbNodeForm").hidden = true;
    el("wbEdgeForm").hidden = false;
    el("wbEdgeHint").textContent = !edge.enabled
      ? "这条边已停用，规划时不会使用。"
      : (reverse
        ? `双向边：${edge.from_node} → ${edge.to_node} 与 `
          + `${edge.to_node} → ${edge.from_node} 都存在；`
          + "删除其中一条即可改为单向。"
        : `单向边：车只会从 ${edge.from_node} 直线驶向 ${edge.to_node}；`
          + `点「补反向边」一次建立 ${edge.to_node} → ${edge.from_node}。`);
    el("wbEdgeAddReverse").hidden = Boolean(reverse);
    el("wbEdgeDeleteReverse").hidden = !reverse;
    drawGraph();
  }

  const graphCanvas = el("wbGraphCanvas");

  function canvasPoint(event) {
    const rect = graphCanvas.getBoundingClientRect();
    return {
      px: (event.clientX - rect.left) * graphCanvas.width / rect.width,
      py: (event.clientY - rect.top) * graphCanvas.height / rect.height,
    };
  }

  // Synthetic pointer events (automated UI tests) have no active pointer id,
  // and some browsers throw on capture calls for them.
  function capturePointer(event) {
    try {
      graphCanvas.setPointerCapture(event.pointerId);
    } catch (error) {
      // ignore
    }
  }

  function releasePointer(event) {
    try {
      if (graphCanvas.hasPointerCapture?.(event.pointerId)) {
        graphCanvas.releasePointerCapture(event.pointerId);
      }
    } catch (error) {
      // ignore
    }
  }

  function updateCursor(event) {
    const { px, py } = canvasPoint(event);
    const world = canvasToWorld(px, py);
    el("wbCursor").textContent = world
      ? `x ${world.x.toFixed(2)} · y ${world.y.toFixed(2)} m` : "";
  }

  graphCanvas.addEventListener("pointerdown", (event) => {
    if (event.button !== 0 && event.button !== 1) return;
    if (event.button === 0 && state.visual.mode === "armed") {
      const { px, py } = canvasPoint(event);
      const world = canvasToWorld(px, py);
      if (!world) {
        setMessage("先激活地图", true);
        return;
      }
      state.visual.dragStart = { px, py, world };
      state.visual.dragEnd = { px, py, world };
      state.visual.mode = "dragging";
      capturePointer(event);
      updateAlignHint();
      return;
    }
    if (event.button === 0 && state.tool === "connect") {
      const { px, py } = canvasPoint(event);
      const node = nearestNode(px, py, 16);
      if (node) {
        connectDrag = {
          fromId: node.id,
          startPx: px,
          startPy: py,
          moved: false,
        };
        capturePointer(event);
        return;
      }
    }
    dragState = {
      x: event.clientX,
      y: event.clientY,
      panX: state.panX,
      panY: state.panY,
      moved: 0,
    };
    capturePointer(event);
  });

  graphCanvas.addEventListener("pointermove", (event) => {
    updateCursor(event);
    if (state.visual.mode === "dragging") {
      const { px, py } = canvasPoint(event);
      const world = canvasToWorld(px, py);
      if (world) {
        state.visual.dragEnd = { px, py, world };
        updateAlignHint();
        drawGraph();
      }
      return;
    }
    if (connectDrag) {
      const { px, py } = canvasPoint(event);
      if (!connectDrag.moved
          && Math.hypot(px - connectDrag.startPx,
            py - connectDrag.startPy) > 4) {
        connectDrag.moved = true;
        state.connectFrom = connectDrag.fromId;
        updateConnectHint();
        setMessage(`从 ${connectDrag.fromId} 拖到另一个节点建立连线`);
      }
      if (connectDrag.moved) {
        state.connectPoint = { px, py };
        const hovered = nearestNode(px, py, 16);
        state.connectHover = hovered ? hovered.id : null;
        requestGraphDraw();
        return;
      }
    }
    if (state.tool === "connect" && !(dragState && dragState.moved > 3)) {
      const { px, py } = canvasPoint(event);
      state.connectPoint = { px, py };
      const hovered = nearestNode(px, py, 16);
      state.connectHover = hovered ? hovered.id : null;
      if (state.connectFrom) requestGraphDraw();
    }
    if (!dragState) return;
    const rect = graphCanvas.getBoundingClientRect();
    const dx = (event.clientX - dragState.x) * graphCanvas.width / rect.width;
    const dy = (event.clientY - dragState.y) * graphCanvas.height / rect.height;
    dragState.moved = Math.max(dragState.moved, Math.hypot(dx, dy));
    if (dragState.moved > 3 && state.image) {
      state.panX = dragState.panX + dx;
      state.panY = dragState.panY + dy;
      graphCanvas.style.cursor = "grabbing";
      drawGraph();
    }
  });

  graphCanvas.addEventListener("pointerup", (event) => {
    if (connectDrag) {
      const { px, py } = canvasPoint(event);
      const target = nearestNode(px, py, 16);
      const drag = connectDrag;
      connectDrag = null;
      releasePointer(event);
      if (drag.moved) {
        suppressClick = true;
        if (target && target.id !== drag.fromId) {
          state.connectFrom = drag.fromId;
          createConnection(target);
        } else {
          finishConnect("拖拽未落在其他节点上，连线已取消");
        }
        return;
      }
    }
    if (state.visual.mode === "dragging") {
      const { px, py } = canvasPoint(event);
      const world = canvasToWorld(px, py);
      if (world) state.visual.dragEnd = { px, py, world };
      releasePointer(event);
      suppressClick = true;
      const start = state.visual.dragStart;
      const end = state.visual.dragEnd;
      if (!start || !end
          || Math.hypot(end.px - start.px, end.py - start.py) < 4) {
        state.visual.mode = "armed";
        state.visual.dragStart = null;
        state.visual.dragEnd = null;
        updateAlignHint();
        setMessage("拖动距离太短：请点住车并拖出车头方向", true);
        drawGraph();
        return;
      }
      const geo = geometry();
      const yaw = geo
        ? geo.yawFromDrag(start.world.x, start.world.y,
          end.world.x, end.world.y) : 0;
      showPoseConfirm(start.world.x, start.world.y, yaw);
      return;
    }
    if (dragState && dragState.moved > 3) suppressClick = true;
    dragState = null;
    graphCanvas.style.cursor = "";
    releasePointer(event);
  });

  graphCanvas.addEventListener("pointercancel", () => {
    dragState = null;
    if (connectDrag) {
      const moved = connectDrag.moved;
      connectDrag = null;
      if (moved && state.connectFrom) finishConnect("连线被系统取消");
    }
    if (state.visual.mode === "dragging") {
      state.visual.mode = "armed";
      state.visual.dragStart = null;
      state.visual.dragEnd = null;
      updateAlignHint();
      setMessage("拖拽被系统取消，请重新拖动", true);
      drawGraph();
    }
  });

  graphCanvas.addEventListener("pointerleave", () => {
    if (!dragState) el("wbCursor").textContent = "";
    if (state.tool === "connect" && !connectDrag) {
      state.connectHover = null;
      state.connectPoint = null;
      requestGraphDraw();
    }
  });

  graphCanvas.addEventListener("wheel", (event) => {
    if (!state.image) return;
    event.preventDefault();
    const { px, py } = canvasPoint(event);
    zoomAt(px, py, event.deltaY < 0 ? 1.15 : 1 / 1.15);
  }, { passive: false });

  el("wbZoomIn").addEventListener("click", () => {
    zoomAt(graphCanvas.width / 2, graphCanvas.height / 2, 1.25);
  });
  el("wbZoomOut").addEventListener("click", () => {
    zoomAt(graphCanvas.width / 2, graphCanvas.height / 2, 1 / 1.25);
  });
  el("wbZoomFit").addEventListener("click", resetZoom);

  el("wbAlignToggle").addEventListener("click", () => {
    setAlignEnabled(!state.visual.enabled);
  });
  el("wbStartLocalization").addEventListener(
    "click", startLocalizationFromTopology);
  el("wbCloudDensity").addEventListener("change", () => {
    state.visual.density =
      el("wbCloudDensity").value === "half" ? "half" : "full";
    drawGraph();
  });
  el("wbPoseMode").addEventListener("click", () => {
    if (state.visual.mode === "idle") enterPoseMode();
    else exitPoseMode("已退出设置初始位姿");
  });
  el("wbLocate").addEventListener("click", () => {
    if (!state.visual.enabled) {
      setMessage("先打开实时对齐", true);
      return;
    }
    if (centerOnRobot(true)) setMessage("视图已定位到车");
  });
  el("wbFollowRobot").addEventListener("change", () => {
    state.visual.follow = el("wbFollowRobot").checked;
    state.visual.followSeq = null;
    if (state.visual.follow) {
      if (!state.visual.enabled) setAlignEnabled(true);
      followRobot();
    }
  });
  el("wbPoseApply").addEventListener("click", sendInitialPose);
  el("wbPoseCancel").addEventListener("click", () => {
    exitPoseMode("已取消设置初始位姿");
  });
  document.addEventListener("keydown", (event) => {
    if (event.key !== "Escape") return;
    if (state.visual.mode !== "idle") {
      exitPoseMode("已取消设置初始位姿");
      return;
    }
    if (state.tool === "connect") {
      if (state.connectFrom) finishConnect("已结束连线");
      else {
        selectTool("select");
        setMessage("已退出连线工具");
      }
    }
  });

  graphCanvas.addEventListener("click", (event) => {
    if (suppressClick) {
      suppressClick = false;
      return;
    }
    if (state.visual.mode !== "idle") return;
    const rect = event.currentTarget.getBoundingClientRect();
    const px = (event.clientX - rect.left) * event.currentTarget.width / rect.width;
    const py = (event.clientY - rect.top) * event.currentTarget.height / rect.height;
    if (state.tool === "add") {
      const world = canvasToWorld(px, py);
      if (!world || !state.graph) {
        setMessage("先激活地图并加载图", true);
        return;
      }
      const node = {
        id: nextId("n"),
        kind: "station",
        label: "",
        x: Number(world.x.toFixed(2)),
        y: Number(world.y.toFixed(2)),
        approach_yaw: null,
        dock_mode: null,
        dock_distance: null,
        enabled: true,
      };
      state.graph.nodes.push(node);
      clearPlan();
      selectNode(node);
      drawGraph();
      return;
    }
    if (state.tool === "connect") {
      const node = nearestNode(px, py, 16);
      if (!node) {
        if (state.connectFrom) finishConnect("已在空白处结束连线");
        else setMessage("连线：先点一个节点作为起点", true);
        return;
      }
      if (!state.connectFrom) {
        state.connectFrom = node.id;
        state.connectHover = null;
        state.connectPoint = { px, py };
        selectNode(node);
        updateConnectHint();
        setMessage(
          `连线起点 ${node.id}：点终点建立 ${node.id} → ?；Esc 取消`,
        );
        return;
      }
      if (state.connectFrom === node.id) {
        finishConnect(`已结束连线（起点 ${node.id}）`);
        return;
      }
      createConnection(node);
      return;
    }
    const node = nearestNode(px, py);
    if (node) {
      selectNode(node);
      return;
    }
    const edge = nearestEdge(px, py);
    if (edge) {
      selectEdge(edge);
      return;
    }
    clearSelection();
    drawGraph();
  });

  graphCanvas.addEventListener("contextmenu", (event) => {
    if (state.tool === "connect" && state.connectFrom) {
      event.preventDefault();
      finishConnect("已取消连线");
    }
  });

  function selectNode(node) {
    state.selected = { type: "node", node };
    el("wbInspectorTitle").textContent = "节点属性";
    el("wbEdgeForm").hidden = true;
    el("wbNodeForm").hidden = false;
    el("wbNodeHint").textContent = `节点 ${node.id}`;
    el("wbNodeId").value = node.id;
    el("wbNodeLabel").value = node.label || "";
    el("wbNodeKind").value = node.kind;
    el("wbNodeX").value = node.x;
    el("wbNodeY").value = node.y;
    el("wbNodeYaw").value =
      node.approach_yaw === null || node.approach_yaw === undefined
        ? "" : node.approach_yaw;
    el("wbNodeDock").value = node.dock_mode || "";
    el("wbNodeDockDistance").value =
      node.dock_distance === null || node.dock_distance === undefined
        ? "" : node.dock_distance;
    el("wbNodeEnabled").checked = Boolean(node.enabled);
    const radius = clearanceRadius();
    const resolution = Number(state.active?.resolution || 0.05);
    const cells = Math.max(0, Math.ceil(radius / resolution));
    const span = (2 * cells + 1) * resolution;
    const blocked = clearanceBlocked(node);
    el("wbNodeClearance").textContent =
      `旋转净空 ${radius.toFixed(2)} m（${2 * cells + 1}×${2 * cells + 1} 格 `
      + `≈ ${span.toFixed(2)}×${span.toFixed(2)} m；车体 `
      + `${Number(state.limits.robot_radius).toFixed(2)} + 余量 `
      + `${Number(state.limits.clearance_margin).toFixed(2)}）`
      + (blocked === null ? "" : blocked ? " · 不足" : " · 充足");
    el("wbNodeClearance").classList.toggle("error", blocked === true);
    drawGraph();
  }

  el("wbNodeForm").addEventListener("submit", (event) => {
    event.preventDefault();
    if (state.selected?.type !== "node") return;
    const node = state.selected.node;
    const previousId = node.id;
    const nextId = el("wbNodeId").value.trim();
    node.id = nextId;
    if (previousId !== nextId) {
      for (const edge of state.graph.edges) {
        if (edge.from_node === previousId) edge.from_node = nextId;
        if (edge.to_node === previousId) edge.to_node = nextId;
      }
      if (state.connectFrom === previousId) state.connectFrom = nextId;
    }
    node.label = el("wbNodeLabel").value.trim();
    node.kind = el("wbNodeKind").value;
    node.x = Number(el("wbNodeX").value);
    node.y = Number(el("wbNodeY").value);
    const yaw = el("wbNodeYaw").value;
    node.approach_yaw = yaw === "" ? null : Number(yaw);
    node.dock_mode = el("wbNodeDock").value || null;
    const distance = el("wbNodeDockDistance").value;
    node.dock_distance = distance === "" ? null : Number(distance);
    node.enabled = el("wbNodeEnabled").checked;
    clearanceCache.clear();
    clearPlan();
    fillNodeSelects();
    selectNode(node);
    updateConnectHint();
  });

  el("wbNodeDelete").addEventListener("click", () => {
    if (state.selected?.type !== "node") return;
    const id = state.selected.node.id;
    state.graph.nodes = state.graph.nodes.filter((node) => node.id !== id);
    state.graph.edges = state.graph.edges.filter((edge) =>
      edge.from_node !== id && edge.to_node !== id);
    clearanceCache.clear();
    clearSelection();
    clearPlan("节点已删除：请重新预览路线。");
    fillNodeSelects();
    drawGraph();
  });

  el("wbEdgeDelete").addEventListener("click", () => {
    if (state.selected?.type !== "edge") return;
    const id = state.selected.edge.id;
    state.graph.edges = state.graph.edges.filter((edge) => edge.id !== id);
    clearSelection();
    clearPlan("边已删除：请重新预览路线。");
    drawGraph();
  });

  el("wbEdgeAddReverse").addEventListener("click", () => {
    if (state.selected?.type !== "edge" || !state.graph) return;
    const edge = state.selected.edge;
    if (reverseEdgeOf(edge)) {
      setMessage(`${edge.from_node} ⇄ ${edge.to_node} 已经是双向`, true);
      return;
    }
    addEdge(edge.to_node, edge.from_node);
    clearPlan("已补反向边：请重新预览路线。");
    selectEdge(edge);
    setMessage(
      `已补反向边 ${edge.to_node} → ${edge.from_node}，现为双向`,
    );
  });

  el("wbEdgeDeleteReverse").addEventListener("click", () => {
    if (state.selected?.type !== "edge" || !state.graph) return;
    const edge = state.selected.edge;
    const reverse = reverseEdgeOf(edge);
    if (!reverse) return;
    state.graph.edges = state.graph.edges.filter(
      (item) => item.id !== reverse.id);
    clearPlan("已删除反向边：请重新预览路线。");
    selectEdge(edge);
    setMessage(
      `已删除反向边 ${edge.to_node} → ${edge.from_node}，现为单向`,
    );
  });

  el("wbConnectBidirectional").addEventListener("change", () => {
    state.connectBidirectional = el("wbConnectBidirectional").checked;
    updateConnectHint();
    if (state.tool === "connect") {
      setMessage(state.connectBidirectional
        ? "双向模式：点起点再点终点，一次建立两条相反方向的边"
        : "单向模式：一次建一条；建立后起点自动接到终点，可继续连");
    }
    drawGraph();
  });

  document.querySelectorAll("[data-wb-tool]").forEach((button) => {
    button.addEventListener("click", () => {
      if (state.visual.mode !== "idle") exitPoseMode();
      selectTool(button.dataset.wbTool);
    });
  });

  let newGraphArmedUntil = 0;

  function resetCanvasGraph() {
    if (!state.graph) return;
    state.graph.nodes = [];
    state.graph.edges = [];
    state.counter = 1;
    clearanceCache.clear();
    clearSelection();
    clearPlan("画布已清空：保存图后生成新的 revision。");
    fillNodeSelects();
    drawGraph();
    setMessage(
      "画布已清空；保存图后才会写入新 revision（仍绑定当前地图）。");
  }

  el("wbGraphNew").addEventListener("click", () => {
    const button = el("wbGraphNew");
    const now = Date.now();
    if (now > newGraphArmedUntil) {
      newGraphArmedUntil = now + 4000;
      button.textContent = "再点一次清空";
      setMessage(
        "再点一次确认清空画布；未保存前可用「重新加载」恢复。");
      setTimeout(() => {
        button.textContent = "新建空图";
      }, 4000);
      return;
    }
    newGraphArmedUntil = 0;
    button.textContent = "新建空图";
    resetCanvasGraph();
  });

  el("wbGraphSave").addEventListener("click", async () => {
    if (!state.graph) return;
    try {
      const saved = await api("/api/v1/graph", {
        method: "PUT",
        body: {
          base_graph_revision: state.graph.graph_revision,
          graph: {
            ...state.graph,
            graph_revision: state.graph.graph_revision,
          },
        },
      });
      state.graph = saved.graph;
      setMessage(`图已保存为 revision ${saved.graph.graph_revision}`);
      await loadGraph();
    } catch (error) {
      setMessage(error.message, true);
    }
  });
  el("wbGraphReload").addEventListener("click", loadGraph);
  el("wbImportLegacy").addEventListener("click", async () => {
    try {
      await api("/api/v1/legacy/stations/import", {
        method: "POST", body: {},
      });
      setMessage("旧站点已导入为无向边的站点节点，请人工确认并连接");
      await loadGraph();
    } catch (error) {
      setMessage(error.message, true);
    }
  });

  async function startProfile(name) {
    try {
      await api(`/api/v1/profiles/${name}/start`, { method: "POST", body: {} });
      setMessage(`已请求启动 ${name} profile`);
      await refreshProfiles();
    } catch (error) {
      setMessage(error.message, true);
    }
  }

  async function stopProfile() {
    try {
      await api("/api/v1/profiles/active/stop", { method: "POST", body: {} });
      setMessage("已请求停止 profile");
      await refreshProfiles();
    } catch (error) {
      setMessage(error.message, true);
    }
  }

  const PROFILE_LABELS = {
    mapping: "建图",
    localization: "定位",
    topology: "拓扑任务",
    legacy_nav: "旧 Nav2",
  };

  async function refreshProfiles() {
    try {
      const payload = await api("/api/v1/profiles");
      const list = el("wbProfiles");
      if (!list) return;
      const signature = payload.profiles
        .map((profile) => `${profile.name}:${profile.active}:${profile.ready}`)
        .join("|");
      if (list.dataset.signature === signature) {
        updateMappingPanel();
        return;
      }
      list.dataset.signature = signature;
      list.replaceChildren();
      for (const profile of payload.profiles) {
        const isAdmin = window.S100_AUTH?.role === "admin";
        const row = document.createElement("div");
        row.className = "profile-row";
        const name = document.createElement("strong");
        name.textContent = PROFILE_LABELS[profile.name] || profile.name;
        name.title = profile.name;
        const status = document.createElement("span");
        status.textContent = profile.ready ? "ready"
          : (profile.active ? "starting" : "stopped");
        const start = document.createElement("button");
        start.className = "compact-button";
        start.type = "button";
        start.textContent = "启动";
        start.disabled = profile.active || !isAdmin;
        start.addEventListener("click", () => startProfile(profile.name));
        const stop = document.createElement("button");
        stop.className = "compact-button";
        stop.type = "button";
        stop.textContent = "停止";
        stop.disabled = !profile.active || !isAdmin;
        stop.addEventListener("click", stopProfile);
        row.append(name, status, start, stop);
        list.append(row);
      }
      if (!payload.profiles.length) {
        const empty = document.createElement("p");
        empty.className = "hint";
        empty.textContent = "profile 状态不可用";
        list.append(empty);
      }
      updateMappingPanel();
    } catch (error) {
      setMessage(error.message, true);
    }
  }

  el("wbStartRobot").addEventListener("click", startRobotModules);
  el("wbStartMapping").addEventListener("click", startMapping);
  el("wbStopMapping").addEventListener("click", stopMapping);

  el("wbSaveMapForm").addEventListener("submit", async (event) => {
    event.preventDefault();
    const name = el("wbSaveMapName").value.trim();
    if (!name) {
      setMessage("先填一个地图名称", true);
      return;
    }
    try {
      await api("/api/v1/mapping/save", {
        method: "POST",
        body: { name },
      });
      state.mapping.saveStartedAt = Date.now();
      el("wbSaveState").textContent = `正在保存 ${name}…`;
      setMessage("已请求保存：等 map_saver 写完会出现在「地图版本」里");
    } catch (error) {
      setMessage(error.message, true);
    }
  });

  el("wbUploadForm").addEventListener("submit", async (event) => {
    event.preventDefault();
    const form = new FormData();
    form.append("name", el("wbUploadName").value.trim());
    const yamlFile = el("wbUploadYaml").files[0];
    const pgmFile = el("wbUploadPgm").files[0];
    if (!yamlFile || !pgmFile) return;
    form.append("yaml", yamlFile);
    form.append("pgm", pgmFile);
    try {
      await api("/api/v1/maps", { method: "POST", body: form });
      setMessage("地图已导入为 candidate；请激活并重新定位");
      await refreshMaps();
    } catch (error) {
      setMessage(error.message, true);
    }
  });

  el("wbPlanRoute").addEventListener("click", async () => {
    try {
      const result = await api("/api/v1/routes/plan", {
        method: "POST",
        body: {
          start_node: el("wbStartNode").value,
          goal_node: el("wbGoalNode").value,
        },
      });
      state.plan = result;
      el("wbPlan").textContent = JSON.stringify({
        safe: result.safe,
        errors: result.errors,
        total_length: result.route.total_length,
        nodes: result.route.node_ids,
      }, null, 2);
      setTab("topology");
      drawGraph();
    } catch (error) {
      el("wbPlan").textContent = error.message;
      setMessage(error.message, true);
    }
  });

  el("wbImuCalibrate").addEventListener("click", async () => {
    if (!window.confirm("确认车体已完全静止、周围无人？校准期间请勿触碰车辆。")) {
      return;
    }
    try {
      const requestId = (globalThis.crypto?.randomUUID?.()
        || `cal-${Date.now()}`);
      await api("/api/v1/imu/calibration", {
        method: "POST",
        body: { stationary_confirmed: true, request_id: requestId },
      });
      setMessage("已提交校准：保持车辆静止，预热结束后自动采集");
      await refreshReadiness();
    } catch (error) {
      setMessage(error.message, true);
    }
  });

  el("wbImuCancel").addEventListener("click", async () => {
    try {
      await api("/api/v1/imu/calibration/cancel", { method: "POST", body: {} });
      setMessage("已请求取消校准");
      await refreshReadiness();
    } catch (error) {
      setMessage(error.message, true);
    }
  });

  el("wbResidualAllow").addEventListener("click", async () => {
    if (!window.confirm("仅在车辆确认静止、没有任务时允许残差收敛，继续？")) {
      return;
    }
    try {
      await api("/api/v1/imu/residual/allow", { method: "POST", body: {} });
      setMessage("已允许残差收敛（有时限，任务开始自动撤销）");
      await refreshReadiness();
    } catch (error) {
      setMessage(error.message, true);
    }
  });

  el("wbResidualRevoke").addEventListener("click", async () => {
    try {
      await api("/api/v1/imu/residual/revoke", { method: "POST", body: {} });
      setMessage("已撤销残差学习授权");
      await refreshReadiness();
    } catch (error) {
      setMessage(error.message, true);
    }
  });

  el("wbCreateMission").addEventListener("click", async () => {    try {
      const kind = el("wbMissionKind")?.value || "NAV_ONLY";
      const requestId = (globalThis.crypto?.randomUUID?.()
        || `req-${Date.now()}-${Math.random().toString(16).slice(2)}`);
      const result = await api("/api/v1/missions", {
        method: "POST",
        body: {
          start_node: el("wbStartNode").value,
          goal_node: el("wbGoalNode").value,
          kind,
          request_id: requestId,
        },
      });
      setMessage(`任务已接受: ${result.mission.id}（${kind}）`);
      await refreshMissions();
      await refreshReadiness();
    } catch (error) {
      setMessage(error.message, true);
      await refreshReadiness();
    }
  });

  el("wbCancelMission").addEventListener("click", async () => {
    if (!state.status?.mission_id) {
      setMessage("当前没有运行中的任务", true);
      return;
    }
    try {
      await api(`/api/v1/missions/${state.status.mission_id}/cancel`, {
        method: "POST",
        body: {},
      });
      setMessage("已请求取消任务");
      await refreshMissions();
    } catch (error) {
      setMessage(error.message, true);
    }
  });

  el("wbPoseForm").addEventListener("submit", async (event) => {
    event.preventDefault();
    if (!state.active) {
      setMessage("没有活动地图", true);
      return;
    }
    try {
      await api("/api/v1/localization/initial-pose", {
        method: "POST",
        body: {
          map_id: state.active.id,
          map_revision: state.active.revision,
          x: Number(el("wbPoseX").value),
          y: Number(el("wbPoseY").value),
          yaw: Number(el("wbPoseYaw").value),
          confirm: true,
        },
      });
      setMessage("初始位姿已发送，等待新的 AMCL 位姿");
    } catch (error) {
      setMessage(error.message, true);
    }
  });

  async function refreshMissions() {
    try {
      const payload = await api("/api/v1/missions?limit=20");
      const list = el("wbMissionList");
      list.replaceChildren();
      for (const mission of payload.missions) {
        const row = document.createElement("article");
        row.className = "mission-item";
        const title = document.createElement("strong");
        title.textContent = `${mission.id} · ${mission.start_node} → ${mission.goal_node}`;
        const detail = document.createElement("span");
        const stage = mission.phase ? ` · ${mission.phase}` : "";
        detail.textContent = `${mission.state}${stage} · ${mission.kind || "历史记录"} · graph r${mission.graph_revision}`;
        row.append(title, detail);
        if (mission.reason_code || mission.reason_message) {
          const reason = document.createElement("span");
          reason.className = "mission-reason";
          reason.textContent = mission.reason_message
            ? `${mission.reason_code || "FAILED"}：${mission.reason_message}`
            : mission.reason_code;
          row.append(reason);
        }
        const cancel = document.createElement("button");
        cancel.className = "compact-button";
        cancel.type = "button";
        cancel.textContent = "取消";
        cancel.disabled = ["SUCCEEDED", "CANCELED", "FAILED"].includes(mission.state);
        cancel.addEventListener("click", async () => {
          try {
            await api(`/api/v1/missions/${mission.id}/cancel`, {
              method: "POST", body: {},
            });
            await refreshMissions();
          } catch (error) {
            setMessage(error.message, true);
          }
        });
        row.append(cancel);
        list.append(row);
      }
      updateMissionGate();
    } catch (error) {
      if (error.status !== 503) setMessage(error.message, true);
    }
  }

  function formatBytes(value) {
    if (!Number.isFinite(value)) return "--";
    const units = ["B", "KB", "MB", "GB"];
    let size = value;
    let unit = 0;
    while (size >= 1024 && unit < units.length - 1) {
      size /= 1024;
      unit += 1;
    }
    return `${size.toFixed(unit ? 1 : 0)} ${units[unit]}`;
  }

  function formatDuration(seconds) {
    if (!Number.isFinite(seconds)) return "--";
    const hours = Math.floor(seconds / 3600);
    const minutes = Math.floor((seconds % 3600) / 60);
    return `${hours} h ${minutes} min`;
  }

  async function refreshDiagnostics() {
    try {
      const [events, diagnostics] = await Promise.all([
        api("/api/v1/events?limit=50"),
        api("/api/v1/diagnostics"),
      ]);
      const resources = diagnostics.resources || {};
      const status = diagnostics.status || {};
      const memory = resources.memory || {};
      const disk = resources.data_disk || {};
      const load = resources.load || {};
      const mode = diagnostics.mode || {};
      const profiles = diagnostics.profiles?.profiles || [];
      const lines = [
        `板卡时间    ${new Date().toLocaleString("zh-CN")}`,
        `运行时长    ${formatDuration(resources.uptime_seconds)}`,
        `CPU / 负载  ${resources.cpu_count ?? "--"} 核 · ` +
          `${load["1m"] ?? "--"} / ${load["5m"] ?? "--"} / ${load["15m"] ?? "--"}`,
        `内存        ${memory.used_percent ?? "--"}% 已用 · ` +
          `可用 ${formatBytes(memory.MemAvailable)} / ${formatBytes(memory.MemTotal)}`,
        `数据盘      ${disk.used_percent ?? "--"}% 已用 · ` +
          `剩余 ${formatBytes(disk.free)} / ${formatBytes(disk.total)}`,
        `模式        ${mode.mode ?? status.mode ?? "--"}` +
          `${mode.profile ? ` · ${mode.profile}` : ""}`,
        `控制权      ${diagnostics.control?.owner || "空闲"}`,
        `活动地图    ${status.active_map_id
          ? `${status.active_map_id} r${status.active_map_revision}`
          : "无"}`,
        `定位门控    ${status.pose_required
          ? (status.pose_confirmed ? "已确认" : "待初始定位")
          : "未要求"}`,
        `/cmd_vel    ${status.cmd_vel_publishers ?? "--"} 个 publisher`,
      ];
      if (profiles.length) {
        lines.push("profile");
        for (const profile of profiles) {
          const state = profile.ready ? "ready"
            : (profile.active ? "starting" : "stopped");
          lines.push(`  ${String(profile.name).padEnd(12)} ${state}`);
        }
      }
      el("wbResources").textContent = lines.join("\n");
      const list = el("wbEvents");
      list.replaceChildren();
      for (const event of events.events || []) {
        const row = document.createElement("article");
        row.className = "event-item";
        const time = document.createElement("time");
        time.textContent = new Date(event.ts * 1000).toLocaleString("zh-CN");
        const text = document.createElement("span");
        text.textContent = `${event.kind} · ${event.actor}`;
        row.append(time, text);
        list.append(row);
      }
    } catch (error) {
      setMessage(error.message, true);
    }
  }

  el("wbRefreshDiagnostics").addEventListener("click", refreshDiagnostics);
  el("wbLogout").addEventListener("click", async () => {
    try {
      await api("/api/v1/auth/logout", { method: "POST", body: {} });
    } finally {
      window.location.reload();
    }
  });

  function refreshAll() {
    if (document.visibilityState !== "visible") return;
    refreshMaps();
    refreshProfiles();
    refreshMissions();
    refreshReadiness();
    updateMappingPanel();
    if (state.tab === "diagnostics") refreshDiagnostics();
  }

  async function refreshReadiness() {
    const badge = el("wbReadinessBadge");
    const list = el("wbReadinessBlockers");
    if (!badge || !list) return;
    const kind = el("wbMissionKind")?.value || "NAV_ONLY";
    try {
      const payload = await api(
        `/api/v1/motion/readiness?kind=${encodeURIComponent(kind)}`);
      badge.dataset.ready = payload.can_start ? "ready" : "blocked";
      badge.textContent = payload.can_start
        ? `可以启动（${payload.motion_state || "IDLE"}）`
        : `暂不能启动：${payload.blockers.length} 项未满足`;
      list.replaceChildren();
      for (const blocker of payload.blockers) {
        const item = document.createElement("li");
        item.textContent = `${blocker.code} · ${blocker.message}`;
        if (!blocker.retryable_without_operator) {
          item.className = "needs-operator";
        }
        list.append(item);
      }
    } catch (error) {
      badge.dataset.ready = "unknown";
      badge.textContent = "准备状态未知";
      list.replaceChildren();
      const item = document.createElement("li");
      item.textContent = error.message;
      list.append(item);
    }
  }

  refreshAll();
  updateAlignControls();
  setTab("mapping");
  syncMapSocket();
  el("wbMissionKind")?.addEventListener("change", refreshReadiness);
  setInterval(refreshAll, 6000);
  if (window.S100_AUTH?.loaded) {
    el("wbRole").textContent = window.S100_AUTH.role || "viewer";
  }
  updateMappingPanel();
})();
