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
      <button data-wb-tab="diagnostics" type="button">诊断</button>
    </nav>
    <p id="wbMessage" class="workbench-message" role="status"></p>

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
        <button class="compact-button" data-wb-tool="add" type="button" title="按住 Alt 临时禁用吸附">添加节点</button>
        <button class="compact-button" data-wb-tool="box" type="button" title="拖动框选普通节点">框选</button>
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
      <div id="wbBoxTools" class="button-row" hidden>
        <span id="wbBoxCount" role="status"></span>
        <label>基准 <select id="wbBoxAnchor"></select></label>
        <button class="compact-button" id="wbBoxX" type="button">同 X（竖排）</button>
        <button class="compact-button" id="wbBoxY" type="button">同 Y（横排）</button>
        <button class="compact-button primary" id="wbBoxApply" type="button">应用对齐</button>
        <button class="compact-button" id="wbBoxCancel" type="button">取消预览</button>
        <button class="compact-button" id="wbBoxUndo" type="button" title="撤销上次对齐" aria-label="撤销上次对齐">↶</button>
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
            <span id="wbPairInfo" class="hint"></span>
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
              <select id="wbNodeKind"><option value="normal">普通节点</option><option value="dock">码头</option></select>
            </label>
            <label>X<input id="wbNodeX" type="number" step="any" required></label>
            <label>Y<input id="wbNodeY" type="number" step="any" required></label>
            <label>终点朝向 yaw<input id="wbNodeYaw" type="number" step="any"></label>
            <div id="wbDockFields" class="dock-fields" hidden>
              <label>站台 PLC IP
                <input id="wbDockPlcIp" type="text" autocomplete="off"
                       placeholder="输入站台 IPv4 地址">
              </label>
              <div class="button-row">
                <button class="compact-button" id="wbDockPlcBind" type="button">保存 PLC 绑定</button>
              </div>
              <p id="wbDockPlcStatus" class="hint"></p>
              <p class="hint">停靠策略 · 精停 V2 直线进站</p>
              <p id="wbDockBinding" class="hint">尚未绑定精停配置</p>
              <p id="wbDockReadiness" class="hint dock-readiness">交接朝向与返航准备尚未核对</p>
              <div class="button-row">
                <button class="compact-button" id="wbDockBind" type="button">绑定当前已保存精停配置</button>
              </div>
              <label>交接朝向 yaw<input id="wbDockHandover" type="number" step="any" placeholder="未示教"></label>
              <div class="button-row">
                <button class="compact-button" id="wbDockTeachYaw" type="button">以当前位姿记录</button>
              </div>
              <label>等标签窗口 s<input id="wbDockWait" type="number" step="0.5" min="1" max="120"></label>
              <p class="hint">沿交接轴线直线倒车，使用后方雷达保护。倒车速度取自绑定的 V2 精停参数。</p>
              <label>最高角速度 rad/s<input id="wbDockReturnAngular" type="number" step="0.01" min="0.02" max="0.3"></label>
              <label>最大倒车距离 m<input id="wbDockReturnDistance" type="number" step="0.05" min="0.05" max="10"></label>
              <label>到位容差 m<input id="wbDockReturnTolerance" type="number" step="0.01" min="0.01" max="0.3"></label>
              <label>返航超时 s<input id="wbDockReturnTimeout" type="number" step="1" min="5" max="600"></label>
              <label>轨迹横向偏差上限 m<input id="wbDockReturnLateral" type="number" step="0.01" min="0.02" max="0.5"></label>
            </div>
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
        <span id="wbPoseAngles">
          <label>朝向 ° <input id="wbPoseDegrees" type="number" step="any" min="-180" max="180" required></label>
          <button class="compact-button" data-wb-angle="0" type="button">0°</button>
          <button class="compact-button" data-wb-angle="90" type="button">90°</button>
          <button class="compact-button" data-wb-angle="-90" type="button">−90°</button>
          <button class="compact-button" data-wb-angle="180" type="button">180°</button>
        </span>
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
        <div class="location-check" role="group" aria-label="定位健康检查">
          <div class="button-row">
            <strong>定位健康度</strong>
            <span id="wbLocationGrade" role="status">待检查</span>
            <span id="wbLocationBaseline" hidden></span>
            <button class="compact-button" id="wbLocationCheck" type="button" disabled>重新检查</button>
          </div>
          <p id="wbLocationHint"></p>
          <p id="wbLocationError" class="hint error" role="alert" hidden></p>
          <details id="wbLocationDetails" hidden>
            <summary>检查详情 <span id="wbLocationTime"></span></summary>
            <dl id="wbLocationMetrics"></dl>
          </details>
        </div>
      </div>
      <div class="workbench-card">
        <h3>自导航到节点</h3>
        <div class="mission-form">
          <label>目标节点<select id="wbAutoGoal"></select></label>
          <button class="compact-button primary" id="wbAutoNavigate" type="button" disabled>导航到此点</button>
        </div>
      </div>
      <div class="workbench-card">
        <div class="mission-form">
          <label id="wbStartField">起点<select id="wbStartNode"></select></label>
          <label id="wbGoalField">终点<select id="wbGoalNode"></select></label>
          <label>类型<select id="wbMissionKind">
            <option value="NAV_ONLY">仅导航到目标</option>
            <option value="NAV_DOCK">导航 + 视觉精停</option>
          </select></label>
          <label>执行配置<select id="wbExecutionProfile">
            <option value="nav_line_stop_v2">路径引导与正向停车 V2</option>
            <option value="nav_line_stop_v25">路径引导与正向停车 V2.5</option>
            <option value="legacy_v1">旧模式：仅按原条件到达（未按本版验收）</option>
          </select></label>
          <button class="compact-button primary" id="wbPlanRoute" type="button">预览路线</button>
          <button class="compact-button" id="wbCreateMission" type="button">创建并启动普通任务</button>
          <button class="compact-button" id="wbCancelMission" type="button">取消当前任务</button>
        </div>
        <div class="custom-route">
          <div class="button-row">
            <label class="checkbox-row inline-check"><input id="wbCustomRoute" type="checkbox">自定义节点路径</label>
            <span class="hint" id="wbCustomCount" hidden></span>
            <button class="compact-button" id="wbCustomAdd" type="button" hidden>添加节点</button>
          </div>
          <ol id="wbCustomNodes" class="custom-route-nodes" hidden></ol>
        </div>
        <p id="wbProfileHint" class="hint" hidden></p>
        <p id="wbArrivalHint" class="hint" hidden></p>
        <p id="wbArrivalState" class="hint" hidden></p>
        <p id="wbMissionGate" class="hint error" hidden></p>
        <p id="wbDockMissionHint" class="hint" hidden></p>
        <div class="custom-route">
          <div class="button-row">
            <button class="compact-button primary" id="wbStartPlcMission" type="button" disabled>启动 PLC 联动流程</button>
            <button class="compact-button" id="wbPlcCancel" type="button" hidden>取消 PLC 联动</button>
            <button class="compact-button" id="wbPlcConfirmStop" type="button" hidden>确认站台已停止</button>
          </div>
          <p id="wbPlcStatus" class="hint" aria-live="polite"></p>
          <p id="wbPlcJob" class="hint" aria-live="polite" hidden></p>
          <p id="wbPlcHint" class="hint"></p>
        </div>
        <pre id="wbPlan" class="plan-output">选择起点和终点后预览。</pre>
      </div>
      <div class="workbench-card">
        <h3>任务历史</h3>
        <div id="wbMissionList" class="mission-list"></div>
        <dialog id="wbDockCheckDialog" class="log-dialog" aria-label="停靠偏差">
          <div class="log-dialog-header">
            <div>
              <strong>停靠偏差</strong>
              <p id="wbDockCheckMission" class="hint"></p>
            </div>
            <form method="dialog"><button class="icon-button" aria-label="关闭">×</button></form>
          </div>
          <div id="wbDockCheckRows" role="status"></div>
        </dialog>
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
          <button class="compact-button" id="wbSyncClock" type="button" hidden disabled>用电脑时间校时</button>
          <dialog id="wbClockDialog">
            <form id="wbClockForm">
              <h3>校准板卡时间</h3>
              <p id="wbClockTarget"></p>
              <div class="button-row">
                <button class="compact-button primary" type="submit">确认校时</button>
                <button class="compact-button" id="wbClockCancel" type="button">取消</button>
              </div>
            </form>
          </dialog>
          <button class="compact-button" id="wbLogout" type="button" hidden>退出登录</button>
          <p class="hint" id="wbClockSyncStatus" role="status" hidden></p>
        </div>
        <div class="workbench-card">
          <h3>返航性能监控</h3>
          <p id="wbMonitorState" class="hint" role="status">读取中</p>
          <div class="button-row">
            <button type="button" class="compact-button" id="wbMonitorOn" disabled>开启监控</button>
            <button type="button" class="compact-button" id="wbMonitorOff" disabled>关闭监控</button>
          </div>
          <p class="hint">车辆空闲时切换。每趟任务的验收证据记录站控监控模式。</p>
        </div>
        <div class="workbench-card">
          <h3>导航门限</h3>
          <p class="hint">门限只影响新任务。修改后请重新预览并创建任务。</p>
          <form id="wbThresholdForm" class="threshold-form">
            <label>精停视觉入口横向误差（cm）
              <input id="wbDockThreshold" type="number" min="3" max="10" step="0.5" required disabled>
            </label>
            <label>所有码头 · 精停视觉入口相对目标姿态偏差（±°）
              <input id="wbDockYawThreshold" type="number" min="5" max="30" step="0.5" placeholder="沿用码头绑定值" disabled>
            </label>
            <label>粗导航捕获横向误差（cm）
            <input id="wbCoarseThreshold" type="number" min="1" max="4.4" step="0.1" required disabled>
            </label>
            <button class="compact-button primary" id="wbSaveThresholds" type="submit" disabled>保存门限</button>
            <p class="hint" id="wbThresholdStatus" role="status">读取中</p>
          </form>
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
    orderedNodes: [],
    orderedDockStops: [],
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
    // Plan 72 §6.1 A: the workbench lives on the "地图与任务" page only.  Keep
    // its map socket and laser subscription off while another main entry is
    // open, even though document.hidden stays false.
    pageVisible: document.querySelector('[data-app-panel="map"]:not([hidden])') !== null,
    // Plan 50: once the operator picks an execution profile the page must not
    // silently change it when readiness dips.  Defaulting happens once.
    profileTouched: false,
    readiness: null,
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
      pairing: null,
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
  let thresholdSaving = false;
  let monitorSwitching = false;
  let suppressClick = false;
  let dragState = null;
  let connectDrag = null;
  let drawQueued = false;
  let plcLink = null;
  let plcRefreshing = false;
  let missionSubmitting = false;
  let savedNodeIds = new WeakMap();
  let plcBinding = false;
  const PLC_WAITING = ["WAITING_ARRIVAL", "WAITING_STATION"];
  const PLC_HANDOFF = ["STARTING_AGV", "PLC_START_ACKED", "TRANSFERRING", "RETURNING", "STOPPING"];
  const PLC_PHASE_LABELS = {
    QUEUEING: "创建任务", WAITING_ARRIVAL: "等待到站",
    WAITING_STATION: "到站停稳，等待站台", STARTING_AGV: "PLC 启动送料",
    PLC_START_ACKED: "40002 写入已应答",
    AWAITING_LOAD: "车载带已停，等待写入 40003",
    TRANSFERRING: "站台送料", RETURNING: "倒车返航", STOPPING: "站台停止",
    AWAITING_RESET: "回码头停稳，等待寄存器清零", COMPLETED: "联动完成",
    CANCELED: "联动取消", FAILED: "联动失败", STOP_UNCONFIRMED: "停机待确认",
  };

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
      } else if (tab === "missions") {
        refreshMissions();
        refreshPlcLink();
      }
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

  let autoSubmitting = false;

  function updateAutoNavigate() {
    const s = state.status || {};
    el("wbAutoNavigate").disabled = autoSubmitting || !el("wbAutoGoal").value
      || !["IDLE", "DOCKED"].includes(s.state) || s.mode !== "TOPOLOGY"
      || !s.pose_confirmed || !s.tf_fresh || !s.scan_fresh || !s.base_fresh
      || s.mission_id || s.estop_active || s.control_owner
      || !["operator", "admin"].includes(window.S100_AUTH?.role);
  }

  function updateStatusHeader(status) {
    state.status = status;
    updateAutoNavigate();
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
    updateProfileGate();
    updateArrivalStatus();
    updateRobotState();
    if (state.tab === "mapping" && state.mapping.loaded) renderLiveMap();
  }

  window.addEventListener("s100:status-update", (event) => {
    const status = event.detail?.status;
    if (!status) return;
    updateStatusHeader(status);
    updateLocationCheck(status.localization_quality, status.server_time);
    // The status socket sends a heartbeat every second, even while parked.
    clearTimeout(locationWatchdog);
    locationWatchdog = setTimeout(() => {
      updateLocationCheck(null);
      el("wbLocationHint").textContent = "状态连接超时，等待重新连接。";
    }, 4000);
  });
  window.addEventListener("s100:auth", (event) => {
    const role = event.detail?.role || "viewer";
    el("wbRole").textContent = role;
    el("wbLogout").hidden = !event.detail?.enabled;
  });

  // Main-entry switch: only the 地图与任务 page may hold the map/visual streams.
  window.addEventListener("s100:page", (event) => {
    state.pageVisible = event.detail?.page === "map";
    syncVisualSubscription();
    syncMapSocket();
    if (state.pageVisible && state.tab === "mapping" && state.mapping.loaded) {
      renderLiveMap();
    }
  });

  // Mission start needs a live map pose.  The gate is re-armed whenever
  // localization restarts (starting the TOPOLOGY profile does that), so say so
  // before the operator hits a controller-side TF error.
  function updateMissionGate() {
    const button = el("wbCreateMission");
    const plcButton = el("wbStartPlcMission");
    const hint = el("wbMissionGate");
    if (!button || !hint) return;
    const status = state.status || {};
    const blocked = Boolean(status.pose_required) && !status.pose_confirmed;
    const plcBusy = ["QUEUEING", ...PLC_WAITING, ...PLC_HANDOFF, "AWAITING_LOAD", "STOP_UNCONFIRMED", "AWAITING_RESET"]
      .includes(plcLink?.job?.phase);
    const vehicleLocked = plcLink?.vehicle_locked ?? plcBusy;
    button.disabled = blocked || !state.active || missionSubmitting || vehicleLocked;
    const indices = selectedDockIndices();
    const custom = el("wbCustomRoute").checked;
    const singleFinal = !custom
      || (indices.length === 1 && indices[0] === state.orderedNodes.length - 1);
    const { pickup, dropoff } = plcDockBindings();
    const routeGoal = goalDockNode();
    const plcGoal = custom ? routeGoal : pickup || routeGoal;
    const plcHint = el("wbPlcHint");
    if (plcHint) {
      plcHint.textContent = pickup
        ? `取货站 ${pickup.id}${dropoff ? ` → 放货站 ${dropoff.id}` : ""}。点击后核对路线并确认发车。`
        : "请选择取货码头作为终点，或在拓扑中绑定首站 PLC。";
    }
    const role = window.S100_AUTH?.role || "admin";
    const plcBlock = !["admin", "operator"].includes(role) ? "当前账号只有只读权限"
      : plcGoal?.kind !== "dock" || plcGoal.id === dropoff?.id ? "请选择 PLC 取货码头"
        : custom && pickup && routeGoal?.id !== pickup.id ? `自定义路线终点请选择取货站 ${pickup.id}`
        : !singleFinal ? "自定义路线只需勾选最后一个节点作为首站码头"
        : !plcLink?.online ? "请启动 PC 中转"
        : !plcLink?.station?.plc_online ? "站台 PLC 未连接"
        : plcLink.sensor_cycle_supported !== true ? "板卡尚未启用 PLC 联动流程"
        : plcBusy ? "上一笔 PLC 联动尚未结束" : "";
    plcButton.disabled = button.disabled || Boolean(plcBlock);
    plcButton.title = plcBlock;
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
    const should = state.pageVisible
      && state.tab === "mapping"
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

  // Where the robot actually is, at the scan's stamp, when the backend paired
  // the scan with TF.  A latched /amcl_pose can be minutes old; the TF chain
  // map<-odom<-base_footprint is refreshed at 10 Hz even while AMCL is silent.
  function bodyPose() {
    const geo = geometry();
    if (!geo) return null;
    const paired = geo.pairedBodyPose(state.visual.pairing);
    if (paired) return paired;
    return usablePose();
  }

  function followKey(pose) {
    if (!pose) return null;
    if (pose.seq !== undefined && pose.seq !== null) return `seq:${pose.seq}`;
    if (pose.stamp !== undefined && pose.stamp !== null) {
      return `stamp:${pose.stamp}`;
    }
    return null;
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

  // Why a scan could not be paired, in words the operator can act on.  These
  // codes come from visual_tf.py / visual_feed.py and are part of the S1
  // contract, so an unknown value is shown verbatim instead of being hidden.
  const DROP_REASON_TEXT = {
    scan_stale: "扫描已过期（雷达停了或时间戳冻结）",
    tf_missing: "扫描时戳处没有 TF（有界等待后仍缺失）",
    frame_unknown: "扫描帧未知，无法查 TF",
    no_scan: "还没有扫描",
    session_changed: "地图/定位会话已切换，等待重新配对",
    pair_error: "配对计算出错",
    waiting: "等待首次配对",
    unknown: "未知原因",
    outside_tolerance: "超出容差",
  };

  function dropReasonText(reason) {
    if (!reason) return DROP_REASON_TEXT.unknown;
    return DROP_REASON_TEXT[reason] || reason;
  }

  function poseAgeText() {
    const pose = state.visual.pose;
    if (!pose || !Number.isFinite(pose.age_s)) return "";
    return pose.age_s.toFixed(1);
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

    const pairing = visual.pairing;
    if (pairing) {
      // Paired mode: the backend told us whether THIS scan has a transform.
      // No fallback here on purpose — a cloud from "the newest TF" is the
      // exact illusion S1 removes.
      if (!pairing.available) {
        if (pairing.drop_reason === "scan_stale") {
          return "未配对：扫描已过期";
        }
        return `未配对：${dropReasonText(pairing.drop_reason)}`;
      }
      const age = poseAgeText();
      if (visual.pose && visual.pose.stale) {
        return `已按扫描时戳配对（/amcl_pose ${age} s 未更新，车体用 TF 位姿）`;
      }
      return "已按扫描时戳配对";
    }

    // Legacy backend without the pairing block: keep the old behaviour, but
    // say that the cloud and the pose are not guaranteed to be from the same
    // instant.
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
      return `位姿 ${poseAgeText()} s 未更新（静止时可能正常，且未做时戳配对）`;
    }
    return "激光与位姿正常（未做时戳配对）";
  }

  // Ages side by side: this is the line that makes a frozen pose visible.
  function pairInfoText() {
    const visual = state.visual;
    if (!visual.enabled) return "";
    const pairing = visual.pairing;
    if (!pairing) return "";
    const parts = [];
    const scanAge = pairing.scan && pairing.scan.age_s;
    if (Number.isFinite(scanAge)) parts.push(`扫描 ${scanAge.toFixed(2)} s`);
    const tf = pairing.transform;
    if (tf && Number.isFinite(tf.age_s)) {
      parts.push(`TF ${tf.age_s.toFixed(2)} s`);
    }
    const baseAge = pairing.base && pairing.base.age_s;
    if (Number.isFinite(baseAge)) parts.push(`车位姿 ${baseAge.toFixed(2)} s`);
    const age = poseAgeText();
    if (age) parts.push(`/amcl_pose ${age} s`);
    return parts.join(" · ");
  }

  function updateVisualStatus() {
    const visual = state.visual;
    el("wbCloudLegend").hidden = !visual.enabled;
    const status = el("wbCloudStatus");
    const text = visualStatusText(Date.now());
    if (status.textContent !== text) status.textContent = text;
    const live = text.startsWith("已按扫描时戳配对");
    status.dataset.state = live ? "live"
      : (/过期|未配对|未更新|拒绝|延迟|断开|AMCL 位姿|定位未启动|尚未就绪|无位姿/
        .test(text) ? "warn" : "waiting");
    const lines = visual.scan ? visual.scan.ranges.length : 0;
    const countText =
      `${visual.pointCount} 点 · ${lines} 线 · `
      + (visual.density === "half" ? "半量" : "全量");
    if (el("wbCloudCount").textContent !== countText) {
      el("wbCloudCount").textContent = countText;
    }
    const pair = el("wbPairInfo");
    const pairText = pairInfoText();
    if (pair && pair.textContent !== pairText) pair.textContent = pairText;
    el("wbPoseMode").disabled = !state.active;
    el("wbLocate").disabled = !visual.enabled || !bodyPose();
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
    el("wbPoseAngles").hidden = state.visual.mode !== "confirm";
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
      && state.pageVisible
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
    // Presence of `visual` (even an unavailable payload) means the backend
    // pairs by scan stamp; absence means an older backend.
    visual.pairing = frame.visual || null;
    maybeCompletePoseWait(frame);
    followRobot();
    updateVisualStatus();
    requestGraphDraw();
  }

  function followRobot() {
    const visual = state.visual;
    const pose = bodyPose();
    if (!visual.follow || !pose) return;
    if (visual.followSeq === followKey(pose)) return;
    visual.followSeq = followKey(pose);
    centerOnRobot(false);
  }

  function centerOnRobot(announce) {
    if (!state.image || !state.active) {
      if (announce) setMessage("先激活地图", true);
      return false;
    }
    const pose = bodyPose();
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
    const pairing = visual.pairing;
    const options = {
      step: visual.density === "half" ? 2 : 1,
      rangeLimit: VISUAL_RANGE_LIMIT,
    };
    let count = 0;
    if (geo && visual.scan) {
      if (pairing) {
        // Paired mode: draw only what TF actually reported for this stamp.
        const transform = geo.pairedTransform(pairing);
        if (transform) {
          count = geo.scanPointsWithTransform(
            visual.scan, transform, visual.points, options);
        }
      } else {
        // Legacy backend: the historical "newest scan + newest pose" path.
        const pose = usablePose();
        if (pose && geo.frameCheck(visual.scan).ok) {
          count = geo.scanPointsToMap(
            visual.scan, pose, visual.points, options);
        }
      }
    }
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
    const pose = bodyPose();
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
      const raw = visual.dragEnd.world;
      const length = Math.hypot(raw.x - start.x, raw.y - start.y);
      const yaw = dragHeading(start, raw);
      end = { x: start.x + length * Math.cos(yaw), y: start.y + length * Math.sin(yaw) };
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
      const start = visual.dragStart.world;
      const end = visual.dragEnd.world;
      const yaw = dragHeading(start, end);
      hint.textContent =
        `x ${start.x.toFixed(2)} · y ${start.y.toFixed(2)} · yaw ${deg(yaw)}°`;
    } else {
      hint.hidden = true;
    }
  }

  const box = { ids: [], drag: null, preview: null, undo: null };
  let addGuide = null;

  function dragHeading(start, end) {
    const yaw = Math.atan2(end.y - start.y, end.x - start.x);
    const axis = Math.round(yaw / (Math.PI / 2)) * (Math.PI / 2);
    return Math.abs(yaw - axis) <= 5 * Math.PI / 180 ? axis : yaw;
  }

  function nodePlacement({ px, py }, bypass) {
    const world = canvasToWorld(px, py);
    if (!world || !state.graph) return null;
    const rect = graphCanvas.getBoundingClientRect();
    const best = { x: 8, y: 8 };
    const guides = {};
    for (const node of bypass ? [] : state.graph.nodes) {
      const point = worldToCanvas(node.x, node.y);
      const distance = {
        x: Math.abs(point.x - px) * rect.width / graphCanvas.width,
        y: Math.abs(point.y - py) * rect.height / graphCanvas.height,
      };
      for (const axis of ["x", "y"]) {
        if (distance[axis] <= best[axis] && Math.abs(node[axis] - world[axis]) <= 0.15) {
          best[axis] = distance[axis];
          guides[axis] = node[axis];
        }
      }
    }
    return { guides, x: guides.x ?? Number(world.x.toFixed(2)),
      y: guides.y ?? Number(world.y.toFixed(2)) };
  }

  function updateBoxTools() {
    el("wbBoxTools").hidden = state.tool !== "box";
    const anchor = el("wbBoxAnchor");
    const previous = anchor.value;
    anchor.replaceChildren(...box.ids.map((id) => new Option(id, id)));
    if (box.ids.includes(previous)) anchor.value = previous;
    el("wbBoxCount").textContent = `已选 ${box.ids.length} 个普通节点`;
    for (const id of ["wbBoxAnchor", "wbBoxX", "wbBoxY"]) el(id).disabled = box.ids.length < 2;
    el("wbBoxApply").disabled = !box.preview;
    el("wbBoxCancel").disabled = !box.preview;
    el("wbBoxUndo").disabled = box.undo?.graph !== state.graph || !box.undo;
  }

  function clearBoxSelection() {
    box.ids = [];
    box.drag = null;
    box.preview = null;
    updateBoxTools();
  }

  function alignmentError(positions) {
    const nodes = state.graph.nodes;
    const byId = new Map(nodes.map((node) => [node.id, node]));
    const positionOf = (node) => node && (positions.get(node.id) || node);
    for (const [id, point] of positions) {
      const overlap = nodes.find((node) => node.id !== id
        && Math.hypot(point.x - positionOf(node).x, point.y - positionOf(node).y) < 0.01);
      if (overlap) return `${id} 与 ${overlap.id} 重叠或间距不足 1 cm`;
    }
    for (const edge of state.graph.edges) {
      if (!positions.has(edge.from_node) && !positions.has(edge.to_node)) continue;
      const from = positionOf(byId.get(edge.from_node));
      const to = positionOf(byId.get(edge.to_node));
      if (from && to && Math.hypot(from.x - to.x, from.y - to.y) < state.limits.min_edge_length) {
        return `${edge.from_node} → ${edge.to_node} 的边长不足`;
      }
    }
    return "";
  }

  function previewAlignment(axis) {
    box.preview = null;
    const anchor = state.graph?.nodes.find((node) => node.id === el("wbBoxAnchor").value);
    if (!anchor) return;
    const positions = new Map(state.graph.nodes.filter((node) => node.kind === "normal"
      && box.ids.includes(node.id) && node[axis] !== anchor[axis])
      .map((node) => [node.id, { x: node.x, y: node.y, [axis]: anchor[axis] }]));
    const error = alignmentError(positions);
    if (error) setMessage(error, true);
    else if (positions.size) box.preview = positions;
    else setMessage("所选节点已对齐");
    updateBoxTools();
    drawGraph();
  }

  function applyAlignment(undo = false) {
    const record = box.undo;
    if (undo && (!record || record.graph !== state.graph)) return;
    const positions = undo ? record.before : box.preview;
    if (!positions) return;
    const nodes = state.graph.nodes.filter((node) => positions.has(node.id));
    if (nodes.length !== positions.size || nodes.some((node) => node.kind !== "normal"
        || (undo && (node.x !== record.after.get(node.id).x
          || node.y !== record.after.get(node.id).y)))) {
      setMessage("节点已变化，不能应用这次操作", true);
      return;
    }
    const error = alignmentError(positions);
    if (error) { setMessage(error, true); return; }
    box.undo = undo ? null : { graph: state.graph, after: positions,
      before: new Map(nodes.map((node) => [node.id, { x: node.x, y: node.y }])) };
    nodes.forEach((node) => Object.assign(node, positions.get(node.id)));
    box.preview = null;
    clearanceCache.clear();
    clearSelection();
    clearPlan("图已修改：请重新预览路线。");
    updateBoxTools();
    drawGraph();
    setMessage(undo ? "已撤销对齐（未保存）" : "已对齐（未保存）");
  }

  function selectTool(tool) {
    state.tool = tool;
    addGuide = null;
    clearBoxSelection();
    resetConnectState();
    drawGraph();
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
    el("wbPoseDegrees").value = Number((yaw * 180 / Math.PI).toFixed(6));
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
    const heading = el("wbPoseDegrees");
    if (!heading.reportValidity()) return;
    const { x, y } = visual.pending;
    const yaw = heading.valueAsNumber * Math.PI / 180;
    visual.pending.yaw = yaw;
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
          yaw,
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
      state.visual.pairing = null;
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
    visual.pairing = null;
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
    const nodes = new Map(state.graph.nodes.map((node) => [node.id,
      box.preview?.has(node.id) ? { ...node, ...box.preview.get(node.id) } : node]));
    if (!box.preview) drawClearance(context);
    drawEdges(context, nodes);
    if (!box.preview && state.plan?.route?.points) {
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
    for (const node of nodes.values()) {
      const position = worldToCanvas(node.x, node.y);
      context.beginPath();
      context.arc(position.x, position.y, NODE_DRAW_RADIUS, 0, Math.PI * 2);
      context.fillStyle = node.enabled
        ? (node.kind === "dock" ? "#e0a458"
          : node.kind === "normal" ? "#5fb38a" : "#8bb8d8")
        : "#65736b";
      context.fill();
      if (box.ids.includes(node.id) || (state.selected?.type === "node" &&
          state.selected.node.id === node.id)) {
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
    context.save();
    context.strokeStyle = "#f6c85f";
    context.setLineDash([5, 4]);
    if (box.drag) {
      const { start, end } = box.drag;
      context.fillStyle = "rgba(246, 200, 95, 0.12)";
      context.fillRect(start.px, start.py, end.px - start.px, end.py - start.py);
      context.strokeRect(start.px, start.py, end.px - start.px, end.py - start.py);
    } else if (addGuide) {
      const point = worldToCanvas(addGuide.x, addGuide.y);
      context.beginPath();
      if (addGuide.guides.x !== undefined) {
        context.moveTo(point.x, 0);
        context.lineTo(point.x, canvas.height);
      }
      if (addGuide.guides.y !== undefined) {
        context.moveTo(0, point.y);
        context.lineTo(canvas.width, point.y);
      }
      context.stroke();
      context.setLineDash([]);
      context.beginPath();
      context.arc(point.x, point.y, 5, 0, Math.PI * 2);
      context.stroke();
    }
    context.restore();
  }

  function useSavedGraph(graph) {
    state.graph = graph;
    savedNodeIds = new WeakMap(graph.nodes.filter((node) => node.kind === "dock")
      .map((node) => [node, node.id]));
  }

  async function loadGraph() {
    try {
      const payload = await api("/api/v1/graph");
      useSavedGraph(payload.graph);
      box.undo = null;
      addGuide = null;
      clearBoxSelection();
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
    // Both business types are valid endpoints; the dock only changes which
    // mission kind is offered, never whether the node is routable.
    const stations = (state.graph?.nodes || [])
      .filter((node) => node.enabled);
    const previousAutoGoal = el("wbAutoGoal").value;
    for (const id of ["wbStartNode", "wbGoalNode", "wbAutoGoal"]) {
      const select = el(id);
      select.replaceChildren();
      for (const node of stations) {
        const option = document.createElement("option");
        option.value = node.id;
        option.textContent = `${node.label || node.id} (${node.id})`
          + (node.kind === "dock" ? " · 码头" : "");
        select.append(option);
      }
      if (stations.length > 1 && id === "wbGoalNode") select.selectedIndex = 1;
    }
    if (stations.some(node => node.id === previousAutoGoal)) el("wbAutoGoal").value = previousAutoGoal;
    updateAutoNavigate();
    if (el("wbCustomRoute").checked) renderOrderedNodes();
    updateMissionKindGate();
  }

  el("wbAutoGoal").addEventListener("change", updateAutoNavigate);
  el("wbAutoNavigate").addEventListener("click", async () => {
    const graph = state.graph;
    if (!graph || autoSubmitting) return;
    autoSubmitting = true;
    updateAutoNavigate();
    try {
      const request = { auto_entry: true, kind: "NAV_ONLY", goal_node: el("wbAutoGoal").value,
        execution_profile: el("wbExecutionProfile").value || "legacy_v1",
        map_id: graph.map_id, map_revision: graph.map_revision, graph_revision: graph.graph_revision };
      const plan = await api("/api/v1/routes/plan", { method: "POST", body: request });
      if (!plan.safe) throw new Error((plan.errors || []).join(" · "));
      const route = plan.route;
      const onward = route.node_ids.length > 1 ? "\n拓扑路线 " + route.node_ids.join(" → ") : "";
      if (!window.confirm(`导航到 ${request.goal_node}？\n从当前位置接入 ${route.start_node}${onward}`)) return;
      const result = await api("/api/v1/missions", { method: "POST", body: {
        ...request, start_node: route.start_node, origin: route.topology_entry.points[0],
        preview_route_hash: plan.preview_route_hash,
        request_id: globalThis.crypto?.randomUUID?.() || `auto-${Date.now()}-${Math.random().toString(16).slice(2)}`,
      }});
      setMessage(`自导航任务 ${result.mission.id} 已接受 · 接入 ${route.start_node} → 目标 ${request.goal_node}`);
      await refreshMissions();
    } catch (error) {
      setMessage(error.message, true);
    } finally {
      autoSubmitting = false;
      updateAutoNavigate();
    }
  });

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
    state.planRevision = (state.planRevision || 0) + 1;
    if (!state.plan) return;
    state.plan = null;
    el("wbPlan").textContent =
      message || "图已修改：请重新预览路线。";
  }

  // Plan 50: one versioned execution profile per mission.  The page never
  // invents a policy combination: it sends the profile name and the server
  // expands it, so a preview and the queued task cannot disagree.
  const PROFILE_LABELS = {
    nav_line_stop_v2: "路径引导与正向停车 V2",
    nav_line_stop_v25: "路径引导与正向停车 V2.5",
    legacy_v1: "旧模式：仅按原条件到达（未按本版验收）",
    incoming_heading_v1: "旧版按驶入方向停车 V1（兼容，未按本版验收）",
  };

  function renderOrderedNodes() {
    const rows = el("wbCustomNodes");
    rows.replaceChildren();
    el("wbCustomCount").textContent = `${state.orderedNodes.length} / 20`;
    el("wbCustomAdd").disabled = state.orderedNodes.length >= 20;
    state.orderedNodes.forEach((nodeId, index) => {
      const row = document.createElement("li");
      const select = document.createElement("select");
      const position = index === 0 ? "起点" : index === state.orderedNodes.length - 1 ? "终点" : `途经 ${index}`;
      select.setAttribute("aria-label", position);
      select.append(new Option("选择节点", ""), ...[...el("wbStartNode").options].map((option) => option.cloneNode(true)));
      select.value = nodeId;
      if (select.selectedIndex < 0) select.value = "";
      select.addEventListener("change", () => {
        state.orderedNodes[index] = select.value;
        state.orderedDockStops[index] = false;
        orderedRouteChanged();
      });
      const label = document.createElement("span");
      label.textContent = position;
      row.append(label, select);
      const dock = state.graph?.nodes.find(node => node.id === nodeId && node.kind === "dock");
      if (index > 0 && dock) {
        const choice = document.createElement("label");
        const check = document.createElement("input");
        check.type = "checkbox";
        check.checked = Boolean(state.orderedDockStops[index]);
        check.addEventListener("change", () => {
          state.orderedDockStops[index] = check.checked;
          orderedRouteChanged(false);
        });
        choice.append(check, " 精准停靠");
        row.append(choice);
      }
      for (const [title, text, offset] of [["上移", "↑", -1], ["下移", "↓", 1], ["移除", "×", 0]]) {
        const button = document.createElement("button");
        button.className = "compact-button";
        button.type = "button";
        button.textContent = text;
        button.title = title;
        button.setAttribute("aria-label", `${title}${position}`);
        const next = index + offset;
        button.disabled = offset ? next < 0 || next >= state.orderedNodes.length : state.orderedNodes.length <= 2;
        button.addEventListener("click", () => {
          if (offset) {
            [state.orderedNodes[index], state.orderedNodes[next]] =
              [state.orderedNodes[next], state.orderedNodes[index]];
            [state.orderedDockStops[index], state.orderedDockStops[next]] =
              [state.orderedDockStops[next], state.orderedDockStops[index]];
            state.orderedDockStops[0] = false;
          } else {
            state.orderedNodes.splice(index, 1);
            state.orderedDockStops.splice(index, 1);
            state.orderedDockStops[0] = false;
          }
          orderedRouteChanged();
        });
        row.append(button);
      }
      rows.append(row);
    });
  }

  function orderedRouteChanged(render = true) {
    if (render) renderOrderedNodes();
    updateMissionKindGate();
    clearPlan("自定义路线已修改，请重新预览。");
    refreshReadiness();
  }

  function missionRequest(linked = false) {
    const kind = linked ? "NAV_DOCK" : el("wbMissionKind")?.value || "NAV_ONLY";
    const ordered = el("wbCustomRoute").checked ? [...state.orderedNodes] : null;
    const pickup = linked ? plcDockBindings().pickup : null;
    return {
      start_node: ordered ? ordered[0] : el("wbStartNode").value,
      goal_node: ordered ? ordered.at(-1) : (pickup?.id || el("wbGoalNode").value),
      kind,
      execution_profile: el("wbExecutionProfile")?.value || "legacy_v1",
      ...(ordered ? { ordered_node_ids: ordered, dock_stop_indices: selectedDockIndices() } : {}),
      ...(linked ? { plc_link: { seconds: 15, sensor_cycle: true } } : {}),
    };
  }

  function selectedDockIndices() {
    return state.orderedNodes.flatMap((id, index) => index > 0 && state.orderedDockStops[index]
      && state.graph?.nodes.some(node => node.id === id && node.kind === "dock") ? [index] : []);
  }

  function goalDockNode() {
    const id = el("wbCustomRoute").checked ? state.orderedNodes.at(-1) : el("wbGoalNode")?.value;
    return (state.graph?.nodes || []).find((node) => node.id === id) || null;
  }

  function plcDockBindings() {
    const docks = (state.graph?.nodes || []).filter(node => node.enabled && node.kind === "dock");
    return {
      pickup: docks.find(node => dockConfigOf(node)?.plc_ip === "192.168.10.10"),
      dropoff: docks.find(node => dockConfigOf(node)?.plc_ip === "192.168.10.20"),
    };
  }

  function updateMissionKindGate() {
    const select = el("wbMissionKind");
    if (!select) return;
    const custom = el("wbCustomRoute").checked;
    const goal = goalDockNode();
    const stops = custom ? selectedDockIndices().map(index =>
      state.graph.nodes.find(node => node.id === state.orderedNodes[index]))
      : goal?.kind === "dock" ? [goal] : [];
    select.disabled = custom;
    const option = select.querySelector('option[value="NAV_DOCK"]');
    if (option) option.disabled = !stops.length;
    if (custom || !stops.length) select.value = stops.length ? "NAV_DOCK" : "NAV_ONLY";
    renderPlcLink();
    const hint = el("wbDockMissionHint");
    if (!hint) return;
    if (!stops.length) {
      hint.hidden = !custom;
      hint.classList.remove("error");
      if (custom) hint.textContent = "勾选路线中码头的「精准停靠」，可在同一任务中逐站停靠。";
      return;
    }
    const ready = node => node.docking?.profile_id && node.docking?.handover_yaw != null;
    hint.hidden = false;
    hint.classList.toggle("error", stops.some(node => !ready(node)));
    hint.textContent = stops.map(node => ready(node)
      ? `${node.id}：${node.docking.profile_id} rev${node.docking.profile_revision}`
      : `${node.id}：请绑定精停配置并示教交接朝向`).join(" → ");
  }

  function lineStopCapability() {
    return state.readiness?.line_stop_v2
      || state.status?.pilot?.line_stop_v2
      || null;
  }

  function profileBlockers() {
    const capability = lineStopCapability();
    if (!capability) return ["尚未读取到新版能力信息"];
    if (capability.ready) return [];
    const list = (capability.blockers || []).map((item) =>
      `${item.code}：${item.message}`);
    if (!list.length) {
      if (!capability.activated) {
        list.push("新版处于 staged（未激活）：需要维护步骤显式激活");
      } else if (!capability.site_ready) {
        list.push("现场参数尚未实测录入：新版不可用");
      }
    }
    return list;
  }

  // The gate only *reports* and disables; it never rewrites the operator's
  // selection.  A readiness blip must invalidate the preview, not quietly
  // switch the task to the old law (plan section 3.1).
  function updateProfileGate() {
    const select = el("wbExecutionProfile");
    const hint = el("wbProfileHint");
    if (!select || !hint) return;
    const capability = lineStopCapability();
    const ready = Boolean(capability?.ready);
    const testOnly = Boolean(capability?.test_only_evidence);
    for (const profile of ["nav_line_stop_v2", "nav_line_stop_v25"]) {
      const option = select.querySelector(`option[value="${profile}"]`);
      option.disabled = !ready;
      option.textContent = PROFILE_LABELS[profile]
        + (!ready ? "（未就绪）" : testOnly ? "（测试配置）" : "");
    }
    if (!state.profileTouched) {
      // Only the *initial* default follows readiness; afterwards the operator
      // owns the choice.
      select.value = (ready && capability?.activated)
        ? (state.readiness?.default_profile || "nav_line_stop_v25") : "legacy_v1";
    }
    const selectedV2 = ["nav_line_stop_v2", "nav_line_stop_v25"].includes(select.value);
    const site = capability?.site;
    const why = selectedV2 && ready
      ? `${testOnly ? "测试配置，尚未完成现场实测验收。" : ""}`
        + `已绑定当前实现 ${capability.implementation_id}；地图 `
        + `${site?.map_id} rev${site?.map_revision} / 图 rev${site?.graph_revision}。`
      : (selectedV2 ? profileBlockers().join("；") : "传统模式：自动使用当前活动地图与拓扑。");
    if (hint.textContent !== why) hint.textContent = why;
    hint.hidden = !why;
    const gate = el("wbMissionGate");
    if (gate) {
      const blocked = selectedV2 && !ready;
      gate.hidden = !blocked;
      if (blocked) {
        gate.textContent = "新版未就绪，不能开始：请先完成现场实测与激活，"
          + "或显式选择「旧模式」并按旧模式验收。";
      }
    }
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
    if (event.button === 0 && state.tool === "box" && state.visual.mode === "idle") {
      if (!state.graph || !state.image) return;
      clearSelection();
      clearBoxSelection();
      const start = canvasPoint(event);
      box.drag = { start, end: start };
      capturePointer(event);
      requestGraphDraw();
      return;
    }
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
    if (box.drag) {
      box.drag.end = canvasPoint(event);
      requestGraphDraw();
      return;
    }
    if (state.tool === "add" && state.visual.mode === "idle" && !dragState) {
      addGuide = nodePlacement(canvasPoint(event), event.altKey);
      requestGraphDraw();
    }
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
    if (box.drag) {
      const { start } = box.drag;
      const end = canvasPoint(event);
      box.drag = null;
      box.ids = state.graph.nodes.filter((node) => {
        const point = worldToCanvas(node.x, node.y);
        return node.kind === "normal" && point.x >= Math.min(start.px, end.px)
          && point.x <= Math.max(start.px, end.px) && point.y >= Math.min(start.py, end.py)
          && point.y <= Math.max(start.py, end.py);
      }).map((node) => node.id);
      releasePointer(event);
      updateBoxTools();
      drawGraph();
      return;
    }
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
          || Math.hypot(end.px - start.px, end.py - start.py) < 8) {
        state.visual.mode = "armed";
        state.visual.dragStart = null;
        state.visual.dragEnd = null;
        updateAlignHint();
        setMessage("拖动距离太短：请点住车并拖出车头方向", true);
        drawGraph();
        return;
      }
      const yaw = dragHeading(start.world, end.world);
      showPoseConfirm(start.world.x, start.world.y, yaw);
      return;
    }
    if (dragState && dragState.moved > 3) suppressClick = true;
    dragState = null;
    graphCanvas.style.cursor = "";
    releasePointer(event);
  });

  graphCanvas.addEventListener("pointercancel", () => {
    if (box.drag) { clearBoxSelection(); drawGraph(); }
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
    if (addGuide) { addGuide = null; requestGraphDraw(); }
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
  function updatePoseHeading() {
    const field = el("wbPoseDegrees");
    if (!field.validity.valid || state.visual.mode !== "confirm") return;
    const pending = state.visual.pending;
    pending.yaw = field.valueAsNumber * Math.PI / 180;
    el("wbPoseText").textContent = `设置到 (${pending.x.toFixed(2)}, ${pending.y.toFixed(2)}, ${field.value}°)？`;
    drawGraph();
  }
  el("wbPoseDegrees").addEventListener("input", updatePoseHeading);
  document.querySelectorAll("[data-wb-angle]").forEach((button) => {
    button.addEventListener("click", () => {
      el("wbPoseDegrees").value = button.dataset.wbAngle;
      updatePoseHeading();
    });
  });
  el("wbBoxX").addEventListener("click", () => previewAlignment("x"));
  el("wbBoxY").addEventListener("click", () => previewAlignment("y"));
  el("wbBoxApply").addEventListener("click", () => applyAlignment());
  el("wbBoxUndo").addEventListener("click", () => applyAlignment(true));
  function cancelBoxPreview() {
    box.preview = null;
    updateBoxTools();
    drawGraph();
  }
  el("wbBoxAnchor").addEventListener("change", cancelBoxPreview);
  el("wbBoxCancel").addEventListener("click", cancelBoxPreview);
  el("wbPoseCancel").addEventListener("click", () => {
    exitPoseMode("已取消设置初始位姿");
  });
  document.addEventListener("keydown", (event) => {
    if (event.key !== "Escape") return;
    if (state.tool === "box") {
      if (box.preview) cancelBoxPreview();
      else selectTool("select");
      return;
    }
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
    if (state.tool === "box") return;
    const rect = event.currentTarget.getBoundingClientRect();
    const px = (event.clientX - rect.left) * event.currentTarget.width / rect.width;
    const py = (event.clientY - rect.top) * event.currentTarget.height / rect.height;
    if (state.tool === "add") {
      const world = nodePlacement({ px, py }, event.altKey);
      if (!world || !state.graph) {
        setMessage("先激活地图并加载图", true);
        return;
      }
      if (state.graph.nodes.some((node) => Math.hypot(node.x - world.x, node.y - world.y) < 0.01)) {
        setMessage("新节点与已有节点重叠或间距不足 1 cm", true);
        return;
      }
      const node = {
        id: nextId("n"),
        kind: "normal",
        label: "",
        x: world.x,
        y: world.y,
        approach_yaw: null,
        dock_mode: null,
        dock_distance: null,
        docking: null,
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

  // Preserve historical return settings when editing the V2 limits.
  const DOCK_RETURN_DEFAULTS = {
    mode: "reverse_only",
    scene: "lab_clear_corridor",
    rotation_policy: "lab_taught_clear_area",
    speed_m_s: 0.03,
    near_speed_m_s: 0.020,
    max_angular_rad_s: 0.08,
    max_distance_m: 2.0,
    tolerance_m: 0.05,
    timeout_s: 120,
    max_lateral_error_m: 0.10,
    visual_distance_tolerance_m: 0.03,
    visual_lateral_tolerance_m: 0.03,
    visual_yaw_tolerance_deg: 5.0,
    turn_yaw: null,
    turn_rate_rad_s: 0.10,
    turn_timeout_s: 60,
  };

  function dockConfigOf(node) {
    return node && node.docking && typeof node.docking === "object"
      ? node.docking : null;
  }

  function syncDockPlcFields(node) {
    const savedDock = node.kind === "dock" && savedNodeIds.get(node) === node.id;
    const ip = dockConfigOf(node)?.plc_ip;
    el("wbDockPlcIp").value = ip || "";
    el("wbDockPlcIp").disabled = !savedDock || plcBinding;
    el("wbDockPlcBind").disabled = !savedDock || plcBinding;
    el("wbDockPlcStatus").textContent = savedDock
      ? (ip ? `已绑定 ${ip}。留空并保存可解除绑定。` : "未绑定。保存后可在 Bridge 查看。")
      : "请先将此节点保存为码头。每张地图最多配置两个码头。";
  }

  function syncDockFields(node) {
    const dock = dockConfigOf(node);
    const isDock = el("wbNodeKind").value === "dock";
    el("wbDockFields").hidden = !isDock;
    if (!isDock) return;
    syncDockPlcFields(node);
    const binding = el("wbDockBinding");
    if (dock && dock.profile_id) {
      binding.textContent = `已绑定 ${dock.profile_id} rev${dock.profile_revision ?? "?"}`;
      binding.classList.remove("error");
    } else {
      binding.textContent = "尚未绑定：绑定后才能预览 NAV_DOCK";
      binding.classList.add("error");
    }
    const values = { ...DOCK_RETURN_DEFAULTS, ...(dock?.return || {}) };
    const trained = dock && dock.handover_yaw !== null
      && dock.handover_yaw !== undefined;
    const readiness = el("wbDockReadiness");
    readiness.textContent =
      `交接朝向：${trained
        ? `已示教 ${Number(dock.handover_yaw).toFixed(3)} rad`
        : "未示教（NAV_DOCK 预览会被拒绝）"}`
      + ` · 直线倒车上限 ${values.max_distance_m} m，容差 ${values.tolerance_m} m`
      + `，超时 ${values.timeout_s} s · 等标签 ${dock?.wait_timeout_s ?? 10} s`;
    readiness.classList.toggle("error", !(dock && dock.profile_id) || !trained);
    el("wbDockHandover").value = trained ? dock.handover_yaw : "";
    el("wbDockWait").value = dock?.wait_timeout_s ?? 10;
    el("wbDockReturnAngular").value = values.max_angular_rad_s;
    el("wbDockReturnDistance").value = values.max_distance_m;
    el("wbDockReturnTolerance").value = values.tolerance_m;
    el("wbDockReturnTimeout").value = values.timeout_s;
    el("wbDockReturnLateral").value = values.max_lateral_error_m;
  }

  function readDockConfig(node) {
    const existing = dockConfigOf(node) || {};
    const numberOr = (id, fallback) => {
      const raw = el(id).value;
      return raw === "" ? fallback : Number(raw);
    };
    return {
      profile_id: existing.profile_id || null,
      profile_revision: existing.profile_revision || null,
      ...(existing.plc_ip ? { plc_ip: existing.plc_ip } : {}),
      forward_strategy: "line_v2",
      handover_yaw: el("wbDockHandover").value === ""
        ? null : Number(el("wbDockHandover").value),
      wait_timeout_s: numberOr("wbDockWait", 10),
      return: {
        ...DOCK_RETURN_DEFAULTS,
        ...existing.return,
        max_angular_rad_s: numberOr(
          "wbDockReturnAngular", DOCK_RETURN_DEFAULTS.max_angular_rad_s),
        max_distance_m: numberOr(
          "wbDockReturnDistance", DOCK_RETURN_DEFAULTS.max_distance_m),
        tolerance_m: numberOr(
          "wbDockReturnTolerance", DOCK_RETURN_DEFAULTS.tolerance_m),
        timeout_s: numberOr(
          "wbDockReturnTimeout", DOCK_RETURN_DEFAULTS.timeout_s),
        max_lateral_error_m: numberOr(
          "wbDockReturnLateral", DOCK_RETURN_DEFAULTS.max_lateral_error_m),
      },
    };
  }

  function selectNode(node) {
    state.selected = { type: "node", node };
    el("wbInspectorTitle").textContent = "节点属性";
    el("wbEdgeForm").hidden = true;
    el("wbNodeForm").hidden = false;
    el("wbNodeHint").textContent = `节点 ${node.id}`;
    el("wbNodeId").value = node.id;
    el("wbNodeLabel").value = node.label || "";
    el("wbNodeKind").value = node.kind === "dock" ? "dock" : "normal";
    el("wbNodeX").value = node.x;
    el("wbNodeY").value = node.y;
    el("wbNodeYaw").value =
      node.approach_yaw === null || node.approach_yaw === undefined
        ? "" : node.approach_yaw;
    syncDockFields(node);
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
    node.kind = el("wbNodeKind").value === "dock" ? "dock" : "normal";
    node.x = Number(el("wbNodeX").value);
    node.y = Number(el("wbNodeY").value);
    const yaw = el("wbNodeYaw").value;
    node.approach_yaw = yaw === "" ? null : Number(yaw);
    // Legacy dock_mode/dock_distance are no longer edited or used by the new
    // node UI; clear them on save so they cannot keep deciding a route.
    node.dock_mode = null;
    node.dock_distance = null;
    node.docking = node.kind === "dock" ? readDockConfig(node) : null;
    node.enabled = el("wbNodeEnabled").checked;
    clearanceCache.clear();
    clearPlan();
    fillNodeSelects();
    selectNode(node);
    updateConnectHint();
  });

  el("wbNodeKind").addEventListener("change", () => {
    if (state.selected?.type !== "node") return;
    syncDockFields(state.selected.node);
  });

  el("wbDockTeachYaw").addEventListener("click", () => {
    const pose = bodyPose();
    if (!pose) {
      setMessage(
        "没有可用的当前位姿：请先确认初始定位并等待激光/位姿新鲜", true);
      return;
    }
    el("wbDockHandover").value = pose.yaw;
    setMessage(
      `已记录当前朝向 ${Number(pose.yaw).toFixed(3)} rad；应用并保存后生效`);
  });

  el("wbDockPlcIp").addEventListener("keydown", (event) => {
    if (event.key !== "Enter" || event.isComposing) return;
    event.preventDefault();
    el("wbDockPlcBind").click();
  });

  el("wbDockPlcBind").addEventListener("click", async () => {
    const node = state.selected?.type === "node" && state.selected.node;
    if (plcBinding || node?.kind !== "dock" || savedNodeIds.get(node) !== node.id) return;
    const graph = state.graph;
    const nodeId = node.id;
    const input = el("wbDockPlcIp");
    const ip = input.value.trim();
    plcBinding = true;
    input.disabled = el("wbDockPlcBind").disabled = true;
    try {
      const result = await api(`/api/v1/docks/${encodeURIComponent(nodeId)}/plc-binding`, {
        method: "PUT",
        body: {
          map_id: graph.map_id,
          map_revision: graph.map_revision,
          base_graph_revision: graph.graph_revision,
          plc_ip: ip,
        },
      });
      if (state.graph !== graph) return;
      graph.graph_revision = result.graph_revision;
      if (node.kind === "dock") {
        if (result.plc_ip) {
          node.docking = { ...dockConfigOf(node), plc_ip: result.plc_ip };
        } else if (node.docking) {
          delete node.docking.plc_ip;
        }
      }
      clearPlan("站台 PLC 绑定已更新，请重新预览路线。");
      updateMissionGate();
      drawGraph();
      setMessage(result.plc_ip
        ? `码头 ${nodeId} 已绑定站台 PLC ${result.plc_ip}`
        : `码头 ${nodeId} 的站台 PLC 绑定已解除`);
    } catch (error) {
      setMessage(error.message, true);
    } finally {
      plcBinding = false;
      const selectedNode = state.selected?.type === "node" && state.selected.node;
      if (selectedNode && el("wbNodeKind").value === "dock") {
        const entered = input.value;
        syncDockPlcFields(selectedNode);
        if (selectedNode === node && entered.trim() !== (selectedNode.docking?.plc_ip || "")) {
          input.value = entered;
        }
      }
    }
  });

  el("wbDockBind").addEventListener("click", async () => {
    if (state.selected?.type !== "node") return;
    const node = state.selected.node;
    if (node.kind !== "dock") {
      setMessage(
        "请先把节点类型改为码头，点「应用」并保存图，再绑定精停配置", true);
      return;
    }
    const button = el("wbDockBind");
    button.disabled = true;
    try {
      // The browser only names the saved revision/hash it just read; the
      // server binds that exact snapshot, never form values.
      const dock = await api("/api/v1/docking");
      const result = await api("/api/v1/dock-profiles/from-saved", {
        method: "POST",
        body: {
          node_id: node.id,
          forward_strategy: "line_v2",
          expected_source_revision: dock.revision,
          expected_source_hash: dock.config_hash,
          base_graph_revision: state.graph.graph_revision,
        },
      });
      useSavedGraph(result.graph);
      box.undo = null;
      clearBoxSelection();
      const saved = (state.graph.nodes || [])
        .find((item) => item.id === node.id) || node;
      setMessage(
        `已绑定 ${result.profile.id} rev${result.profile.revision}`
        + `（源 rev${result.profile.source_revision}）；图 revision `
        + `${result.graph.graph_revision}`);
      clearPlan("码头绑定已更新：请重新预览路线。");
      fillNodeSelects();
      selectNode(saved);
      drawGraph();
    } catch (error) {
      setMessage(error.message, true);
    } finally {
      button.disabled = false;
    }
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
    box.undo = null;
    clearBoxSelection();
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
    if (box.preview) {
      setMessage("请先应用或取消对齐预览，再保存图", true);
      return;
    }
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
      useSavedGraph(saved.graph);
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

  // Runtime profile (mapping/localization/topology) labels.  Distinct name from
  // the plan-50 execution-profile labels above; the two must never be confused.
  const RUNTIME_PROFILE_LABELS = {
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
        name.textContent = RUNTIME_PROFILE_LABELS[profile.name] || profile.name;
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

  const ARRIVAL_PHASE_TEXT = {
    START_ANCHOR_CHECK: "起点核对",
    ALIGN: "对准下一段",
    DRIVE: "行驶中",
    BRAKE_CONFIRM: "停车确认",
    YAW_CORRECT: "摆正中",
    VERIFY_STOP: "稳定复核",
    HOLD: "已到站",
    DONE: "已完成",
    FAILED: "停车失败",
  };

  // Live node-stop state.  The stage names are the internal arrival phases the
  // controller snapshot exposes; nothing here re-derives a heading.
  function updateArrivalStatus() {
    const node = el("wbArrivalState");
    if (!node) return;
    const pilot = state.status?.pilot || {};
    const detail = pilot.detail || {};
    if (!pilot.arrival_policy) {
      node.hidden = true;
      node.textContent = "";
      return;
    }
    const phase = ARRIVAL_PHASE_TEXT[detail.arrival_phase]
      || detail.arrival_phase || "-";
    const degrees = (value) => (Number(value) * 180 / Math.PI).toFixed(2);
    const profile = detail.execution_profile || pilot.requested_profile;
    const parts = [
      `${PROFILE_LABELS[profile] || profile || "普通节点停车"}`
      + `：${detail.node_id || "-"} · ${phase}`,
    ];
    if (detail.guidance_policy) {
      parts.push(`引导 ${detail.guidance_policy}`);
    }
    if (Number.isFinite(detail.target_yaw)) {
      parts.push(`目标 ${degrees(detail.target_yaw)}°`);
    }
    if (Number.isFinite(detail.e_yaw)) {
      parts.push(`当前角差 ${degrees(detail.e_yaw)}°`);
    }
    if (Number.isFinite(detail.e_cross)) {
      parts.push(`横向 ${(detail.e_cross * 100).toFixed(1)} cm`);
    }
    if (detail.capture?.ok) {
      parts.push(`已捕获（包络 ${(detail.capture.envelope_m * 100).toFixed(1)} cm）`);
    }
    if (detail.terminal_locked) {
      parts.push("末段锁存轴向");
    }
    const last = detail.last_node_stop;
    if (last) {
      parts.push(last.confirmed
        ? `最近确认 ${last.node_id}`
        : `最近失败 ${last.node_id}（${last.reason_code || "未知原因"}）`);
    }
    if (detail.correction_entries) {
      parts.push(`纠偏 ${detail.correction_entries} 次`);
    }
    const active = pilot.active_profile;
    if (active && profile && active !== profile) {
      parts.push(`实际执行 ${active}`);
    }
    node.textContent = parts.join(" · ");
    node.hidden = false;
  }

  el("wbPlanRoute").addEventListener("click", async () => {
    const body = missionRequest();
    if (body.ordered_node_ids?.some((id) => !state.graph?.nodes.some((node) => node.id === id && node.enabled))) {
      clearPlan("请为每一步选择已启用的节点。");
      return;
    }
    clearPlan("正在按当前执行配置重新预览路线…");
    const revision = state.planRevision || 0;
    try {
      // Preview and creation share this constructor, so the previewed route
      // and the queued mission cannot be built from different inputs.
      const result = await api("/api/v1/routes/plan", {
        method: "POST",
        body,
      });
      if (revision !== (state.planRevision || 0)
          || JSON.stringify(body) !== JSON.stringify(missionRequest())) return;
      state.plan = result;
      const lines = [
        `safe: ${result.safe}`,
        `errors: ${JSON.stringify(result.errors)}`,
        `total_length: ${result.route.total_length}`,
        `nodes: ${(result.route.node_ids || []).join(" -> ")}`,
        `execution_profile: ${result.execution_profile || "(旧请求)"}`,
        `标签: ${result.profile_label || "-"}`,
      ];
      lines.push(`地图: ${result.route.map_id} rev${result.route.map_revision}`
        + ` / 图 rev${result.route.graph_revision}`);
      if (result.route.arrival_config?.evidence?.test_only) {
        lines.push("测试配置：尚未完成现场实测验收；身份已按本次路线绑定。");
      }
      if (result.execution_profile) {
        lines.push(`pilot_version: ${result.pilot_version || "-"}`);
        lines.push(`guidance_policy: ${result.guidance_policy || "-"}`);
        lines.push(`arrival_policy: ${result.arrival_policy || "-"}`);
        lines.push(`contract_version: ${result.contract_version || "-"}`);
        lines.push(`config_hash: ${result.config_hash || "-"}`);
        lines.push(`implementation_id: ${result.implementation_id || "-"}`);
        if (result.legacy_compat) {
          lines.push("注意：这是兼容模式，未按本版正向停车验收。");
        }
        if (Array.isArray(result.blockers) && result.blockers.length) {
          lines.push("阻塞原因：");
          for (const item of result.blockers) {
            lines.push(`  ${item.code}: ${item.message}`);
          }
        }
        lines.push("各点停车朝向（起点只作锚点）：");
        for (const point of result.arrival_points || []) {
          if (point.stop_role === "pass_through") {
            lines.push(`  ${point.node_id}: 共线连续通过`);
            continue;
          }
          const heading = point.stop_role === "start_anchor"
            ? "不验朝向"
            : `${Number(point.yaw_deg).toFixed(1)}°（${point.yaw_source}）`;
          lines.push(`  ${point.node_id}: ${heading}`
            + `${point.spin_allowed ? " · 已许可原地转动" : " · 未许可原地转动"}`);
        }
        for (const segment of result.segment_capabilities || []) {
          lines.push(`  段 ${segment.from_node}->${segment.to_node}: `
            + `${segment.length_m} m · `
            + (segment.ok ? (segment.direct_terminal
              ? "直接进入末段" : "捕获+制动可行") : "过短，禁止"));
        }
        if (result.reference_point) {
          const reference = result.reference_point;
          lines.push(`参考点: ${reference.reference_point_id || "-"}`
            + ` (半径 ${reference.robot_radius_m} m,`
            + ` 余量 ${reference.clearance_margin_m} m)`);
        }
        // Plan 52 R1: show the braking numbers this preview and the controller
        // actually use, and where they came from (measured vs candidate).
        if (result.effective_control) {
          const control = result.effective_control;
          const source = control.source === "site_measurement"
            ? "现场实测"
            : (control.source === "conservative_override"
              ? "人工保守覆盖" : "候选值（未实测，不可准入）");
          lines.push(`有效制动参数: τ=${control.tau_bound_s} s,`
            + ` a=${control.a_brake_min_m_s2} m/s² · ${source}`);
        }
      }
      for (const dock of result.dock_stops || (result.dock ? [result.dock] : [])) {
        lines.push(`码头 ${dock.node_id}: `
          + (dock.ready ? "配置就绪" : "配置未就绪"));
        if (dock.profile) {
          lines.push(`  精停配置: ${dock.profile.id} rev${dock.profile.revision}`
            + `（源 rev${dock.profile.source_revision}`
            + ` / ${dock.profile.source_hash}）`);
          lines.push(`  精停策略 ${dock.forward_strategy === "line_v2" ? "V2 · 直线进站" : "策略不匹配，请刷新"}`);
          lines.push(`  标签 ID/边长: ${dock.profile.marker_id}`
            + ` / ${dock.profile.marker_size} m`
            + ` · 目标 z=${dock.profile.target_z} m`);
        }
        if (dock.handover_yaw_deg !== null) {
          lines.push(`  交接朝向: ${dock.handover_yaw_deg}°`);
        }
        if (dock.return) {
          const returnLabel = dock.return_mode === "line_v2" ? "V2 直线倒车" : dock.return.mode;
          lines.push(`  返航: ${returnLabel} · ${dock.return.speed_m_s} m/s`
            + ` · 上限 ${dock.return.max_distance_m} m`
            + ` · 容差 ${dock.return.tolerance_m} m`
            + ` · 横向 ${dock.return.max_lateral_error_m} m`);
          if (dock.return.mode === "visual_reverse_experiment") {
            lines.push(`  视觉退出: 距离容差 `
              + `${dock.return.visual_distance_tolerance_m} m · 横向容差 `
              + `${dock.return.visual_lateral_tolerance_m} m · 角度容差 `
              + `${dock.return.visual_yaw_tolerance_deg}° · 最高角速度 `
              + `${dock.return.max_angular_rad_s} rad/s`);
            lines.push(`  场景: ${dock.return.scene}`
              + ` · 后方观测: 不探测（${dock.rear_policy || "-"}）`
              + ` · 转向前提: ${dock.return.rotation_policy}`);
            if (dock.turn_yaw_deg !== null && dock.turn_yaw_deg !== undefined) {
              lines.push(`  退出转向: ${dock.turn_yaw_deg}°`
                + ` @ ${dock.return.turn_rate_rad_s} rad/s`
                + ` · 超时 ${dock.return.turn_timeout_s} s`);
            }
          }
        }
        if (dock.mode_notice) lines.push(`  提示: ${dock.mode_notice}`);
        for (const item of dock.blockers || []) {
          lines.push(`  ${item.code}: ${item.message}`);
        }
      }
      el("wbPlan").textContent = lines.join("\n");
      setTab("topology");
      drawGraph();
    } catch (error) {
      if (revision !== (state.planRevision || 0)) return;
      state.plan = null;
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

  // Any input that changes what the preview describes must invalidate it: a
  // stale preview hash would either be refused by the server or, worse, hide
  // that the operator is queueing something else.  Changing the profile is
  // the operator's decision, so it is remembered and never auto-corrected.
  el("wbCustomRoute").addEventListener("change", (event) => {
    const active = event.target.checked;
    if (active && !state.orderedNodes.length) {
      state.orderedNodes = [el("wbStartNode").value, el("wbGoalNode").value];
      state.orderedDockStops = [false, el("wbMissionKind").value === "NAV_DOCK"];
    }
    for (const id of ["wbCustomNodes", "wbCustomAdd", "wbCustomCount"]) el(id).hidden = !active;
    for (const id of ["wbStartField", "wbGoalField"]) el(id).hidden = active;
    orderedRouteChanged(active);
  });
  el("wbCustomAdd").addEventListener("click", () => {
    if (state.orderedNodes.length >= 20) return;
    state.orderedNodes.push("");
    state.orderedDockStops.push(false);
    orderedRouteChanged();
    el("wbCustomNodes").lastElementChild.querySelector("select").focus();
  });

  ["wbStartNode", "wbGoalNode", "wbMissionKind", "wbExecutionProfile"]
    .forEach((id) => {
      const node = el(id);
      if (!node) return;
      node.addEventListener("change", () => {
        if (id === "wbExecutionProfile") state.profileTouched = true;
        if (id === "wbGoalNode" || id === "wbMissionKind") {
          updateMissionKindGate();
        }
        clearPlan("起终点/类型/执行配置已修改：请重新预览路线。");
        updateProfileGate();
        if (id === "wbExecutionProfile"
            && el("wbStartNode").value && el("wbGoalNode").value) {
          el("wbPlanRoute").click();
        }
      });
    });

  async function startMission(linked) {
    if (missionSubmitting) return;
    missionSubmitting = true;
    updateMissionGate();
    try {
      const body = missionRequest(linked);
      const kind = body.kind;
      const profile = body.execution_profile;
      let plan = state.plan;
      if (linked) {
        const revision = state.planRevision || 0;
        plan = await api("/api/v1/routes/plan", { method: "POST", body });
        if (revision !== (state.planRevision || 0)
            || JSON.stringify(body) !== JSON.stringify(missionRequest(true))) {
          setMessage("路线选项已变化，请再次点击「启动 PLC 联动流程」。", true);
          return;
        }
        if (!plan.safe || !plan.preview_route_hash || !plan.preview_dock_hash) {
          setMessage(plan.errors?.join(" · ") || "PLC 联动路线未通过预览校验", true);
          return;
        }
        const docks = plan.dock_stops || (plan.dock ? [plan.dock] : []);
        if (docks.length < 1 || docks.some(dock => !dock.ready)) {
          setMessage("PLC 联动路线中的码头配置未就绪。", true);
          return;
        }
        const { pickup, dropoff } = plcDockBindings();
        if ((pickup && docks[0]?.node_id !== pickup.id)
            || (dropoff && docks[1]?.node_id !== dropoff.id)) {
          setMessage("PLC 联动预览与地图取放货站绑定不一致，请刷新后重试。", true);
          return;
        }
        const route = plan.route.node_ids.join(" → ");
        const stops = docks.map((dock, index) =>
          `${index === 0 ? "取货" : "放货"} ${dock.node_id}`).join(" · ");
        if (!window.confirm(`启动 PLC 联动流程？\n路线 ${route}\n${stops}`)) return;
      }
      // Plan 50: a V2 task is created only from a previewed route.  Without
      // its hash the server refuses (PREVIEW_STALE), and the operator
      // re-previews instead of queueing something unseen.
      if (body.ordered_node_ids && (!plan?.safe || !plan?.preview_route_hash)) {
        setMessage("请先预览自定义路线并通过静态检查", true);
        return;
      }
      if (!plan?.preview_route_hash && ["nav_line_stop_v2", "nav_line_stop_v25"].includes(profile)) {
        setMessage("请先预览路线：新版任务必须带预览 hash 才能创建", true);
        return;
      }
      if (plan?.preview_route_hash) {
        body.preview_route_hash = plan.preview_route_hash;
      }
      // Plan 72 P2: the dock half is frozen too; without its hash the server
      // refuses NAV_DOCK, so the operator re-previews instead of queueing a
      // dock record they never saw.
      if (kind === "NAV_DOCK" && !plan?.preview_dock_hash) {
        setMessage("请先预览路线：码头精停任务必须带预览 hash 才能创建", true);
        return;
      }
      if (plan?.preview_dock_hash) {
        body.preview_dock_hash = plan.preview_dock_hash;
      }
      body.request_id = (globalThis.crypto?.randomUUID?.()
        || `req-${Date.now()}-${Math.random().toString(16).slice(2)}`);
      const result = await api("/api/v1/missions", {
        method: "POST",
        body,
      });
      const accepted = result.mission?.requested_profile
        || result.mission?.route?.execution_profile || "(旧请求)";
      const label = PROFILE_LABELS[accepted] || accepted;
      setMessage(`任务已接受 ${result.mission.id}（${kind} · ${label} · ${linked ? "PLC 联动任务" : "普通任务"}）`);
      if (accepted !== profile) {
        // The server answered with a *different* frozen profile (an idempotent
        // retry of an older task).  Say so instead of pretending it is ours.
        setMessage(`服务端返回的任务执行配置为 ${label}，与本次选择不同，`
          + "请检查任务历史。", true);
      }
      await refreshMissions();
      if (body.plc_link) {
        await refreshPlcLink();
      }
      await refreshReadiness();
    } catch (error) {
      if ((error.code || "") === "PREVIEW_STALE"
          || (error.code || "") === "DOCK_PREVIEW_STALE") {
        // The preview no longer describes the queueable route: drop it so the
        // operator must look at the new one, and keep the chosen profile.
        if (!linked) clearPlan("预览已失效，请重新预览后再创建。");
      }
      setMessage(error.message, true);
      await refreshReadiness();
    } finally {
      missionSubmitting = false;
      renderPlcLink();
    }
  }

  el("wbCreateMission").addEventListener("click", () => startMission(false));
  el("wbStartPlcMission").addEventListener("click", () => startMission(true));

  function renderPlcLink() {
    if (!el("wbStartPlcMission")) return;
    const station = plcLink?.station;
    el("wbPlcStatus").textContent = !plcLink?.online
      ? "PC 中转离线"
      : (!station.plc_online
        ? "PC 中转在线，PLC 未连接"
        : `PLC 40002 = ${station.start ?? "—"}，40003 = ${station.stop ?? "—"}`
          + (station.sensor ? ` · 驻留信号${station.sensor_ready ? "已到位" : "未到位"}` : ""));
    const job = plcLink?.job;
    const waiting = PLC_WAITING.includes(job?.phase);
    const transferring = PLC_HANDOFF.includes(job?.phase) && job?.phase !== "RETURNING";
    const operators = ["admin", "operator"].includes(window.S100_AUTH?.role || "admin");
    el("wbPlcCancel").hidden = !(operators && (waiting || transferring || job?.phase === "AWAITING_LOAD") && !job.cancel);
    const confirm = el("wbPlcConfirmStop");
    confirm.hidden = !(operators && job?.phase === "STOP_UNCONFIRMED");
    confirm.textContent = "确认站台已停止";
    const detail = el("wbPlcJob");
    const sensorPhase = {
      REVERSE_TO_FRONT: "反转接料，等待前置 DI5",
      FRONT_PAUSE: "DI5 已触发，停带半秒",
      REVERSE_TO_REAR: "继续反转，等待后置 DI6",
      LOADED: "后置 DI6 已确认带载",
      FORWARD_TO_FRONT: "二站卸料，正转至前置 DI5",
      WAITING_SECOND_STATION_WORK: "已停带，等待二站取料使 DI5 归零",
      UNLOADED: "二站取料完成，倒车返回",
    }[plcLink?.sensor_phase];
    detail.hidden = !job;
    detail.classList.toggle("error", ["FAILED", "STOP_UNCONFIRMED"].includes(job?.phase));
    detail.textContent = job ? [
      job.mission_id, [job.goal, job.second_goal].filter(Boolean).join(" → "),
      PLC_PHASE_LABELS[job.phase], sensorPhase || job.message,
    ].filter(Boolean).join(" · ") : "";
    updateMissionGate();
  }

  async function refreshPlcLink() {
    if (plcRefreshing) return;
    plcRefreshing = true;
    try {
      plcLink = await api("/api/v1/plc-link");
    } catch {
      if (plcLink) plcLink = { ...plcLink, online: false };
    } finally {
      plcRefreshing = false;
      renderPlcLink();
    }
  }

  for (const [id, action] of [
    ["wbPlcCancel", "cancel"], ["wbPlcConfirmStop", "confirm-stop"],
  ]) {
    el(id).addEventListener("click", async () => {
      if (!plcLink?.job?.mission_id) return;
      if (action === "confirm-stop") {
        const message = plcLink.job.phase === "AWAITING_LOAD"
          ? "已现场确认工件到位、站台传送带停止？" : "已现场确认站台传送带停止？";
        if (!window.confirm(message)) return;
      }
      try {
        await api(`/api/v1/plc-link/${action}`, {
          method: "POST", body: { mission_id: plcLink.job.mission_id },
        });
      } catch (error) {
        setMessage(error.message, true);
      }
      await refreshPlcLink();
    });
  }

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

  // Plan 72 §6.2 B: one segment per real mission stage.  Plan 123 C06 adds the
  // conveyor stage, so a mission that ran a belt task can never look like it
  // went straight from "精停停车" to "倒车返航".  Plan 79 adds a separate list
  // for the visual experiment; the list is chosen from the frozen return mode,
  // not from the phase name.
  const DOCK_MISSION_STEPS = [
    { label: "粗导航", phases: ["NAVIGATING", "COARSE"] },
    { label: "等标签", phases: ["WAIT_MARKER", "DOCK_GATE_ALIGN"] },
    { label: "精停", phases: ["DOCKING"] },
    { label: "精停停车", phases: ["DOCK_STOP_CONFIRM"] },
    { label: "传送带执行", phases: ["CONVEYOR_TASK", "PLC_HANDOFF", "PLC_UNLOAD"] },
    { label: "倒车返航", phases: ["RETURN_REVERSE"] },
    { label: "返航停车", phases: ["AT_DOCK", "RETURN_STOP_CONFIRM"] },
  ];
  const DOCK_VISUAL_MISSION_STEPS = [
    { label: "粗导航", phases: ["NAVIGATING", "COARSE"] },
    { label: "等标签", phases: ["WAIT_MARKER", "DOCK_GATE_ALIGN"] },
    { label: "精停", phases: ["DOCKING"] },
    { label: "精停停车", phases: ["DOCK_STOP_CONFIRM"] },
    { label: "传送带执行", phases: ["CONVEYOR_TASK", "PLC_HANDOFF", "PLC_UNLOAD"] },
    { label: "视觉倒退", phases: ["VISUAL_RETREAT"] },
    { label: "倒退停车", phases: ["RETREAT_STOP_CONFIRM"] },
    { label: "交接区转向", phases: ["RETURN_TURN"] },
    { label: "完成", phases: ["AT_DOCK", "RETURN_STOP_CONFIRM"] },
  ];

  function missionStepList(mission) {
    const mode = mission?.dock_snapshot?.return?.mode;
    return mode === "visual_reverse_experiment"
      ? DOCK_VISUAL_MISSION_STEPS : DOCK_MISSION_STEPS;
  }

  function dockStepIndex(phase, steps) {
    const text = String(phase || "");
    for (let index = 0; index < steps.length; index += 1) {
      if (steps[index].phases.includes(text)) return index;
    }
    return -1;
  }

  function appendMissionProgress(row, mission) {
    if (mission.kind !== "NAV_DOCK") return;
    const legs = mission.dock_snapshot?.legs;
    if (legs?.length) {
      const stops = legs.filter(leg => leg.dock).map(leg => leg.dock.node_id);
      const status = document.createElement("p");
      status.className = "mission-progress-note";
      const phase = mission.failure_phase || mission.phase;
      const checkpoint = dockStepIndex(phase, DOCK_VISUAL_MISSION_STEPS);
      const phaseLabel = { PLC_HANDOFF: "首站取货", PLC_UNLOAD: "二站放货",
        DOCK_LEG_COMPLETE: "首站交接完成" }[phase]
        || (checkpoint >= 0 ? DOCK_VISUAL_MISSION_STEPS[checkpoint].label : phase);
      status.textContent = `精准停靠：${stops.join(" → ")} · `
        + (mission.state === "SUCCEEDED" ? "整项已完成" : (mission.reason_message || phaseLabel));
      row.append(status);
      return;
    }
    const steps = missionStepList(mission);
    const lastIndex = steps.length - 1;
    const state = String(mission.state || "");
    const phase = String(mission.failure_phase || mission.phase || "");
    // -1 = the recorded phase is not one this build knows.  Marking step 1
    // would silently rewrite history as "粗导航", so nothing is marked and the
    // note says the phase is unknown instead.
    const index = dockStepIndex(phase, steps);
    const complete = state === "SUCCEEDED"
      && dockStepIndex(mission.phase, steps) === lastIndex;
    const stopped = state === "FAILED" || state === "CANCELED";
    const bar = document.createElement("div");
    bar.className = "mission-progress";
    steps.forEach((step, position) => {
      const item = document.createElement("span");
      item.className = "mission-step";
      if (complete || (index >= 0 && position < index)) item.classList.add("is-done");
      if (!complete && position === index) item.classList.add("is-current");
      if (stopped && position === index) item.classList.add("is-failed");
      item.textContent = `${position + 1} ${step.label}`;
      bar.append(item);
    });
    const note = document.createElement("span");
    note.className = "mission-progress-note";
    const linked = mission.route?.plc_handoff === true || phase === "PLC_HANDOFF";
    if (complete) {
      note.textContent = linked ? "站台交接完成，车辆已倒车返回码头并停稳"
        : steps === DOCK_VISUAL_MISSION_STEPS
        ? "整项成功（已回到交接区并停稳）"
        : "整项成功（已回到交接点并停稳）";
    } else if (stopped) {
      note.classList.add("is-error");
      note.textContent = `已中止于${steps[index]?.label || "未知阶段"}`
        + (mission.reason_code ? `（${mission.reason_code}）` : "");
    } else if (index < 0) {
      note.classList.add("is-error");
      note.textContent = `阶段无法识别（${phase || "空"}），本页与控制器版本可能不一致`;
    } else if (index === 3) {
      note.textContent = steps === DOCK_VISUAL_MISSION_STEPS
        ? "精停已达标，仍待传送带执行与视觉倒退；整项未完成"
        : "精停已达标，仍待传送带执行与倒车返航；整项未完成";
    } else if (index === 4) {
      note.textContent = linked ? "等待站台 PLC 交接完成后倒车返航"
        : "正在执行车载传送带配方，输出停止后才会倒车";
    } else if (state === "RUNNING") {
      note.textContent = `当前：${steps[index].label}`;
    }
    if (note.textContent) bar.append(note);
    row.append(bar);
  }

  async function showDockChecks(missionId) {
    // Keep this response tied to the selected mission, even after a list refresh.
    const body = document.createElement("div");
    body.textContent = "正在读取停靠记录…";
    el("wbDockCheckRows").replaceChildren(body);
    el("wbDockCheckMission").textContent = missionId;
    el("wbDockCheckDialog").showModal();
    try {
      const evidence = await api(`/api/v1/missions/${encodeURIComponent(missionId)}/evidence`);
      const checks = evidence.summary?.dock_pose_checks;
      if (!checks?.length) {
        body.textContent = "该任务暂无停靠位姿记录。";
        return;
      }
      const angle = (pose) => Number.isFinite(pose?.yaw_deg)
        ? `${pose.yaw_deg > 0 ? "+" : ""}${pose.yaw_deg.toFixed(2)}°` : "—";
      const distance = (pose) => Number.isFinite(pose?.distance_m)
        ? `${(pose.distance_m * 100).toFixed(2)} cm` : "—";
      const pair = (stage, format) => stage ? `${format(stage.map)} / ${format(stage.odom)}` : "—";
      body.textContent = "各项依次为地图 / 里程计。往返偏差以进站前的交接位姿为基准。";
      for (const check of checks) {
        const row = document.createElement("p");
        const node = document.createElement("strong");
        node.textContent = check.node_id || "码头";
        row.append(node);
        for (const field of [
          `进站转角 ${pair(check.approach, angle)}`,
          `装卸转角 ${pair(check.transfer, angle)}`,
          `倒车转角 ${pair(check.reverse, angle)}`,
          `往返角差 ${pair(check.round_trip, angle)}`,
          `往返位置偏差 ${pair(check.round_trip, distance)}`,
        ]) {
          const value = document.createElement("span");
          value.textContent = field;
          row.append(value);
        }
        body.append(row);
      }
    } catch (error) {
      body.textContent = `停靠记录读取失败：${error.message}`;
    }
  }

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
        // A dock mission's progress bar replaces the raw internal phase name.
        const stage = mission.phase && mission.kind !== "NAV_DOCK"
          ? ` · ${mission.phase}` : "";
        // Show the frozen controller/policy of the task itself: after it ends
        // the live status falls back to legacy and cannot answer this.
        const route = mission.route || {};
        if (route.plc_handoff === true) {
          const badge = document.createElement("span");
          badge.className = "mission-plc-badge";
          badge.textContent = "PLC 联动任务";
          title.append(" ", badge);
        }
        const profile = mission.requested_profile
          || route.execution_profile
          || (route.arrival_policy ? route.arrival_policy : null);
        const profileLabel = profile
          ? (PROFILE_LABELS[profile] || profile)
          : "旧模式：未按本版验收";
        const frozen = ` · ${profileLabel}`
          + (route.guidance_policy ? ` · ${route.guidance_policy}` : "")
          + (route.contract_version ? ` · 契约 ${route.contract_version}` : "");
        const active = mission.active_profile || route.execution_profile;
        detail.textContent = `${mission.state}${stage} · ${mission.kind
          || "历史记录"} · graph r${mission.graph_revision}${frozen}`
          + (active && active !== profile ? ` · 实际执行 ${active}` : "");
        row.append(title, detail);
        appendMissionProgress(row, mission);
        const attribution = [];
        if (mission.failure_phase) {
          attribution.push(`失败阶段 ${mission.failure_phase}`);
        }
        if (mission.trigger_code) {
          attribution.push(`触发 ${mission.trigger_code}`);
        }
        if (mission.stop_confirmed === 1 || mission.stop_confirmed === true) {
          attribution.push("已确认停稳");
        } else if (mission.stop_confirmed === 0
            || mission.stop_confirmed === false) {
          attribution.push("停车未确认");
        }
        if (attribution.length) {
          const line = document.createElement("span");
          line.className = mission.state === "SUCCEEDED" ? "mission-info" : "mission-reason";
          line.textContent = attribution.join(" · ");
          row.append(line);
        }
        if (mission.state !== "FAILED" && mission.phase === "STOPPING") {
          const legacy = document.createElement("span");
          legacy.className = "mission-reason";
          legacy.textContent = "终态阶段信息未完整保存（历史记录，未改写）";
          row.append(legacy);
        }
        if (mission.reason_code || mission.reason_message) {
          const reason = document.createElement("span");
          reason.className = mission.state === "SUCCEEDED" ? "mission-info" : "mission-reason";
          reason.textContent = mission.reason_message
            ? `${mission.reason_code || mission.state}：${mission.reason_message}`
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
        if (mission.kind === "NAV_DOCK") {
          const checks = document.createElement("button");
          checks.className = "compact-button";
          checks.type = "button";
          checks.textContent = "查看停靠偏差";
          checks.addEventListener("click", () => showDockChecks(mission.id));
          row.append(checks);
        }
        // Plan 50: per-mission evidence export from the original task page.
        const exportButton = document.createElement("button");
        exportButton.className = "compact-button";
        exportButton.type = "button";
        exportButton.textContent = "导出验收证据";
        exportButton.addEventListener("click", async () => {
          try {
            const response = await fetch(
              `/api/v1/missions/${encodeURIComponent(mission.id)}/evidence`,
              { credentials: "same-origin" });
            if (!response.ok) {
              let detail = `${response.status}`;
              try {
                const payload = await response.json();
                detail = payload.message || payload.code || detail;
              } catch (error) {
                // keep the status text
              }
              throw new Error(`导出失败: ${detail}`);
            }
            const blob = await response.blob();
            const url = URL.createObjectURL(blob);
            const link = document.createElement("a");
            link.href = url;
            link.download = `mission-${mission.id}.json`;
            document.body.append(link);
            link.click();
            link.remove();
            URL.revokeObjectURL(url);
            setMessage(`已导出 ${mission.id} 的冻结路线、事件与到站摘要`);
          } catch (error) {
            setMessage(error.message, true);
          }
        });
        row.append(exportButton);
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

  function formatAge(value) {
    if (value === null || value === undefined || Number.isNaN(Number(value))) {
      return "--";
    }
    const number = Number(value);
    if (!Number.isFinite(number)) return "--";
    return `${number.toFixed(3)}s`;
  }

  let clockSyncAvailable = false;
  let clockSyncBusy = false;
  let clockSource = "";
  let clockEntryPending = location.protocol === "https:"
    && new URLSearchParams(location.search).get("view") === "clock";
  const initialTab = clockEntryPending ? "diagnostics" : "mapping";

  function updateClockSyncButton() {
    const button = el("wbSyncClock");
    const auth = window.S100_AUTH;
    button.hidden = !(auth?.loaded && auth.role === "admin");
    button.disabled = button.hidden || clockSyncBusy || !clockSyncAvailable;
    el("wbClockSyncStatus").hidden = button.hidden;
    button.title = "在车辆空闲且相关服务停止后校时";
    if (clockEntryPending && !button.disabled && state.tab === "diagnostics") {
      clockEntryPending = false;
      button.click();
    }
  }

  function formatClock(epoch) {
    return Number.isFinite(epoch) ? new Date(epoch * 1000).toLocaleString("zh-CN") : "--";
  }

  async function refreshDiagnostics() {
    try {
      const eventsRequest = api("/api/v1/events?limit=50")
        .catch(error => ({ error }));
      const diagnostics = await api("/api/v1/diagnostics");
      renderThresholds(diagnostics.thresholds);
      renderMonitor(diagnostics.performance_monitor);
      const resources = diagnostics.resources || {};
      const status = diagnostics.status || {};
      const memory = resources.memory || {};
      const disk = resources.data_disk || {};
      const load = resources.load || {};
      const mode = diagnostics.mode || {};
      const profiles = diagnostics.profiles?.profiles || [];
      clockSource = diagnostics.clock_sync?.source_pc || "";
      clockSyncAvailable = diagnostics.clock_sync?.available === true && !!clockSource;
      if (!clockSyncAvailable) el("wbClockSyncStatus").textContent = "板端校时组件尚未就绪。";
      updateClockSyncButton();
      const lines = [
        `板卡时间    ${formatClock(status.server_time)}`,
        `电脑时间    ${formatClock(Date.now() / 1000)}`,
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
        `定位 TF     ${status.tf_code ?? "未知"} · 年龄 ${formatAge(status.tf_age)}` +
          ` · ${status.tf_fresh ? "新鲜" : "不新鲜"}` +
          `${status.tf_detail ? ` · ${status.tf_detail}` : ""}`,
        `雷达        ${status.scan_fresh ? "新鲜" : "过期"} · 回调年龄 ${formatAge(status.scan_age)}`,
        `底盘 odom   ${status.base_fresh ? "新鲜" : "过期"} · 回调年龄 ${formatAge(status.base_age)}`,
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
      const events = await eventsRequest;
      const list = el("wbEvents");
      if (events.error) {
        list.textContent = "事件读取失败：" + events.error.message;
        return;
      }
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

  function renderMonitor(mode) {
    const on = el("wbMonitorOn"), off = el("wbMonitorOff");
    const ready = mode?.configured && mode.editable && window.S100_AUTH?.role === "admin";
    const active = mode?.station === true && mode.observer === "active" && mode.desired;
    const inactive = mode?.station === false && mode.observer === "inactive" && !mode.desired;
    on.disabled = !ready || !!active || monitorSwitching;
    off.disabled = !ready || !!inactive || monitorSwitching;
    if (!monitorSwitching) {
      el("wbMonitorState").textContent = !mode?.configured ? "当前服务未配置性能监控"
        : active ? "已开启 · 站控执行器计时和独立 ROS 观察进程均在运行"
        : inactive ? "已关闭 · 原生执行器调度，独立 ROS 观察进程已停止"
        : `状态不一致 · 站控计时 ${mode.station ? "开" : "关"}，观察进程 ${mode.observer}，请重新选择模式`;
    }
  }

  async function switchMonitor(enabled) {
    monitorSwitching = true;
    el("wbMonitorOn").disabled = el("wbMonitorOff").disabled = true;
    el("wbMonitorState").textContent = "正在切换…";
    let failure = "";
    try {
      await api("/api/v1/diagnostics/performance-monitor", {
        method: "POST", body: { enabled },
      });
    } catch (error) {
      failure = error.message;
    } finally {
      monitorSwitching = false;
      await refreshDiagnostics();
      if (failure) el("wbMonitorState").textContent += " · " + failure;
    }
  }
  el("wbMonitorOn").addEventListener("click", () => switchMonitor(true));
  el("wbMonitorOff").addEventListener("click", () => switchMonitor(false));

  function renderThresholds(thresholds) {
    const dock = thresholds?.docking_entry_lateral_m;
    const coarse = thresholds?.coarse_capture_cross_m;
    const yaw = thresholds?.docking_entry_yaw_deg;
    const yawInput = el("wbDockYawThreshold");
    const dockInput = el("wbDockThreshold");
    const coarseInput = el("wbCoarseThreshold");
    const save = el("wbSaveThresholds");
    const status = el("wbThresholdStatus");
    if (!dock || !coarse) {
      status.textContent = "当前服务版本未提供门限修改接口。";
      dockInput.disabled = true;
      yawInput.disabled = true;
      coarseInput.disabled = true;
      save.disabled = true;
      return;
    }

    const admin = window.S100_AUTH?.role === "admin";
    const editable = dock.editable === true && coarse.editable === true;
    const dockValue = Number(dock.value);
    const coarseValue = Number(coarse.value);
    const focused = document.activeElement === dockInput
      || document.activeElement === coarseInput || document.activeElement === yawInput;
    if (!focused) {
      yawInput.value = yaw?.value == null ? "" : String(yaw.value);
      dockInput.value = Number.isFinite(dockValue)
        ? (dockValue * 100).toFixed(1) : "";
      coarseInput.value = Number.isFinite(coarseValue)
        ? (coarseValue * 100).toFixed(1) : "";
    }
    if (yaw) {
      yawInput.min = String(yaw.min);
      yawInput.max = String(yaw.max);
      yawInput.step = String(yaw.step);
      yawInput.required = yaw.value != null;
    }
    const yawStatus = yaw?.value == null ? "入口姿态沿用各码头绑定值" : `入口姿态 ±${yaw.value}°`;
    yawInput.disabled = !yaw || !admin || !editable;
    dockInput.min = (Number(dock.min) * 100).toFixed(1);
    dockInput.max = (Number(dock.max) * 100).toFixed(1);
    coarseInput.min = (Number(coarse.min) * 100).toFixed(1);
    coarseInput.max = (Number(coarse.max) * 100).toFixed(1);
    el("wbThresholdForm").dataset.dockingRevision = String(dock.revision ?? "");
    el("wbThresholdForm").dataset.coarseConfigHash = coarse.config_hash || "";
    dockInput.disabled = !admin || !editable;
    coarseInput.disabled = !admin || !editable;
    save.disabled = !admin || !editable || thresholdSaving;
    if (!admin) {
      status.textContent = `精停入口 ${dockInput.value} cm · 粗导航捕获 ${coarseInput.value} cm · ${yawStatus} · 需要 admin 角色修改`;
    } else if (!editable) {
      status.textContent = dock.reason || coarse.reason || "车辆或任务运行中，门限暂不可修改。";
    } else {
      status.textContent = `当前精停 ${dockInput.value} cm · 粗导航 ${coarseInput.value} cm · ${yawStatus} · 建线修正角 ${dock.correction_limit_deg ?? 10}°`;
    }
  }

  el("wbThresholdForm").addEventListener("submit", async (event) => {
    event.preventDefault();
    const dockCm = Number(el("wbDockThreshold").value);
    const coarseCm = Number(el("wbCoarseThreshold").value);
    const status = el("wbThresholdStatus");
    const save = el("wbSaveThresholds");
    if (!Number.isFinite(dockCm) || !Number.isFinite(coarseCm)) {
      status.textContent = "请输入有效的门限数值。";
      return;
    }
    thresholdSaving = true;
    save.disabled = true;
    status.textContent = "正在保存…";
    try {
      const result = await api("/api/v1/diagnostics/thresholds", {
        method: "POST",
        body: {
          docking_entry_lateral_m: dockCm / 100,
          ...(!el("wbDockYawThreshold").disabled && el("wbDockYawThreshold").value !== ""
            ? { docking_entry_yaw_deg: Number(el("wbDockYawThreshold").value) } : {}),
          coarse_capture_cross_m: coarseCm / 100,
          docking_revision: Number(el("wbThresholdForm").dataset.dockingRevision),
          coarse_config_hash: el("wbThresholdForm").dataset.coarseConfigHash,
        },
      });
      status.textContent = result.message || "门限已保存，新任务将使用更新后的值。";
      document.activeElement?.blur?.();
      await refreshDiagnostics();
    } catch (error) {
      status.textContent = error.message;
    } finally {
      thresholdSaving = false;
      save.disabled = el("wbDockThreshold").disabled;
    }
  });

  el("wbRefreshDiagnostics").addEventListener("click", refreshDiagnostics);
  window.addEventListener("s100:auth", updateClockSyncButton);
  el("wbSyncClock").addEventListener("click", () => {
    if (el("wbSyncClock").disabled) return;
    const dialog = el("wbClockDialog");
    if (dialog.open) return;
    el("wbClockTarget").textContent = `使用站控电脑 ${clockSource} 的当前时间校准板卡并写入 RTC？`;
    dialog.showModal();
  });
  el("wbClockCancel").addEventListener("click", () => el("wbClockDialog").close());
  el("wbClockForm").addEventListener("submit", async (event) => {
    event.preventDefault();
    if (clockSyncBusy) return;
    el("wbClockDialog").close();
    const feedback = el("wbClockSyncStatus");
    clockSyncBusy = true;
    updateClockSyncButton();
    feedback.textContent = "正在校时…";
    try {
      const result = await api("/api/v1/clock/sync", {
        method: "POST", body: {},
      });
      feedback.textContent = `已校时并写入 RTC：${formatClock(result.server_time)}`;
    } catch (error) {
      feedback.textContent = error.message;
    } finally {
      clockSyncBusy = false;
      updateClockSyncButton();
      await refreshDiagnostics();
    }
  });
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

  let locationWatchdog;
  let locationRequest;

  function renderLocationMetrics(metrics, level, fitScore) {
    const format = (value, unit, factor = 1, digits = 1) =>
      Number.isFinite(value) ? `${(value * factor).toFixed(digits)}${unit}` : "—";
    const cm = (value) => format(value, " cm", 100);
    const deg = (value) => format(value, "°");
    let features = metrics.sufficient == null ? "—" : (metrics.sufficient ? "充分" : "不足");
    if (metrics.ambiguous) features = "匹配多解";
    const rows = [
      ["激光地图匹配率", format(metrics.match_ratio, "%", 100)],
      ["匹配残差中位数", cm(metrics.residual_m)],
      ["定位特征", features],
      ["扫描帧数", format(metrics.samples, " 帧", 1, 0)],
      ["静止位置 / 角度波动", `${cm(metrics.jitter_m)} / ${deg(metrics.jitter_deg)}`],
      ["AMCL 位置 / 角度标准差", `${cm(metrics.sigma_m)} / ${deg(metrics.sigma_deg)}`],
      ["AMCL 数据年龄（静止可暂停）", format(metrics.amcl_age_s, " s")],
      ["采样时 TF 最大年龄", format(metrics.tf_age_ms, " ms", 1, 0)],
      ["试算平移 X / Y", `${cm(metrics.best_dx_m)} / ${cm(metrics.best_dy_m)}`],
      ["试算转角", deg(metrics.best_yaw_deg)],
      ["试算拟合增益", format(metrics.gain, "", 1, 3)],
    ];
    if (Number.isFinite(fitScore)) rows.push(["点云贴合分", `${fitScore} 分`]);
    if (Number.isFinite(metrics.amcl_updates)) {
      rows.push(["AMCL 更新帧数", `${metrics.amcl_updates} 帧`]);
    }
    el("wbLocationMetrics").replaceChildren(...rows.map(([label, value]) => {
      const row = document.createElement("div");
      const term = document.createElement("dt");
      const result = document.createElement("dd");
      term.textContent = label;
      result.textContent = value;
      row.append(term, result);
      return row;
    }));
  }

  function updateLocationCheck(quality, serverTime) {
    const grade = el("wbLocationGrade");
    const button = el("wbLocationCheck");
    const details = el("wbLocationDetails");
    const labels = { good: "良好", fair: "一般", poor: "异常" };
    const hasTime = Number.isFinite(quality?.checked_at);
    const stale = hasTime && (quality.age_s > 15 || serverTime - quality.checked_at > 15);
    const scored = hasTime && !stale && labels[quality.level] && Number.isFinite(quality.score);
    const converging = quality?.level === "converging";
    const ambiguous = quality?.level === "unknown" && quality.metrics?.ambiguous;
    // Older stations sent only the laser fit in score for ambiguous matches.
    let fitScore = quality?.metrics?.fit_score;
    if (ambiguous && !Number.isFinite(fitScore)) fitScore = quality.score;
    if (!hasTime || !(scored || converging || ambiguous)) fitScore = null;
    // A previous result can still be in flight when the manual request returns 202.
    if (locationRequest && (!quality || quality.level === "checking" ||
        quality.checked_at !== locationRequest.previous || performance.now() > locationRequest.until)) {
      locationRequest = null;
    }
    const checking = Boolean(locationRequest) || quality?.level === "checking";
    let level = "unknown";
    let text = hasTime ? "证据不足" : "待检查";
    if (checking) {
      level = "checking";
      text = "检查中…";
    } else if (stale) {
      text = "已过期";
    } else if (converging || ambiguous) {
      level = quality.level;
      text = converging ? "待收敛" : "位姿多解";
      if (Number.isFinite(fitScore)) text += ` · 贴合参考 ${fitScore} 分`;
    } else if (scored) {
      level = quality.level;
      text = `${labels[level]} · 贴合 ${quality.score} 分`;
    }
    grade.closest(".location-check").dataset.level = level;
    if (grade.textContent !== text) grade.textContent = text;
    const baseline = quality?.baseline_score;
    const delta = quality?.delta;
    const comparison = el("wbLocationBaseline");
    comparison.hidden = checking || !scored || !Number.isFinite(baseline) || !Number.isFinite(delta);
    if (comparison.hidden) {
      comparison.textContent = "";
    } else {
      const change = delta === 0 ? "持平" : `${delta < 0 ? "下降" : "上升"} ${Math.abs(delta)} 分`;
      comparison.textContent = `同位基准 ${baseline} 分，${change}`;
    }
    let hint = quality?.reason || "";
    if (stale) hint = "请在车辆停稳后重新检查。";
    if (locationRequest) hint = "正在请求定位检查…";
    el("wbLocationHint").textContent = hint;
    const operator = ["admin", "operator"].includes(window.S100_AUTH?.role);
    button.disabled = !operator || !quality || checking;
    button.title = operator ? "车辆停稳后检查定位" : "需要操作员或管理员权限";
    details.hidden = checking || !hasTime || stale || !quality.metrics || !Object.keys(quality.metrics).length;
    if (!details.hidden && details.dataset.time !== String(quality.checked_at)) {
      el("wbLocationError").hidden = true;
      details.dataset.time = String(quality.checked_at);
      el("wbLocationTime").textContent = formatClock(quality.checked_at);
      renderLocationMetrics(quality.metrics, level, fitScore);
    }
  }

  el("wbLocationCheck").addEventListener("click", async () => {
    const errorLine = el("wbLocationError");
    errorLine.hidden = true;
    const status = state.status;
    locationRequest = {
      previous: status.localization_quality?.checked_at,
      until: performance.now() + 6000,
    };
    updateLocationCheck(status.localization_quality, status.server_time);
    try {
      await api("/api/v1/localization/check", { method: "POST", body: {} });
    } catch (error) {
      locationRequest = null;
      updateLocationCheck(state.status.localization_quality, state.status.server_time);
      errorLine.textContent = `无法重新检查：${error.message}`;
      errorLine.hidden = false;
    }
  });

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
        ? `运动条件已满足（${payload.motion_state || "IDLE"}）`
        : `暂不能启动：${payload.blockers.length} 项未满足`;
      list.replaceChildren();
      if (payload.localization && payload.localization.code
          && payload.localization.code !== "OK") {
        const item = document.createElement("li");
        item.className = "needs-operator";
        const age = formatAge(payload.localization.age_s);
        item.textContent = `定位 · ${payload.localization.code} · ${age}` +
          ` · ${payload.localization.detail || ""}`;
        list.append(item);
      }
      for (const blocker of payload.blockers) {
        const item = document.createElement("li");
        item.textContent = `${blocker.code} · ${blocker.message}`;
        if (!blocker.retryable_without_operator) {
          item.className = "needs-operator";
        }
        list.append(item);
      }
      // Plan 50: the capability block drives the profile selector.  A readiness
      // change may only invalidate the preview/selection state, never rewrite
      // the operator's chosen profile.
      state.readiness = payload;
      if (payload.line_stop_v2) {
        state.status = state.status || {};
        if (state.status.pilot) {
          state.status.pilot.line_stop_v2 = payload.line_stop_v2;
        }
      }
      updateProfileGate();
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
  setTab(initialTab);
  syncMapSocket();
  el("wbMissionKind")?.addEventListener("change", () => {
    renderPlcLink();
    refreshReadiness();
  });
  setInterval(refreshAll, 6000);
  setInterval(() => {
    if (state.tab === "missions" && document.visibilityState === "visible") refreshPlcLink();
  }, 1000);
  if (window.S100_AUTH?.loaded) {
    el("wbRole").textContent = window.S100_AUTH.role || "viewer";
  }
  updateMappingPanel();
})();
