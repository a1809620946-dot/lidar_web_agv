/* Explicit commissioning workflow: observe -> save -> confirm -> test.
 *
 * Plan 72 P3: this is a normal main-entry page, not an overlay.  One status
 * line plus one reason line stay visible; blockers, the site confirmation and
 * the diagnostic/shadow output are folded into details.  Leaving the page only
 * stops the camera stream; a background NAV_DOCK mission keeps running.
 */
(function dockingWorkbench() {
  const root = document.querySelector("#dockingPage");
  if (!root) return;
  root.innerHTML = `
    <div class="dock-bar" id="dockBar">
      <div class="dock-bar-top">
        <div class="dock-bar-title">
          <span class="eyebrow">ARUCO · 精停调试</span>
          <span id="dockPhase" class="dock-badge" role="status" aria-live="polite">观察中</span>
        </div>
        <div class="button-row">
          <label>精停策略 <select id="dockStrategy"><option value="">原精停</option><option value="line_v2">精停 V2 · 直线进站</option></select></label>
          <label>调试码头 <select id="dockTarget"><option value="">手动参数</option></select></label>
          <button id="dockStart" class="compact-button primary" type="button" disabled>开始精停测试</button>
          <button id="dockCancel" class="compact-button" type="button">停止测试</button>
          <button id="dockEstop" class="compact-button danger" type="button">急停</button>
          <button id="dockExport" class="compact-button" type="button">导出最近一次记录</button>
        </div>
      </div>
      <p id="dockStateMessage" class="dock-state" aria-live="polite">打开页面只观察，不会运动</p>
      <p id="dockReason" class="dock-reason" role="status" aria-live="assertive" hidden></p>
      <p id="dockResult" class="dock-result" role="status" aria-live="assertive" hidden></p>
      <p id="dockStopDetail" class="hint" hidden></p>
      <details class="dock-prep" id="dockPrepDetails">
        <summary id="dockPrepSummary">启动条件与现场确认</summary>
        <p id="dockReadiness" class="dock-notice">等待控制器状态</p>
        <ul id="dockBlockers" class="dock-blockers"></ul>
        <label class="dock-confirm"><input id="dockConfirm" type="checkbox">已核对标签尺寸、相机方向、外壳与传送带净空，现场允许本次低速前进测试</label>
        <div id="dockNearOverrideRow" hidden><label class="dock-confirm"><input id="dockNearOverride" type="checkbox">仅本次手动调试，允许使用低于 0.15 m 的未标定距离目标</label></div>
      </details>
    </div>
    <p class="hint">本页是手动精停调试；自动任务请在「地图与任务 → 任务」选择 NAV_DOCK（终点必须是码头）。离开本页只会停止画面拉流，不会取消后台任务。</p>
    <div class="dock-guide">
      <strong>机械到位目标在右侧「机械到位目标」，可直接修改</strong>
      <p id="dockMechanicalSaved">正在读取已保存的机械到位目标……</p>
      <button id="dockFindTarget" class="compact-button" type="button">定位到目标参数</button>
      <ol>
        <li><b>到位时相机到标签距离 z</b>：车到机械对接位置时的标签距离读数，不是车壳间隙。</li>
        <li><b>到位时标签横向位置、法线角度</b>：同一机械位置的视觉读数，允许因相机与标签安装产生非零值。</li>
        <li>修改后点<b>保存并应用</b>；自动任务还需到<b>地图与任务 → 点位编辑 → 选择码头 n2 → 绑定当前已保存精停配置</b>，再重新预览任务。</li>
      </ol>
      <p>倒车返回目标是本次进入精停前自动记录的 n2 交接参考，与这里的机械到位目标不同。最远启动距离 ρ 仍在「启动范围」组。</p>
    </div>
    <div class="dock-layout">
      <div class="dock-observe">
        <div class="workbench-card">
          <div class="dock-card-head"><h3>相机画面与叠加</h3><label><input id="dockPreview" type="checkbox" checked>实时预览</label></div>
          <div class="dock-camera">
            <img id="dockImage" alt="相机实时画面" hidden>
            <canvas id="dockOverlay" aria-hidden="true" hidden></canvas>
            <p id="dockCameraHint">打开此页后读取画面</p>
            <span id="dockFrozenBadge" class="dock-frozen" hidden>画面冻结（控制仍实时）</span>
          </div>
          <p id="dockSync" class="hint">叠加只在标签与画面时间戳一致时显示；不一致会隐藏框。</p>
          <div class="button-row">
            <button id="dockCameraStart" class="compact-button" type="button">启动相机</button>
            <button id="dockDetectorStart" class="compact-button" type="button">启动标签识别</button>
            <button id="dockDetectorStop" class="compact-button" type="button">停止本页识别</button>
            <label class="dock-freeze"><input id="dockFreeze" type="checkbox">冻结画面</label>
          </div>
          <p id="dockSensorInfo" class="hint">等待相机与检测器状态</p>
        </div>
        <div class="workbench-card">
          <h3>识别、误差与控制</h3>
          <div class="dock-metrics">
            <div><span>启动距离 ρ / 上限</span><strong id="dockRange">—</strong></div>
            <div><span>轴向距离 z / 误差</span><strong id="dockDistance">—</strong></div>
            <div><span>横向 / 目标</span><strong id="dockLateral">—</strong></div>
            <div><span>法线角度 / 目标</span><strong id="dockYaw">—</strong></div>
            <div id="dockLineLateralRow" hidden><span>V2 入口横向偏差 / 上限</span><strong id="dockLineLateral">—</strong></div>
            <div id="dockLineAngleRow" hidden><span>V2 入口修正角 / 上限</span><strong id="dockLineAngle">—</strong></div>
            <div><span>四角视野余量</span><strong id="dockMargin">—</strong></div>
            <div><span>机械间隙 / 标定</span><strong id="dockGapState">—</strong></div>
            <div><span>观测年龄</span><strong id="dockAge">未识别</strong></div>
            <div><span>当前 v / w</span><strong id="dockCommand">—</strong></div>
          </div>
          <p id="dockEntryDelta" class="hint">等待有效标签观测</p>
          <button id="dockSamplePose" class="compact-button" type="button" disabled>停车采样（只读）</button>
          <p id="dockSampleResult" class="hint" role="status">记录 5 个不同观测；不启动识别或车辆，不保存参数。</p>
          <details class="dock-diagnostics">
            <summary>高级诊断与影子预测</summary>
            <p id="dockShadow" class="hint">影子控制器：未启用</p>
            <p id="dockRuntimeMessage" class="hint"></p>
          </details>
        </div>
        <details class="workbench-card dock-calibration">
          <summary>静态标定 <span class="dock-optional">可选</span>：把相机 z 换算成机械间隙</summary>
          <p id="dockCalNeeds" class="hint">当前配置是否需要标定，见下方状态。</p>
          <p class="hint">按传送带机械间隙控制，或自动任务使用低于 0.15 m 的目标 z，需要静态标定。手动距离调试可为本次测试单独确认未标定近距目标。</p>
          <p class="hint">每个点必须同时满足：车辆停稳、标签与相机接近平行（姿态角 ≤5°）、<b>实测间隙与上一点不同</b>。建议按 80 / 50 / 20 mm 三个位置各测一次；同一间隙重复记录无法拟合 offset。残差超过 12 mm 会判无效，页面会指出残差最大的点。</p>
          <label class="dock-gap-input">实测机械间隙 m<input id="dockGap" type="number" step="0.001" min="0" max="0.30" value="0.080"></label>
          <div class="button-row">
            <button id="dockCalPoint" class="compact-button" type="button">记录当前点</button>
            <button id="dockCalUndo" class="compact-button" type="button">删除最后一点</button>
            <button id="dockCalFit" class="compact-button primary" type="button">保存标定</button>
            <button id="dockCalReset" class="compact-button" type="button">清除标定</button>
          </div>
          <p id="dockCalMessage" class="dock-notice" role="status" aria-live="polite">尚未标定</p>
          <ul id="dockCalPoints" class="dock-points"></ul>
        </details>
      </div>
      <div class="workbench-card dock-settings">
        <div class="dock-card-head"><h3>调试参数</h3><span id="dockRevision" class="hint">未读取</span></div>
        <p class="hint">582 标签建议黑色外边长 100 mm，实际打印尺寸必须与参数一致。轴向距离 z 是相机光心到标签平面的距离，不是车壳间隙；启动距离 ρ 还包含横向分量。</p>
        <div class="button-row dock-presets">
          <button id="dockPresetSafe" class="compact-button" type="button">保守跑通</button>
          <button id="dockPresetNear" class="compact-button" type="button" disabled>近距对接（需标定）</button>
        </div>
        <form id="dockForm"><fieldset id="dockFields" disabled></fieldset>
          <div class="button-row">
            <button id="dockSave" class="compact-button primary" type="submit">保存并应用</button>
            <button id="dockReload" class="compact-button" type="button">重新读取</button>
            <button id="dockDefaults" class="compact-button" type="button">填入默认草稿</button>
          </div>
        </form>
        <p id="dockMessage" class="dock-notice" role="status" aria-live="polite">等待参数</p>
        <details><summary>参数与能力说明</summary>
          <p>手动调试前进时按横向偏差纠偏，法线角度供观察。到目标距离后停车复核横向和角度。</p>
          <p>启动距离 1.00 m 指相机到标签的三维距离 ρ，不是允许 1 m 横向误差。横向、角度、稳定时间分别可配；放大阈值不能绕过视野和扫掠条件。</p>
          <p>目标距离软件可表达至 0.05 m，但 0.15 m 以下必须完成近距标定并通过现场验证；默认 20 mm / 3° 只代表跑通阈值，不代表输送带精度已达标。</p>
          <p>雷达停车距离以雷达为基准，须覆盖外壳与输送带突出部分；只检查前方 ±40°，不能代替现场净空确认。</p>
          <p>检测器沿用原始图像与 rectified=true；镜头畸变非零时测距精度须另行验证。每次运行会记录配置、入口判定与终态，可导出最近一次报告。</p>
        </details>
      </div>
    </div>
    <section class="conveyor-workbench" id="conveyorWorkbench" aria-labelledby="conveyorTitle">
      <div class="conveyor-head">
        <div class="conveyor-head-title">
          <h3 id="conveyorTitle">传送带调试</h3>
          <span id="conveyorState" class="conveyor-state" role="status" aria-live="polite">读取中</span>
        </div>
        <span id="conveyorInterlock" class="hint"></span>
      </div>
      <div class="conveyor-manual" role="group" aria-labelledby="conveyorManualTitle">
        <span id="conveyorManualTitle" class="conveyor-group-label">手动脉冲</span>
        <label class="conveyor-field">时长
          <input id="conveyorManualSeconds" type="number" min="0.1" max="60" step="0.1" value="3" inputmode="decimal" aria-describedby="conveyorManualHint">
          <span class="conveyor-field-unit">秒</span>
        </label>
        <button id="conveyorBackward" class="compact-button" type="button" title="DO6">反转</button>
        <button id="conveyorStop" class="compact-button danger" type="button">停止（优先）</button>
        <button id="conveyorForward" class="compact-button" type="button" title="DO7">正转</button>
      </div>
      <p id="conveyorManualHint" class="hint">手动动作 0.1–60 秒，到时自动停止；停止请求优先于启动，并在自动任务中终止传送带流程、禁止倒车。</p>
      <div class="conveyor-manual" role="group" aria-label="状态灯测试">
        <span class="conveyor-group-label">状态灯测试（2 秒）</span>
        <button id="conveyorGreenLamp" class="compact-button" type="button" disabled>绿灯 DO4</button>
        <button id="conveyorRedLamp" class="compact-button" type="button" disabled>红灯 DO5</button>
      </div>
      <div class="conveyor-editor-head">
        <div>
          <strong id="conveyorEditorTitle">精停后自动执行</strong>
          <span id="conveyorEditorMeta" class="hint">尚未读取</span>
        </div>
        <div class="button-row">
          <button id="conveyorAdd" class="compact-button" type="button">添加步骤</button>
        </div>
      </div>
      <p class="hint">精停停车确认后按顺序执行；全部步骤完成且输出确认停止后才允许倒车。单步 0.1–60 秒、最多 20 步、总计不超过 600 秒。DO6（反转）和 DO7（正转）没有角度反馈，只支持按秒计时。</p>
      <div class="conveyor-table" role="group" aria-label="传送带步骤列表">
        <div class="conveyor-table-head" aria-hidden="true">
          <span>序号</span><span>动作</span><span>时长</span><span>单位</span><span>排序 / 删除</span>
        </div>
        <ol id="conveyorSteps" class="conveyor-steps"></ol>
      </div>
      <p id="conveyorEmpty" class="conveyor-empty" hidden>当前没有步骤：精停停车确认后会跳过传送带流程，直接开始倒车。删除全部步骤并保存也是有效配置。</p>
      <div class="conveyor-actions">
        <button id="conveyorSave" class="compact-button primary" type="button">保存并应用</button>
        <button id="conveyorReload" class="compact-button" type="button">重新读取</button>
        <span id="conveyorMessage" role="status" aria-live="polite"></span>
      </div>
    </section>`;
  const $ = (id) => root.querySelector(`#${id}`);
  const api = (path, method = "GET", body) => window.s100Api(path, { method, body });
  let fields = null, groups = [], saved = null, runtime = null, dirty = false, pending = null;
  let targetRequest = null, targetSignature = "", appliedTarget = null;
  let revision = null, robot = {}, online = false, polling = false, busy = false;
  let lastResponseAt = 0, startPending = null, frameStamp = null, frozen = false;
  let frameOverlay = null;
  let stopReport = null, poseCapture = null;
  // The conveyor editor keeps four things apart on purpose (plan 123 C03/C12):
  // the last server-acknowledged config, the local draft, the live controller
  // status and the in-flight save/action state.  A status refresh may only
  // touch the third one; it must never rebuild the editor DOM around the
  // user's caret, open select menu or half-typed number.
  const CONVEYOR_MAX_STEPS = 20;
  const CONVEYOR_MIN_SECONDS = 0.1;
  const CONVEYOR_MAX_SECONDS = 60;
  const CONVEYOR_MAX_TOTAL_SECONDS = 600;
  const CONVEYOR_MANUAL_MIN_SECONDS = 0.1;
  const CONVEYOR_MANUAL_MAX_SECONDS = 60;
  const CONVEYOR_STATUS_STALE_MS = 2500;
  const CONVEYOR_ACTION_TIMEOUT_MS = 6000;
  const CONVEYOR_STEP_ACTIONS = [["backward", "反转"], ["stop", "停止"], ["forward", "正转"]];
  let conveyorStatus = {};
  let conveyorStatusAt = 0;
  let conveyorSaved = { steps: [] };
  let conveyorDraft = [];
  let conveyorRowSeq = 0;
  let conveyorRows = new Map();
  let conveyorSaving = false;
  let conveyorActionBusy = false;
  let conveyorSaveSeq = 0;
  let conveyorRequestSeq = 0;
  let conveyorPendingOp = null;
  let conveyorNotice = { text: "", error: false };
  let cameraTimer = null, cameraRequest = null, cameraUrl = null, cameraEpoch = 0;
  const page = root.closest("[data-app-panel]");
  const visible = () => !root.hidden && !page?.hidden && !document.hidden;
  const role = () => window.S100_AUTH?.role || "viewer";
  const admin = () => role() === "admin";
  const operator = () => ["admin", "operator"].includes(role());
  // One reason line: save/start/rejection feedback.  The start-blocked
  // explanation lives in the folded preparation details, not as another
  // permanent notice.
  const say = (text, error = false) => {
    const reason = $("dockReason");
    reason.textContent = text || "";
    reason.hidden = !text;
    reason.dataset.error = error ? "1" : "";
  };
  const OUTCOMES = { docked: "达标", stopped: "已停止", rejected: "未启动", canceled: "已取消", fault: "故障" };
  const PHASES = { idle: "观察中", preparing: "准备检查中", waiting: "等待标签", centering: "回中接近中", approaching: "低速对接中", settling: "稳定确认中", stopping: "停车确认中", docked: "达标", stopped: "已停止", rejected: "未启动", fault: "故障", retreating: "视觉倒退退出中", returned: "已回到交接参考" };
  const fmt = (value, digits, unit) => (typeof value === "number" && Number.isFinite(value)) ? `${value.toFixed(digits)}${unit || ""}` : "—";

  function entryAxes(sample, config, errors) {
    const angle = errors?.yaw_deg?.error ?? (sample?.yaw_deg - config?.target_yaw_deg);
    return [
      ["偏航", Math.abs(((angle + 180) % 360 + 360) % 360 - 180), config?.entry_max_yaw_deg, 1, "°"],
      ["横向", Math.abs(errors?.lateral?.error ?? (sample?.lateral - config?.target_lateral)) * 100, config?.entry_max_lateral * 100, 1, " cm"],
      ["距离", sample?.range ?? Math.hypot(sample?.distance, sample?.lateral), config?.entry_max_range, 3, " m"],
    ];
  }

  function axisDetails(axes) {
    return axes.filter(([, measured]) => Number.isFinite(measured)).map(([label, measured, limit, digits, unit]) => {
      const value = `${label} ${fmt(measured, digits, unit)}`;
      if (!Number.isFinite(limit)) return value;
      return `${value} / ${fmt(limit, digits, unit)}${measured > limit ? "（超限）" : ""}`;
    }).join("；");
  }

  function renderStopDetail(result) {
    const detail = $("dockStopDetail");
    detail.hidden = result?.code !== "OUTSIDE_ENTRY" || Boolean(runtime?.active)
      || Boolean(result?.control?.line_detail);
    if (detail.hidden) return;
    const runId = result.run_id;
    if (!stopReport || stopReport.id !== runId) stopReport = { id: runId, attempts: 0, pending: false, data: null };
    const lookup = stopReport;
    if (runId && visible() && online && !lookup.pending && !lookup.data && lookup.attempts < 3) {
      lookup.pending = true;
      lookup.attempts++;
      api("/api/v1/docking/report").then((report) => {
        if (stopReport !== lookup || runtime?.result?.run_id !== runId || report?.run_id !== runId) return;
        lookup.data = report;
        renderStopDetail(runtime.result);
      }).catch(() => {}).finally(() => { lookup.pending = false; });
    }
    const report = lookup.data;
    const sample = report?.final_observation || result.final_observation;
    const axes = result.arrival?.axes;
    const observed = axes?.yaw_deg;
    const angle = Number.isFinite(observed?.measured) && Number.isFinite(observed?.target)
      ? `实测 ${fmt(observed.measured, 1, "°")}，目标 ${fmt(observed.target, 1, "°")}；` : "";
    const checks = axisDetails(entryAxes(sample, report?.config, axes));
    const jumped = (report?.events || []).some((event) => event.terminal_pose_control?.quality === "orientation_jump_wait");
    detail.textContent = `本次停车：${angle}${checks || "未记录偏差"}${report?.config ? "" : "（本次阈值未读取）"}${jumped ? "。运行中另记录到视觉角度跳变暂停。" : ""}`;
  }

  function canSamplePose() {
    return visible() && online && ["IDLE", "DOCKED"].includes(robot.state)
      && !robot.teleop_claimed && !runtime?.active && !startPending;
  }

  function renderPoseCapture() {
    const allowed = canSamplePose();
    $("dockSamplePose").disabled = !allowed || Boolean(poseCapture);
    if (!poseCapture) return;
    const output = $("dockSampleResult");
    const capture = poseCapture;
    if (!allowed || capture.revision !== revision || Date.now() > capture.deadline) {
      poseCapture = null;
      $("dockSamplePose").disabled = !allowed;
      output.textContent = !allowed ? "采样中止：车辆不再处于待机，或页面／状态连接已断开。"
        : capture.revision !== revision ? "采样中止：配置版本变化，请重新采样。"
          : `采样超时：仅收到 ${capture.samples.length}/5 个有效观测；请检查标签识别。`;
      return;
    }
    const sample = runtime.sample;
    const stamp = sample?.stamp_str;
    if (!stamp || capture.stamps.has(stamp) || !(sample.age >= 0 && sample.age <= saved.lost_timeout)
        || ![sample.yaw_deg, sample.lateral, sample.distance].every(Number.isFinite)) return;
    capture.stamps.add(stamp);
    capture.samples.push(sample);
    if (capture.samples.length < 5) {
      output.textContent = `正在采样 ${capture.samples.length}/5；保持车辆和标签不动。`;
      return;
    }
    const span = (field, scale, digits, unit) => {
      const values = capture.samples.map((item) => item[field] * scale);
      return `${fmt(Math.min(...values), digits)} 至 ${fmt(Math.max(...values), digits, unit)}`;
    };
    const yawOver = capture.samples.filter((item) => entryAxes(item, saved)[0][1] > saved.entry_max_yaw_deg).length;
    output.textContent = `5 个观测：实测偏航 ${span("yaw_deg", 1, 1, "°")}（目标 ${fmt(saved.target_yaw_deg, 1, "°")}，${yawOver}/5 超出运行角差上限）；横向 ${span("lateral", 100, 1, " cm")}；轴向距离 ${span("distance", 100, 1, " cm")}。仅统计网页取得的样本。`;
    poseCapture = null;
    $("dockSamplePose").disabled = false;
  }

  function manualNearAvailable(entry) {
    return entry.blockers?.length === 1 && entry.blockers[0].code === "TARGET_NEAR_UNVALIDATED"
      && entry.blockers[0].manual_near_override === true;
  }

  function startBlockedReason(idle, entry, active) {
    if (!online) return "控制器状态失联，暂不可开始";
    if (!operator()) return "当前账号只有只读权限，不能开始测试";
    if (busy) return "正在提交上一个请求，请稍候";
    if (targetRequest) return "等待应用所选码头";
    if (pending) return "参数正在保存，等“参数已保存并应用”后再开始";
    if (active) return "测试正在进行中，请先停止";
    if (startPending) return "启动请求已提交，等待控制器接收（不要重复点击）";
    if (!["TOPOLOGY", "LEGACY_NAV"].includes(robot.mode)) return `当前模式 ${robot.mode}，请先切换到拓扑模式`;
    if (!idle) return `车辆不空闲（${robot.estop_active ? "急停锁定" : robot.teleop_claimed ? "手动驾驶占用" : robot.state}）`;
    if (dirty) return "有未保存的参数修改，请先保存并等待生效";
    if (!entry.can_start && !(manualNearAvailable(entry) && $("dockNearOverride").checked)) {
      return `入口条件不满足：${entry.blockers?.[0]?.message || "等待传感器"}`;
    }
    if (!$("dockConfirm").checked) return "请先勾选“已核对标签尺寸、相机方向、外壳与传送带净空”的现场确认";
    return "";
  }

  function updateButtons() {
    const idle = ["IDLE", "DOCKED"].includes(robot.state) && !robot.teleop_claimed && !robot.estop_active;
    const entry = runtime?.entry || {};
    const active = Boolean(runtime?.active);
    const near = online && idle && operator() && !active && !dirty && !pending && manualNearAvailable(entry);
    $("dockNearOverrideRow").hidden = !near;
    if (!near) $("dockNearOverride").checked = false;
    const edit = online && idle && admin() && !pending && !busy && !active;
    const bound = Boolean(runtime?.debug_dock_id);
    $("dockTarget").disabled = !online || !idle || !operator() || active || busy || Boolean(pending) || Boolean(targetRequest);
    $("dockFields").disabled = !edit || bound;
    for (const id of ["dockSave", "dockDefaults", "dockPresetSafe", "dockCameraStart", "dockDetectorStart", "dockDetectorStop", "dockCalPoint", "dockCalUndo", "dockCalFit", "dockCalReset"]) $(id).disabled = !edit;
    const calibrated = runtime?.calibration?.status === "valid";
    $("dockPresetNear").disabled = !edit || !calibrated;
    if (bound) {
      for (const id of ["dockSave", "dockDefaults", "dockPresetSafe", "dockPresetNear", "dockCalPoint", "dockCalUndo", "dockCalFit", "dockCalReset"]) $(id).disabled = true;
    }
    $("dockReload").disabled = !online || Boolean(pending) || busy;
    $("dockExport").disabled = !online;
    const reason = startBlockedReason(idle, entry, active);
    $("dockStart").disabled = Boolean(reason);
    $("dockStart").title = reason || "点击后仍会由控制线程复核全部条件";
    const readiness = $("dockReadiness");
    readiness.textContent = reason
      ? `开始按钮不可用：${reason}`
      : "已满足启动条件；点击后会再次复核，车辆才会运动";
    readiness.dataset.blocked = reason ? "1" : "";
    $("dockPrepSummary").textContent = reason
      ? "启动条件与现场确认（当前不可开始）"
      : "启动条件与现场确认（可开始）";
    $("dockCancel").disabled = !operator();
  }

  function buildFields(specs, groupList) {
    fields = specs; groups = groupList || [];
    const container = $("dockFields");
    container.replaceChildren();
    const ordered = [...groups.filter((g) => g.id === "final"), ...groups.filter((g) => g.id !== "final")];
    const targetLabels = { target_distance: "到位时相机到标签距离 z", target_lateral: "到位时标签横向位置（右为正）", target_yaw_deg: "到位时标签法线角度" };
    for (const group of ordered) {
      const section = document.createElement("section");
      section.className = "dock-group";
      if (group.id === "final") section.id = "dockMechanicalTargets";
      if (group.id === "line_v2") section.id = "dockV2Power";
      const title = document.createElement("h4"); title.textContent = group.id === "final" ? "机械到位目标（相机测量）" : group.label;
      const grid = document.createElement("div"); grid.className = "dock-grid";
      for (const [key, spec] of Object.entries(specs)) {
        if (spec.group !== group.id) continue;
        const label = document.createElement("label");
        const name = targetLabels[key] || spec.label;
        label.textContent = spec.unit ? `${name}（${spec.unit}）` : name;
        const input = document.createElement("input");
        Object.assign(input, { type: "number", name: key, min: spec.min, max: spec.max, step: spec.step, required: true });
        input.title = `范围 ${spec.min} ～ ${spec.max}；建议调节步长 ${spec.step}`;
        label.append(input); grid.append(label);
      }
      section.append(title, grid);
      if (group.id === "line_v2") {
        const note = document.createElement("p");
        note.className = "hint";
        note.textContent = "余程从视觉到位目标起算。远段按可用距离提前减速，进入近段后按近段限速。V2 转向仍使用横向转向增益和最高角速度。";
        section.append(note);
      }
      container.append(section);
    }
  }

  function fill(config) {
    for (const key of Object.keys(fields)) $("dockFields").querySelector(`[name="${key}"]`).value = config[key];
  }
  function formValue() {
    return Object.fromEntries(Object.keys(fields).map((key) => [key, Number($("dockFields").querySelector(`[name="${key}"]`).value)]));
  }

  function blockerText(blocker) {
    let text = blocker.message || blocker.code || "未满足条件";
    if (typeof blocker.measured === "number" && typeof blocker.limit === "number") {
      text += `（实测 ${fmt(blocker.measured, 3, blocker.unit === "m" ? " m" : blocker.unit === "°" ? "°" : "")}，允许 ${fmt(blocker.limit, 3)}${blocker.excess ? `，超出 ${fmt(blocker.excess, 3)}` : ""}）`;
    }
    return text;
  }

  function renderEntry() {
    const entry = runtime?.entry;
    const list = $("dockBlockers"); list.replaceChildren();
    if (entry) {
      for (const blocker of entry.blockers || []) {
        const item = document.createElement("li"); item.className = "is-block";
        item.textContent = `✕ ${blockerText(blocker)}`; list.append(item);
      }
      for (const warning of entry.warnings || []) {
        const item = document.createElement("li"); item.className = "is-warn";
        item.textContent = `! ${warning.message || warning.code}`; list.append(item);
      }
      if (!(entry.blockers || []).length && !(entry.warnings || []).length) {
        const item = document.createElement("li"); item.className = "is-ok";
        item.textContent = "✓ 已识别，满足启动条件"; list.append(item);
      }
    }
  }

  function renderResult() {
    const result = runtime?.result;
    renderStopDetail(result);
    if (!result) { $("dockResult").hidden = true; return; }
    const outcome = OUTCOMES[result.outcome] || result.outcome || "结果";
    $("dockResult").hidden = false;
    $("dockResult").dataset.outcome = result.outcome || "";
    $("dockResult").textContent = `${outcome}：${result.message || ""}${result.code ? `（${result.code}）` : ""}${result.stop_confirmed === false ? " · 停车尚未确认" : ""}`;
  }

  function renderPhase() {
    const active = Boolean(runtime?.active);
    const result = runtime?.result;
    let phase = runtime?.phase || "idle";
    if (!active && result?.outcome) phase = result.outcome === "docked" ? "docked" : (result.outcome === "rejected" ? "rejected" : phase);
    $("dockPhase").textContent = PHASES[phase] || runtime?.phase_label || "观察中";
    $("dockPhase").dataset.phase = phase;
    const retreat = runtime?.retreat;
    $("dockStateMessage").textContent = retreat
      ? `同一任务视觉倒退退出中：参考距离 ${fmt(retreat.reference?.distance, 3, " m")}，横向 ${fmt(retreat.reference?.lateral, 3, " m")}；本模式后方不探测。`
      : (runtime?.message || "打开页面只观察，不会运动");
  }

  function renderMetrics() {
    const r = runtime || {}, c = (r.active ? r.config : saved) || {}, s = r.sample;
    const fresh = Boolean(online && s && s.age <= (c.lost_timeout ?? 0.3));
    const targetZ = r.reference?.target_z ?? c.target_distance;
    $("dockRange").textContent = fresh ? `${fmt(s.range, 3, " m")} / ≤ ${fmt(c.entry_max_range, 2, " m")}` : "—";
    $("dockDistance").textContent = fresh ? `${fmt(s.distance, 3, " m")} / ${(s.distance - targetZ >= 0 ? "+" : "")}${fmt(s.distance - targetZ, 3)}` : "—";
    $("dockLateral").textContent = fresh ? `${fmt(s.lateral, 3, " m")} / ${fmt(c.target_lateral, 3)}` : "—";
    $("dockYaw").textContent = fresh ? `${fmt(s.yaw_deg, 1, "°")} / ${fmt(c.target_yaw_deg, 1)}` : "—";
    const lineMode = (r.run?.forward_strategy ?? $("dockStrategy").value) === "line_v2";
    const line = fresh ? r.line_entry : null;
    $("dockLineLateralRow").hidden = $("dockLineAngleRow").hidden = !lineMode;
    $("dockLineLateral").textContent = line
      ? `${fmt(Math.abs(line.lateral_error_m) * 100, 2, " cm")} / ${fmt(line.lateral_limit_m * 100, 2, " cm")}${line.lateral_exceeded ? " · 超限" : ""}` : "—";
    $("dockLineAngle").textContent = line
      ? `${fmt(Math.abs(line.correction_rad) * 180 / Math.PI, 2, "°")} / ${fmt(line.correction_limit_rad * 180 / Math.PI, 2, "°")}${line.correction_exceeded ? " · 超限" : ""}` : "—";
    $("dockEntryDelta").textContent = fresh ? `按已保存参数估算运行偏差：${axisDetails(entryAxes(s, c))}。偏航和横向按实测与目标的差计算，不代表启动许可。` : "等待有效标签观测";
    $("dockMargin").textContent = fresh && typeof s.margin === "number" ? `${(s.margin * 100).toFixed(1)}%` : (fresh ? "无角点" : "—");
    const calibration = r.calibration || {}, model = calibration.model || {};
    const statusLabel = { valid: "有效", stale: "需重标", invalid: "无效", none: "未标定" }[calibration.status] || "未标定";
    const gap = (calibration.status === "valid" && fresh && typeof model.offset_m === "number") ? (s.distance - model.offset_m) : null;
    $("dockGapState").textContent = `${gap === null ? "—" : `${gap.toFixed(3)} m`} / ${statusLabel}`;
    $("dockAge").textContent = !online ? "状态失联" : s ? `${Math.round(s.age * 1000)} ms${fresh ? " · 有效" : " · 已失效"}` : "未识别";
    const command = r.run?.command;
    const v2 = r.run?.terminal_pose_control;
    const segment = v2?.line_phase === "far" ? "远段" : v2?.line_phase === "near" ? "近段" : "";
    $("dockCommand").textContent = command ? `${fmt(command[0], 3)} m/s / ${fmt(command[1], 3)} rad/s${segment ? " · " + segment : ""}` : "—";
    const shadow = r.controller;
    const SHADOW_REASONS = { NO_FEASIBLE_CANDIDATE: "无满足视野/包络的候选", CANNOT_ALIGN_BEFORE_TARGET: "到达目标距离仍无法对齐，需要重新摆位", INVALID_OBSERVATION: "观测无效", COMPUTE_BUDGET: "计算超预算，已停用" };
    if (!shadow) $("dockShadow").textContent = "影子控制器：未运行（不驱动车辆）";
    else if (shadow.solution) $("dockShadow").textContent = `影子控制器：v=${fmt(shadow.v, 3)} w=${fmt(shadow.w, 3)}，预测 z=${fmt(shadow.predicted?.distance, 3)} 横向=${fmt(shadow.predicted?.lateral, 3)}${shadow.elapsed_ms ? `，${shadow.elapsed_ms} ms` : ""}；仅预测，不驱动`;
    else $("dockShadow").textContent = `影子控制器：${SHADOW_REASONS[shadow.reason] || shadow.reason}；仅预测，不驱动`;
    $("dockRuntimeMessage").textContent = r.message || "";
  }

  function renderCalibration() {
    const calibration = runtime?.calibration || {};
    const status = calibration.status || "none";
    const targetZ = runtime?.reference?.target_z ?? saved?.target_distance ?? 0.4;
    const gapMode = (saved?.target_gap ?? 0) > 0;
    const needed = gapMode || targetZ < 0.15;
    $("dockCalNeeds").textContent = needed
      ? `当前配置需要有效标定：${gapMode ? "使用目标间隙模式" : `目标 z=${targetZ.toFixed(3)} m < 0.15 m`}。`
      : `当前按目标 z=${targetZ.toFixed(3)} m 停靠，不需要标定；标定无效不会阻止“开始精停测试”。`;
    const lines = { none: "尚未标定（可选）", valid: "标定有效", stale: "配置已改变（标签尺寸/相机偏置），需要重新标定", invalid: "标定记录无效，可按下面提示复查" };
    $("dockCalMessage").textContent = calibration.message || calibration.error || lines[status] || lines.none;
    const list = $("dockCalPoints"); list.replaceChildren();
    const model = calibration.model || {};
    const residuals = new Map((model.points || []).map((point, index) => [index, point]));
    (calibration.points || []).forEach((point, index) => {
      const item = document.createElement("li");
      let text = `${index + 1}. 间隙 ${fmt(point.gap_m, 3, " m")} · z ${fmt(point.z_m, 3, " m")}`;
      const fitted = residuals.get(index);
      if (fitted && typeof fitted.residual_m === "number") {
        text += ` · offset ${fmt(fitted.offset_m, 3, " m")} · 残差 ${(fitted.residual_m * 1000).toFixed(1)} mm`;
        if (model.worst_point === index) { text += " ← 残差最大"; item.className = "is-block"; }
      }
      item.textContent = text;
      list.append(item);
    });
    if ((calibration.points || []).length && !model.points) list.append(Object.assign(document.createElement("li"), { textContent: "点已记录，尚未“保存标定”拟合。" }));
  }

  function renderRuntime() {
    renderPhase(); renderResult(); renderEntry(); renderMetrics(); renderCalibration();
    renderPoseCapture();
    const cam = runtime?.camera || {}, detector = runtime?.detector || {};
    $("dockSensorInfo").textContent = `相机：${runtime?.camera_fresh ? `${cam.width}×${cam.height} · ${cam.frame}` : "未就绪"}；检测器：${runtime?.detector_fresh ? `ID ${detector.marker_id} / ${Math.round(detector.marker_size * 1000)} mm` : "等待参数"}${runtime?.detector_owned ? " · 本页启动" : ""}。${cam.distortion_nonzero ? "检测到非零畸变，精度须另行标定。" : ""}`;
    drawOverlay();
    updateButtons();
  }

  function imageRect() {
    const img = $("dockImage"), rect = img.getBoundingClientRect();
    const nw = img.naturalWidth, nh = img.naturalHeight;
    if (!nw || !nh || !rect.width || !rect.height) return null;
    const scale = Math.min(rect.width / nw, rect.height / nh);
    return { left: (rect.width - nw * scale) / 2, top: (rect.height - nh * scale) / 2, scale, nw, nh, width: rect.width, height: rect.height };
  }

  function drawOverlay() {
    const canvas = $("dockOverlay"), img = $("dockImage");
    const overlay = frameOverlay, reference = runtime?.reference;
    if (!online || !overlay || $("dockImage").hidden) {
      canvas.hidden = true;
      if (!online) $("dockSync").textContent = "控制器状态失联；叠加已隐藏";
      else if (frozen) $("dockSync").textContent = "画面冻结；叠加随冻结画面一起停止更新";
      else if (!overlay) $("dockSync").textContent = "本帧没有同 stamp 的检测结果：标签可能未被检出或检测较慢，已隐藏框（不会把旧框画在新画面上）";
      return;
    }
    const geom = imageRect();
    if (!geom) { canvas.hidden = true; return; }
    const dpr = window.devicePixelRatio || 1;
    canvas.hidden = false;
    canvas.width = Math.round(geom.width * dpr); canvas.height = Math.round(geom.height * dpr);
    canvas.style.width = `${geom.width}px`; canvas.style.height = `${geom.height}px`;
    const ctx = canvas.getContext ? canvas.getContext("2d") : null;
    if (!ctx) { canvas.hidden = true; return; }
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    ctx.clearRect(0, 0, geom.width, geom.height);
    const map = (x, y) => [geom.left + x * geom.scale, geom.top + y * geom.scale];
    if (reference) {
      const band = reference.band * geom.nw;
      const [bx] = map(reference.u, reference.v || 0);
      ctx.fillStyle = "rgba(120,220,170,0.14)";
      ctx.fillRect(bx - band * geom.scale, geom.top, band * geom.scale * 2, geom.height - geom.top);
      ctx.strokeStyle = "rgba(120,220,170,0.85)"; ctx.lineWidth = 1;
      ctx.beginPath(); ctx.moveTo(bx, geom.top); ctx.lineTo(bx, geom.height); ctx.stroke();
    }
    const corners = (overlay.corners || []).map(([x, y]) => map(x, y));
    const tag = (text, x, y) => {
      ctx.font = "12px system-ui, sans-serif";
      const width = ctx.measureText(text).width + 10;
      ctx.fillStyle = "rgba(10,24,17,0.72)";
      ctx.fillRect(x, y - 12, width, 18);
      ctx.fillStyle = "#eaf7ef";
      ctx.fillText(text, x + 5, y + 2);
    };
    if (corners.length === 4) {
      ctx.beginPath(); ctx.moveTo(...corners[0]);
      for (const point of corners.slice(1)) ctx.lineTo(...point);
      ctx.closePath();
      ctx.strokeStyle = "#63d69b"; ctx.lineWidth = 2; ctx.stroke();
      ctx.fillStyle = "rgba(99,214,155,0.14)"; ctx.fill();
      const cx = corners.reduce((sum, p) => sum + p[0], 0) / 4;
      const cy = corners.reduce((sum, p) => sum + p[1], 0) / 4;
      ctx.beginPath(); ctx.arc(cx, cy, 3, 0, Math.PI * 2); ctx.fillStyle = "#63d69b"; ctx.fill();
      const marginText = typeof overlay.margin === "number" ? ` · ${(overlay.margin * 100).toFixed(0)}% 余量` : "";
      tag(`ID ${runtime.detector?.marker_id ?? "?"}${marginText}`, 8, 18);
    }
    const latErr = (overlay.lateral ?? 0) - (saved?.target_lateral ?? 0);
    const hint = Math.abs(latErr) < 0.01 ? "居中" : (latErr > 0 ? "标签偏右：需向右修正" : "标签偏左：需向左修正");
    tag(hint, 8, geom.height - 8);
    $("dockSync").textContent = `叠加与画面同一帧（stamp ${frameStamp} · z=${fmt(overlay.distance, 3, " m")}）`;
  }

  // ---- conveyor editor: draft, validation and keyed row reconciliation ----
  function conveyorRowProblem(row) {
    // Keep the raw draft untouched; only the check normalizes a decimal comma.
    const text = String(row.seconds ?? "").trim();
    const normalized = text.replace(/[，,]/g, ".");
    if (text === "") return "请输入秒数";
    const value = Number(normalized);
    if (!Number.isFinite(value)) return "秒数必须是数字";
    if (value < CONVEYOR_MIN_SECONDS || value > CONVEYOR_MAX_SECONDS)
      return `单步 ${CONVEYOR_MIN_SECONDS}–${CONVEYOR_MAX_SECONDS} 秒`;
    return "";
  }

  function conveyorSecondsValue(row) {
    return Number(String(row.seconds ?? "").trim().replace(/[，,]/g, "."));
  }

  function conveyorProblems() {
    const problems = [];
    if (conveyorDraft.length > CONVEYOR_MAX_STEPS)
      problems.push(`最多 ${CONVEYOR_MAX_STEPS} 步`);
    let total = 0;
    conveyorDraft.forEach((row, index) => {
      const problem = conveyorRowProblem(row);
      if (problem) problems.push(`第 ${index + 1} 步：${problem}`);
      else total += conveyorSecondsValue(row);
    });
    if (total > CONVEYOR_MAX_TOTAL_SECONDS)
      problems.push(`总时长不能超过 ${CONVEYOR_MAX_TOTAL_SECONDS} 秒（当前 ${total.toFixed(1)} 秒）`);
    return problems;
  }

  const conveyorDraftSignature = () => JSON.stringify(
    conveyorDraft.map((row) => [row.action, String(row.seconds ?? "").trim()]));
  const conveyorSavedSignature = () => JSON.stringify(
    (conveyorSaved.steps || []).map((step) => [step.action, String(step.value)]));
  const conveyorIsDirty = () => conveyorDraftSignature() !== conveyorSavedSignature();

  function conveyorRowsFrom(config) {
    return ((config && config.steps) || []).map((step) => ({
      key: `c${++conveyorRowSeq}`,
      action: step.action,
      seconds: String(step.value),
    }));
  }

  function conveyorModel(key) {
    return conveyorDraft.find((row) => row.key === key) || null;
  }

  function setConveyorNotice(text, error = false) {
    conveyorNotice = { text: text || "", error: Boolean(error) };
  }

  function conveyorStatusStale() {
    return !conveyorStatusAt || Date.now() - conveyorStatusAt > CONVEYOR_STATUS_STALE_MS;
  }

  function conveyorIdle() {
    return ["IDLE", "DOCKED"].includes(robot.state)
      && !robot.estop_active && !robot.teleop_claimed;
  }

  function conveyorTaskActive() {
    return Boolean((conveyorStatus.task || {}).active);
  }

  function conveyorEditable() {
    return admin() && conveyorIdle() && !conveyorTaskActive() && !conveyorSaving;
  }

  function createConveyorRow(model) {
    const item = document.createElement("li");
    item.className = "conveyor-step";
    item.dataset.key = model.key;
    const number = document.createElement("span");
    number.className = "conveyor-step-number";
    const actionCell = document.createElement("label");
    actionCell.className = "conveyor-cell conveyor-cell-action";
    const actionLabel = document.createElement("span");
    actionLabel.className = "conveyor-cell-label";
    actionLabel.textContent = "动作";
    const action = document.createElement("select");
    for (const [value, label] of CONVEYOR_STEP_ACTIONS) {
      const option = document.createElement("option");
      option.value = value;
      option.textContent = label;
      action.append(option);
    }
    actionCell.append(actionLabel, action);
    const amountCell = document.createElement("label");
    amountCell.className = "conveyor-cell conveyor-cell-amount";
    const amountLabel = document.createElement("span");
    amountLabel.className = "conveyor-cell-label";
    amountLabel.textContent = "时长（秒）";
    const amount = document.createElement("input");
    // A text input with a decimal keypad, not ``type=number``: the draft must
    // keep exactly what the operator typed (including an empty or ``3.``
    // intermediate value) and must keep the caret/selection across refreshes.
    // Browser number inputs sanitize the value and forbid selection, which is
    // what made the old editor silently rewrite half-typed values.
    amount.type = "text";
    amount.inputMode = "decimal";
    amount.autocomplete = "off";
    amount.spellcheck = false;
    amount.setAttribute("inputmode", "decimal");
    amountCell.append(amountLabel, amount);
    const unitCell = document.createElement("label");
    unitCell.className = "conveyor-cell conveyor-cell-unit";
    const unitLabel = document.createElement("span");
    unitLabel.className = "conveyor-cell-label";
    unitLabel.textContent = "单位";
    const unit = document.createElement("select");
    const secondsOption = document.createElement("option");
    secondsOption.value = "seconds";
    secondsOption.textContent = "秒";
    unit.append(secondsOption);
    const degreesOption = document.createElement("option");
    degreesOption.value = "degrees";
    degreesOption.textContent = "度（无角度反馈）";
    degreesOption.disabled = true;
    unit.append(degreesOption);
    unit.value = "seconds";
    unit.disabled = true;
    unitCell.append(unitLabel, unit);
    const tools = document.createElement("div");
    tools.className = "conveyor-step-tools";
    const buttons = {};
    for (const [name, label, title, delta] of [
      ["up", "↑", "上移", -1], ["down", "↓", "下移", 1], ["remove", "移除", "删除步骤", 0],
    ]) {
      const button = document.createElement("button");
      button.type = "button";
      button.className = "compact-button";
      button.textContent = label;
      button.title = title;
      button.dataset.role = name;
      button.addEventListener("click", () => {
        const index = conveyorDraft.findIndex((row) => row.key === model.key);
        if (index < 0) return;
        if (delta === 0) {
          conveyorDraft.splice(index, 1);
        } else {
          const target = index + delta;
          if (target < 0 || target >= conveyorDraft.length) return;
          [conveyorDraft[index], conveyorDraft[target]] = [conveyorDraft[target], conveyorDraft[index]];
        }
        setConveyorNotice("");
        renderConveyor();
      });
      buttons[name] = button;
      tools.append(button);
    }
    const error = document.createElement("span");
    error.className = "conveyor-step-error";
    error.hidden = true;
    // ``input`` (not ``change``) so an empty or half-typed value stays a draft
    // string, is never coerced to 0 and immediately explains itself inline.
    action.addEventListener("change", () => {
      const row = conveyorModel(model.key);
      if (!row) return;
      row.action = action.value;
      setConveyorNotice("");
      renderConveyor();
    });
    amount.addEventListener("input", () => {
      const row = conveyorModel(model.key);
      if (!row) return;
      row.seconds = amount.value;
      setConveyorNotice("");
      renderConveyor();
    });
    item.append(number, actionCell, amountCell, unitCell, tools, error);
    return { element: item, number, action, amount, unit, error, buttons };
  }

  function updateConveyorRow(entry, row, index) {
    const label = String(index + 1);
    if (entry.number.textContent !== label) entry.number.textContent = label;
    if (entry.action.value !== row.action) entry.action.value = row.action;
    // Never write into a focused field: that is what used to destroy the
    // caret/selection of a number the operator was still typing.
    const text = String(row.seconds ?? "");
    if (document.activeElement !== entry.amount && entry.amount.value !== text)
      entry.amount.value = text;
    const editable = conveyorEditable();
    entry.action.disabled = !editable;
    entry.amount.disabled = !editable;
    entry.buttons.up.disabled = !editable || index === 0;
    entry.buttons.down.disabled = !editable || index === conveyorDraft.length - 1;
    entry.buttons.remove.disabled = !editable;
    entry.action.setAttribute("aria-label", `第 ${label} 步动作`);
    entry.amount.setAttribute("aria-label", `第 ${label} 步时长（秒）`);
    const problem = conveyorRowProblem(row);
    entry.element.classList.toggle("is-invalid", Boolean(problem));
    entry.amount.setAttribute("aria-invalid", problem ? "true" : "false");
    entry.error.hidden = !problem;
    if (problem) entry.error.textContent = problem;
  }

  function syncConveyorEditor() {
    const list = $("conveyorSteps");
    const wanted = new Set(conveyorDraft.map((row) => row.key));
    for (const [key, entry] of [...conveyorRows]) {
      if (!wanted.has(key)) {
        entry.element.remove();
        conveyorRows.delete(key);
      }
    }
    conveyorDraft.forEach((row, index) => {
      let entry = conveyorRows.get(row.key);
      if (!entry) {
        entry = createConveyorRow(row);
        conveyorRows.set(row.key, entry);
      }
      const current = list.children[index] || null;
      if (entry.element !== current) list.insertBefore(entry.element, current);
      updateConveyorRow(entry, row, index);
    });
    $("conveyorEmpty").hidden = conveyorDraft.length > 0;
  }

  // ---- conveyor: live status (status only, no editor DOM) -----------------
  function resolveConveyorOperation() {
    if (!conveyorPendingOp) return;
    const isStop = conveyorPendingOp.action === "stop";
    const operations = Array.isArray(conveyorStatus.operations) ? conveyorStatus.operations : [];
    const found = operations.find((item) => item.operation_id === conveyorPendingOp.id);
    if (found) {
      const actionLabel = { forward: "正转", backward: "反转", stop: "停止" }[found.action] || "动作";
      if (found.state === "rejected" || found.state === "failed") {
        setConveyorNotice(`${actionLabel}被拒绝：${found.message || "控制器拒绝"}`, true);
        conveyorPendingOp = null;
      } else if (found.state === "done") {
        setConveyorNotice(`${actionLabel}完成：${found.message || "输出已停止"}`);
        conveyorPendingOp = null;
      } else {
        setConveyorNotice(`${actionLabel}执行中：${found.message || "等待输出停止"}`);
      }
      return;
    }
    if (Date.now() - conveyorPendingOp.at > CONVEYOR_ACTION_TIMEOUT_MS) {
      setConveyorNotice(isStop
        ? "停止结果未知：请核对输出状态；急停仍可用。"
        : "动作结果未知：请核对输出状态；停止按钮始终可用。", true);
      conveyorPendingOp = null;
    } else {
      setConveyorNotice(isStop
        ? "停止请求已提交（优先执行），等待控制器确认……"
        : "动作已提交，等待控制器执行……");
    }
  }

  function renderConveyorStatus() {
    const state = conveyorStatus || {};
    const available = Boolean(state.available);
    const stale = conveyorStatusStale();
    const taskRun = state.task || {};
    const idle = conveyorIdle();
    const manualActive = Boolean(state.manual_active);
    if (!available) $("conveyorState").textContent = state.reason || "GPIO 不可用";
    else if (stale) $("conveyorState").textContent = "状态未知（读取超时）";
    else if (taskRun.active) $("conveyorState").textContent = `自动任务执行中 ${taskRun.index}/${taskRun.count}`;
    else if (manualActive) $("conveyorState").textContent = "手动动作运行中";
    else $("conveyorState").textContent = "空闲（GPIO 可用）";
    // The permission line is not the capability line: a failed or stale read
    // must never keep claiming "interlock passed" (plan 123 D4).
    $("conveyorInterlock").textContent = stale || !available
      ? "" : (state.interlock ? "互锁：" + state.interlock : "底盘静止互锁已通过");
    $("conveyorInterlock").dataset.blocked = state.interlock ? "1" : "";
    const manualBlocked = !operator() || !available || stale || !idle
      || Boolean(state.interlock) || Boolean(taskRun.active);
    for (const id of ["conveyorForward", "conveyorBackward"])
      $(id).disabled = manualBlocked;
    $("conveyorStop").disabled = !operator();
    for (const id of ["conveyorGreenLamp", "conveyorRedLamp"])
      $(id).disabled = !operator() || stale || !state.lamp_test_available;
    $("conveyorManualSeconds").disabled = manualBlocked;
    const editable = conveyorEditable();
    const problems = conveyorProblems();
    let dirty = false;
    try { dirty = conveyorIsDirty(); } catch { dirty = true; }
    $("conveyorAdd").disabled = !editable || conveyorDraft.length >= CONVEYOR_MAX_STEPS;
    $("conveyorSave").disabled = !editable || !dirty || conveyorSaving || problems.length > 0;
    $("conveyorReload").disabled = conveyorSaving
      || Boolean(taskRun.active) || !admin();
    const total = conveyorDraft.reduce((sum, row) => {
      const problem = conveyorRowProblem(row);
      return problem ? sum : sum + conveyorSecondsValue(row);
    }, 0);
    $("conveyorEditorMeta").textContent = `${dirty ? "有未保存修改" : "已保存"}`
      + ` · ${conveyorDraft.length} 步 · 共 ${total.toFixed(1)} 秒`
      + (conveyorSaving ? " · 保存中……" : "")
      + (problems.length && dirty ? ` · ${problems[0]}` : "");
    resolveConveyorOperation();
    $("conveyorMessage").textContent = conveyorNotice.text;
    $("conveyorMessage").dataset.error = conveyorNotice.error ? "1" : "";
    $("conveyorMessage").dataset.state = conveyorSaving ? "saving"
      : (conveyorNotice.error ? "error" : (conveyorNotice.text ? "ok" : ""));
  }

  function renderConveyor() {
    renderConveyorStatus();
    syncConveyorEditor();
  }

  async function refreshConveyor() {
    const sequence = ++conveyorRequestSeq;
    try {
      const data = await api("/api/v1/conveyor/task");
      // A slow GET must never overwrite a newer draft or a newer response.
      if (sequence !== conveyorRequestSeq) return;
      conveyorStatus = data.conveyor || {};
      conveyorStatusAt = Date.now();
      const server = data.config || { steps: [] };
      let dirty = true;
      try { dirty = conveyorIsDirty(); } catch { dirty = true; }
      if (!dirty && !conveyorSaving) {
        const nextSaved = { steps: (server.steps || []).map((step) => ({
          action: step.action, unit: step.unit || "seconds", value: Number(step.value),
        })) };
        const before = conveyorSavedSignature();
        conveyorSaved = nextSaved;
        if (conveyorSavedSignature() !== before || !conveyorRows.size)
          conveyorDraft = conveyorRowsFrom(conveyorSaved);
      }
      renderConveyor();
    } catch (error) {
      if (sequence !== conveyorRequestSeq) return;
      conveyorStatus = { available: false, reason: `读取失败：${error.message}` };
      conveyorStatusAt = 0;
      renderConveyorStatus();
    }
  }

  async function refresh(force = false) {
    if (polling || (!visible() && !force)) return;
    polling = true;
    try {
      const data = await api("/api/v1/docking");
      await refreshConveyor();
      lastResponseAt = Date.now();
      if (!fields) buildFields(data.fields, data.groups);
      runtime = data.runtime;
      const target = runtime?.debug_dock_id || "";
      const docks = data.docks || [];
      const signature = JSON.stringify(docks);
      if (targetSignature !== signature) {
        targetSignature = signature;
        const choices = docks.map(dock => {
          const option = new Option(dock.label || dock.id, dock.id);
          option.disabled = !dock.ready;
          if (!dock.ready) option.textContent += "（未绑定）";
          else if (dock.profile_id) option.textContent += ` · ${dock.profile_id} r${dock.profile_revision}`;
          return option;
        });
        $("dockTarget").replaceChildren(new Option("手动参数", ""), ...choices);
      }
      if (targetRequest) {
        const operation = runtime?.operation;
        const acknowledged = targetRequest.requestId && operation?.id === targetRequest.requestId;
        if (acknowledged || Date.now() > targetRequest.until) {
          if (acknowledged && operation.state === "applied" && target === targetRequest.id) {
            dirty = false;
          } else {
            say((acknowledged && operation.message) || "未确认码头选择，请重试。", true);
          }
          targetRequest = null;
        }
      }
      if (!targetRequest) {
        $("dockTarget").value = target;
        if (appliedTarget !== target) {
          if (target) {
            $("dockStrategy").value = docks.find(dock => dock.id === target)?.strategy === "line_v2" ? "line_v2" : "";
          }
          $("dockConfirm").checked = $("dockNearOverride").checked = false;
          appliedTarget = target;
        }
      }
      saved = target && runtime?.config ? runtime.config : data.config;
      revision = target ? runtime.revision : data.revision;
      $("dockMechanicalSaved").textContent = `已保存：标签 ${saved.marker_id} · 距离 ${fmt(saved.target_distance, 3, " m")} · 横向 ${fmt(saved.target_lateral, 4, " m")} · 角度 ${fmt(saved.target_yaw_deg, 1, "°")}，距离容差 ±${fmt(saved.distance_tolerance * 1000, 1, " mm")}。`;
      robot = data.robot || robot;
      online = Boolean(runtime && data.runtime_fresh);
      if (!dirty && !pending) fill(saved);
      if (pending && data.last_request === pending.id) {
        pending = null;
        if (data.error) {
          $("dockMessage").textContent = `应用失败：${data.error}`;
          say(`应用失败：${data.error}`, true);
        } else {
          dirty = false; fill(saved);
          $("dockMessage").textContent = "参数已保存并应用";
          say("参数已保存并应用。用于自动任务时，请在地图与任务中选择码头，重新绑定当前已保存精停配置并重新预览；ID／尺寸变更后需重启标签识别。");
        }
      } else if (pending && Date.now() - pending.at > 6000) {
        pending = null; dirty = true;
        $("dockMessage").textContent = "尚未收到应用确认，请重新读取核对";
        say("尚未收到应用确认，请重新读取核对；不要重复开始测试。", true);
      }
      if (startPending && runtime?.result && !runtime.active) startPending = null;
      if (startPending) {
        const op = runtime?.operation;
        if (op && op.id === startPending.id) {
          if (op.state === "rejected") say(`启动被拒绝：${op.message}`, true);
          else say(`请求已提交：${op.message || op.state}；请观察车辆与状态`);
        } else if (Date.now() - startPending.at > 6000) {
          say("启动结果未知：禁止重复启动；停止按钮始终可用。", true);
          startPending = null;
        }
      }
      $("dockRevision").textContent = target
        ? `码头 ${target} · 绑定版本 ${revision}`
        : `已应用版本 ${revision}${dirty ? " · 有未保存修改" : ""}`;
      if (data.error) say(data.error, true);
      else if (!dirty && !pending && !$("dockReason").textContent) {
        say("参数已读取，打开页面不会启动车辆。");
      }
    } catch (error) { online = false; say(`读取失败：${error.message}`, true); }
    finally { polling = false; renderRuntime(); renderConveyor(); }
  }

  function clearImage() {
    $("dockImage").hidden = true; $("dockImage").removeAttribute("src");
    if (cameraUrl) URL.revokeObjectURL(cameraUrl);
    cameraUrl = null;
  }
  function stopPreview() {
    cameraEpoch++; clearTimeout(cameraTimer); cameraRequest?.abort(); cameraRequest = null;
    clearImage(); frameStamp = null; frameOverlay = null; $("dockOverlay").hidden = true;
    $("dockCameraHint").hidden = false; $("dockCameraHint").textContent = "预览已暂停";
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
      if (!frozen) {
        frameStamp = response.headers?.get?.("X-Frame-Stamp") || null;
        let overlay = null;
        try { overlay = JSON.parse(response.headers?.get?.("X-Frame-Overlay") || "null"); } catch { overlay = null; }
        frameOverlay = overlay;
        clearImage(); cameraUrl = URL.createObjectURL(blob);
        $("dockImage").src = cameraUrl; $("dockImage").hidden = false; $("dockCameraHint").hidden = true;
      }
      drawOverlay();
    } catch (error) {
      if (epoch !== cameraEpoch) return;
      if (!frozen) {
        clearImage(); frameStamp = null; frameOverlay = null; $("dockCameraHint").hidden = false;
        $("dockCameraHint").textContent = error.name === "AbortError" ? "画面超时，正在重试" : error.message;
        $("dockOverlay").hidden = true;
      }
    } finally {
      clearTimeout(timeout);
      if (epoch === cameraEpoch) cameraTimer = setTimeout(() => preview(epoch), 250);
    }
  }
  function syncVisibility() {
    stopPreview();
    $("dockNearOverride").checked = false;
    updateButtons();
    renderPoseCapture();
    if (visible()) { refresh(); if ($("dockPreview").checked) preview(cameraEpoch); }
  }
  async function action(path, body, text) {
    busy = true; updateButtons();
    try { await api(path, "POST", body); say(text || "命令已提交，请查看状态是否生效。"); }
    catch (error) { say(error.message, true); }
    finally { busy = false; updateButtons(); refresh(); }
  }

  $("dockFindTarget").addEventListener("click", () => {
    const section = $("dockMechanicalTargets");
    if (!section) return;
    section.scrollIntoView({ behavior: "smooth", block: "center" });
    section.querySelector('[name="target_distance"]')?.focus({ preventScroll: true });
  });
  $("dockFields").addEventListener("input", () => {
    dirty = true; $("dockConfirm").checked = false; say("有未保存修改，请先保存并等待生效。"); updateButtons();
  });
  $("dockForm").addEventListener("submit", async (event) => {
    event.preventDefault(); if (!$("dockForm").reportValidity() || busy || pending) return;
    busy = true; updateButtons();
    try {
      const data = await api("/api/v1/docking/config", "PUT", formValue());
      pending = { id: data.request_id, at: Date.now() }; $("dockConfirm").checked = false;
      $("dockMessage").textContent = "等待控制线程确认……";
      say("已提交参数，等待控制线程确认……");
    } catch (error) { say(error.message, true); }
    finally { busy = false; updateButtons(); refresh(); }
  });
  function preset(values) {
    for (const [key, value] of Object.entries(values)) {
      const input = $("dockFields").querySelector(`[name="${key}"]`);
      if (input) input.value = value;
    }
    dirty = true; $("dockConfirm").checked = false; say("已填入预设，尚未保存。"); updateButtons();
  }
  $("dockPresetSafe").addEventListener("click", () => preset({ max_linear: .02, final_max_linear: .005, min_linear: .005, entry_max_lateral: .15, entry_max_yaw_deg: 15, entry_stable_seconds: .8, target_distance: .40, distance_tolerance: .03, stable_seconds: 1.2 }));
  $("dockPresetNear").addEventListener("click", () => {
    if (runtime?.calibration?.status !== "valid") { say("近距预设需要有效标定，请先完成静态标定。"); return; }
    preset({ target_distance: .10, target_gap: .02, distance_tolerance: .01, final_max_linear: .005, min_linear: .005, final_zone: .08, fov_margin: .08, max_linear: .02 });
  });
  $("dockDefaults").addEventListener("click", () => {
    fill(Object.fromEntries(Object.entries(fields).map(([k, v]) => [k, v.default])));
    dirty = true; $("dockConfirm").checked = false; say("已填入默认草稿，尚未保存。"); updateButtons();
  });
  $("dockReload").addEventListener("click", () => {
    if (dirty && !window.confirm("放弃本页未保存修改，重新读取板卡参数？")) return;
    dirty = false; $("dockConfirm").checked = false; refresh(true);
  });
  $("dockConfirm").addEventListener("change", () => { updateButtons(); });
  $("dockTarget").addEventListener("change", async () => {
    const id = $("dockTarget").value;
    if (dirty && !window.confirm("放弃未保存的修改并切换码头？")) {
      $("dockTarget").value = runtime?.debug_dock_id || "";
      return;
    }
    $("dockConfirm").checked = $("dockNearOverride").checked = false;
    targetRequest = { id, until: Date.now() + 6000 };
    updateButtons();
    try {
      const response = await api("/api/v1/docking/target", "POST", { dock_id: id });
      if (targetRequest) targetRequest.requestId = response.request_id;
    } catch (error) {
      targetRequest = null;
      $("dockTarget").value = runtime?.debug_dock_id || "";
      say(error.message, true);
    }
    refresh();
  });
  $("dockNearOverride").addEventListener("change", () => { updateButtons(); });
  $("dockStrategy").addEventListener("change", renderMetrics);
  $("dockCameraStart").addEventListener("click", () => action("/api/modules/camera/start"));
  $("dockDetectorStart").addEventListener("click", () => {
    if (dirty || pending) return say("请先保存参数并等待应用，再启动标签识别。");
    action("/api/v1/docking/detector/start");
  });
  $("dockDetectorStop").addEventListener("click", () => action("/api/v1/docking/detector/stop"));
  $("dockCalPoint").addEventListener("click", () => action("/api/v1/docking/calibration/point", { gap_m: Number($("dockGap").value) }, "标定点已提交。"));
  $("dockCalUndo").addEventListener("click", () => action("/api/v1/docking/calibration/remove", undefined, "删除最后一点请求已提交。"));
  $("dockCalFit").addEventListener("click", () => action("/api/v1/docking/calibration/fit", undefined, "标定保存请求已提交。"));
  $("dockCalReset").addEventListener("click", () => {
    if (!window.confirm("清除全部标定点与标定模型？")) return;
    action("/api/v1/docking/calibration/reset", undefined, "清除请求已提交。");
  });
  $("dockStart").addEventListener("click", async () => {
    if ($("dockStart").disabled) return;
    const allowUncalibratedNear = $("dockNearOverride").checked;
    $("dockNearOverride").checked = false;
    $("dockConfirm").checked = false;
    busy = true; updateButtons();
    try {
      const body = { confirm_motion: true, revision };
      if ($("dockStrategy").value) body.strategy = $("dockStrategy").value;
      if (runtime?.debug_dock_id) body.dock_id = runtime.debug_dock_id;
      if (allowUncalibratedNear) body.allow_uncalibrated_near = true;
      const data = await api("/api/v1/docking/start", "POST", body);
      startPending = { id: data.request_id || data.operation_id, at: Date.now() };
      say("启动请求已提交，准备检查中；车辆未确认前不会前进。");
    } catch (error) { say(`未启动：${error.message}`, true); }
    finally { busy = false; updateButtons(); refresh(); }
  });
  $("dockExport").addEventListener("click", async () => {
    // Plan 72 §6.1 C: keep the saved-config export; it is the same record the
    // runtime wrote, never a page-side reconstruction.
    try {
      const response = await fetch("/api/v1/docking/report", { credentials: "same-origin" });
      if (!response.ok) {
        let detail = `${response.status}`;
        try { const payload = await response.json(); detail = payload.message || payload.code || detail; } catch { /* keep status */ }
        throw new Error(detail);
      }
      const record = await response.json();
      const blob = new Blob([JSON.stringify(record, null, 2)], { type: "application/json" });
      const url = URL.createObjectURL(blob);
      const link = document.createElement("a");
      link.href = url;
      link.download = `docking-run-${record.run_id || Date.now()}.json`;
      link.click();
      setTimeout(() => URL.revokeObjectURL(url), 1000);
      say("已导出最近一次精停记录。");
    } catch (error) {
      say(`导出失败：${error.message}`, true);
    }
  });
  $("dockCancel").addEventListener("click", () => action("/api/tasks/cancel", undefined, "停止请求已提交。"));
  $("dockEstop").addEventListener("click", () => action("/api/emergency-stop", undefined, "急停请求已提交。"));
  $("conveyorAdd").addEventListener("click", () => {
    if (conveyorDraft.length >= CONVEYOR_MAX_STEPS) return;
    conveyorDraft.push({ key: `c${++conveyorRowSeq}`, action: "backward", seconds: "1" });
    setConveyorNotice("");
    renderConveyor();
  });
  $("conveyorSave").addEventListener("click", async () => {
    if (conveyorSaving || !admin() || !conveyorIsDirty()) return;
    const problems = conveyorProblems();
    if (problems.length) { setConveyorNotice(problems[0], true); renderConveyorStatus(); return; }
    const body = { steps: conveyorDraft.map((row) => ({
      action: row.action, unit: "seconds", value: conveyorSecondsValue(row),
    })) };
    const sequence = ++conveyorSaveSeq;
    conveyorSaving = true;
    setConveyorNotice("正在保存……");
    renderConveyor();
    try {
      const data = await api("/api/v1/conveyor/task", "PUT", body);
      if (sequence !== conveyorSaveSeq) return;
      conveyorSaved = { steps: (data.config?.steps || []).map((step) => ({
        action: step.action, unit: step.unit || "seconds", value: Number(step.value),
      })) };
      // The editor is frozen while saving, so adopting the normalized config
      // cannot drop a newer edit; it keeps the draft text identical to disk.
      conveyorDraft = conveyorRowsFrom(conveyorSaved);
      setConveyorNotice("已保存并应用到之后启动的精停任务。");
    } catch (error) {
      if (sequence !== conveyorSaveSeq) return;
      // Keep the draft exactly as typed; only the saved version must not move.
      setConveyorNotice(`保存失败：${error.message}（草稿已保留）`, true);
    } finally {
      if (sequence === conveyorSaveSeq) conveyorSaving = false;
      renderConveyor();
    }
  });
  $("conveyorReload").addEventListener("click", async () => {
    let dirty = true;
    try { dirty = conveyorIsDirty(); } catch { dirty = true; }
    if (dirty && !window.confirm("放弃未保存的传送带任务修改？")) return;
    conveyorDraft = conveyorRowsFrom(conveyorSaved);
    setConveyorNotice("");
    conveyorRequestSeq += 1;
    renderConveyor();
    await refreshConveyor();
  });
  for (const [id, color] of [["conveyorGreenLamp", "green"], ["conveyorRedLamp", "red"]]) {
    $(id).addEventListener("click", async () => {
      try {
        await api("/api/v1/conveyor/lamp-test", "POST", { color });
        setConveyorNotice("状态灯测试请求已提交。");
      } catch (error) {
        setConveyorNotice(`操作失败：${error.message}`, true);
      }
      renderConveyorStatus();
    });
  }
  for (const [id, actionName] of [["conveyorBackward", "backward"], ["conveyorForward", "forward"], ["conveyorStop", "stop"]]) {
    $(id).addEventListener("click", async () => {
      if (conveyorActionBusy) return;
      let seconds = null;
      if (actionName !== "stop") {
        seconds = Number($("conveyorManualSeconds").value);
        if (!Number.isFinite(seconds)
            || seconds < CONVEYOR_MANUAL_MIN_SECONDS
            || seconds > CONVEYOR_MANUAL_MAX_SECONDS) {
          setConveyorNotice(`手动时长必须在 ${CONVEYOR_MANUAL_MIN_SECONDS}–${CONVEYOR_MANUAL_MAX_SECONDS} 秒之间`, true);
          renderConveyorStatus();
          return;
        }
      }
      conveyorActionBusy = true;
      renderConveyorStatus();
      try {
        const body = actionName === "stop" ? { action: "stop" } : { action: actionName, seconds };
        const data = await api("/api/v1/conveyor/manual", "POST", body);
        conveyorPendingOp = { id: data.operation_id || data.request_id, action: actionName, at: Date.now() };
        setConveyorNotice(actionName === "stop"
          ? "停止请求已提交（优先执行）。"
          : "手动动作已提交，等待控制器执行……");
        await refreshConveyor();
      } catch (error) {
        setConveyorNotice(`操作失败：${error.message}`, true);
      } finally {
        conveyorActionBusy = false;
        renderConveyorStatus();
      }
    });
  }
  $("dockPreview").addEventListener("change", syncVisibility);
  $("dockSamplePose").addEventListener("click", () => {
    if (!canSamplePose() || poseCapture) return;
    const previous = runtime?.sample?.stamp_str;
    poseCapture = { revision, deadline: Date.now() + 8000, stamps: new Set(previous ? [previous] : []), samples: [] };
    $("dockSampleResult").textContent = "正在采样 0/5；保持车辆和标签不动。";
    renderPoseCapture();
    refresh();
  });
  $("dockFreeze").addEventListener("change", () => {
    frozen = $("dockFreeze").checked; $("dockFrozenBadge").hidden = !frozen;
    if (!frozen) syncVisibility();
  });
  window.addEventListener("s100:page", syncVisibility);
  window.addEventListener("s100:workbench-tab", syncVisibility);
  document.addEventListener("visibilitychange", syncVisibility);
  window.addEventListener("resize", () => drawOverlay());
  $("dockImage").addEventListener("load", () => drawOverlay());
  window.addEventListener("s100:auth", () => { updateButtons(); refresh(); });
  window.addEventListener("s100:status-update", (event) => {
    robot = event.detail.status || {};
    // The pushed snapshot carries the conveyor block too: adopting it here
    // keeps the belt status fresh without a second request, while the GET
    // below stays the only source of the *saved config*.
    if (robot.conveyor) {
      conveyorStatus = robot.conveyor;
      conveyorStatusAt = Date.now();
    }
    updateButtons();
    renderPoseCapture();
    renderConveyor();
  });
  window.addEventListener("pagehide", stopPreview);
  setInterval(() => {
    if (online && Date.now() - lastResponseAt > 2500) {
      online = false;
      $("dockConfirm").checked = false;
      renderRuntime();
    }
    // A hung request must not leave the conveyor line claiming a capability or
    // an interlock it no longer knows about (plan 123 D4).
    if (conveyorStatusStale()) renderConveyorStatus();
    refresh();
  }, 1000);
  // The page may be opened before this deferred script finishes loading.
  // Reconcile current visibility so that an early click is never lost.
  syncVisibility();
})();
