--- 

+++ 

@@ -18,4 +18,5 @@

         <div class="button-row">
           <label>精停策略 <select id="dockStrategy"><option value="">原精停</option><option value="line_v2">精停 V2 · 直线进站</option></select></label>
+          <label>调试码头 <select id="dockTarget"><option value="">手动参数</option></select></label>
           <button id="dockStart" class="compact-button primary" type="button" disabled>开始精停测试</button>
           <button id="dockCancel" class="compact-button" type="button">停止测试</button>
@@ -27,4 +28,5 @@

       <p id="dockReason" class="dock-reason" role="status" aria-live="assertive" hidden></p>
       <p id="dockResult" class="dock-result" role="status" aria-live="assertive" hidden></p>
+      <p id="dockStopDetail" class="hint" hidden></p>
       <details class="dock-prep" id="dockPrepDetails">
         <summary id="dockPrepSummary">启动条件与现场确认</summary>
@@ -78,4 +80,7 @@

             <div><span>当前 v / w</span><strong id="dockCommand">—</strong></div>
           </div>
+          <p id="dockEntryDelta" class="hint">等待有效标签观测</p>
+          <button id="dockSamplePose" class="compact-button" type="button" disabled>停车采样（只读）</button>
+          <p id="dockSampleResult" class="hint" role="status">记录 5 个不同观测；不启动识别或车辆，不保存参数。</p>
           <details class="dock-diagnostics">
             <summary>高级诊断与影子预测</summary>
@@ -174,7 +179,9 @@

   const api = (path, method = "GET", body) => window.s100Api(path, { method, body });
   let fields = null, groups = [], saved = null, runtime = null, dirty = false, pending = null;
+  let targetRequest = null, targetSignature = "", appliedTarget = null;
   let revision = null, robot = {}, online = false, polling = false, busy = false;
   let lastResponseAt = 0, startPending = null, frameStamp = null, frozen = false;
   let frameOverlay = null;
+  let stopReport = null, poseCapture = null;
   // The conveyor editor keeps four things apart on purpose (plan 123 C03/C12):
   // the last server-acknowledged config, the local draft, the live controller
@@ -222,4 +229,87 @@

   const fmt = (value, digits, unit) => (typeof value === "number" && Number.isFinite(value)) ? `${value.toFixed(digits)}${unit || ""}` : "—";
 
+  function entryAxes(sample, config, errors) {
+    const angle = errors?.yaw_deg?.error ?? (sample?.yaw_deg - config?.target_yaw_deg);
+    return [
+      ["偏航", Math.abs(((angle + 180) % 360 + 360) % 360 - 180), config?.entry_max_yaw_deg, 1, "°"],
+      ["横向", Math.abs(errors?.lateral?.error ?? (sample?.lateral - config?.target_lateral)) * 100, config?.entry_max_lateral * 100, 1, " cm"],
+      ["距离", sample?.range ?? Math.hypot(sample?.distance, sample?.lateral), config?.entry_max_range, 3, " m"],
+    ];
+  }
+
+  function axisDetails(axes) {
+    return axes.filter(([, measured]) => Number.isFinite(measured)).map(([label, measured, limit, digits, unit]) => {
+      const value = `${label} ${fmt(measured, digits, unit)}`;
+      if (!Number.isFinite(limit)) return value;
+      return `${value} / ${fmt(limit, digits, unit)}${measured > limit ? "（超限）" : ""}`;
+    }).join("；");
+  }
+
+  function renderStopDetail(result) {
+    const detail = $("dockStopDetail");
+    detail.hidden = result?.code !== "OUTSIDE_ENTRY" || Boolean(runtime?.active);
+    if (detail.hidden) return;
+    const runId = result.run_id;
+    if (!stopReport || stopReport.id !== runId) stopReport = { id: runId, attempts: 0, pending: false, data: null };
+    const lookup = stopReport;
+    if (runId && visible() && online && !lookup.pending && !lookup.data && lookup.attempts < 3) {
+      lookup.pending = true;
+      lookup.attempts++;
+      api("/api/v1/docking/report").then((report) => {
+        if (stopReport !== lookup || runtime?.result?.run_id !== runId || report?.run_id !== runId) return;
+        lookup.data = report;
+        renderStopDetail(runtime.result);
+      }).catch(() => {}).finally(() => { lookup.pending = false; });
+    }
+    const report = lookup.data;
+    const sample = report?.final_observation || result.final_observation;
+    const axes = result.arrival?.axes;
+    const observed = axes?.yaw_deg;
+    const angle = Number.isFinite(observed?.measured) && Number.isFinite(observed?.target)
+      ? `实测 ${fmt(observed.measured, 1, "°")}，目标 ${fmt(observed.target, 1, "°")}；` : "";
+    const checks = axisDetails(entryAxes(sample, report?.config, axes));
+    const jumped = (report?.events || []).some((event) => event.terminal_pose_control?.quality === "orientation_jump_wait");
+    detail.textContent = `本次停车：${angle}${checks || "未记录偏差"}${report?.config ? "" : "（本次阈值未读取）"}${jumped ? "。运行中另记录到视觉角度跳变暂停。" : ""}`;
+  }
+
+  function canSamplePose() {
+    return visible() && online && ["IDLE", "DOCKED"].includes(robot.state)
+      && !robot.teleop_claimed && !runtime?.active && !startPending;
+  }
+
+  function renderPoseCapture() {
+    const allowed = canSamplePose();
+    $("dockSamplePose").disabled = !allowed || Boolean(poseCapture);
+    if (!poseCapture) return;
+    const output = $("dockSampleResult");
+    const capture = poseCapture;
+    if (!allowed || capture.revision !== revision || Date.now() > capture.deadline) {
+      poseCapture = null;
+      $("dockSamplePose").disabled = !allowed;
+      output.textContent = !allowed ? "采样中止：车辆不再处于待机，或页面／状态连接已断开。"
+        : capture.revision !== revision ? "采样中止：配置版本变化，请重新采样。"
+          : `采样超时：仅收到 ${capture.samples.length}/5 个有效观测；请检查标签识别。`;
+      return;
+    }
+    const sample = runtime.sample;
+    const stamp = sample?.stamp_str;
+    if (!stamp || capture.stamps.has(stamp) || !(sample.age >= 0 && sample.age <= saved.lost_timeout)
+        || ![sample.yaw_deg, sample.lateral, sample.distance].every(Number.isFinite)) return;
+    capture.stamps.add(stamp);
+    capture.samples.push(sample);
+    if (capture.samples.length < 5) {
+      output.textContent = `正在采样 ${capture.samples.length}/5；保持车辆和标签不动。`;
+      return;
+    }
+    const span = (field, scale, digits, unit) => {
+      const values = capture.samples.map((item) => item[field] * scale);
+      return `${fmt(Math.min(...values), digits)} 至 ${fmt(Math.max(...values), digits, unit)}`;
+    };
+    const yawOver = capture.samples.filter((item) => entryAxes(item, saved)[0][1] > saved.entry_max_yaw_deg).length;
+    output.textContent = `5 个观测：实测偏航 ${span("yaw_deg", 1, 1, "°")}（目标 ${fmt(saved.target_yaw_deg, 1, "°")}，${yawOver}/5 超出运行角差上限）；横向 ${span("lateral", 100, 1, " cm")}；轴向距离 ${span("distance", 100, 1, " cm")}。仅统计网页取得的样本。`;
+    poseCapture = null;
+    $("dockSamplePose").disabled = false;
+  }
+
   function manualNearAvailable(entry) {
     return entry.blockers?.length === 1 && entry.blockers[0].code === "TARGET_NEAR_UNVALIDATED"
@@ -231,4 +321,5 @@

     if (!operator()) return "当前账号只有只读权限，不能开始测试";
     if (busy) return "正在提交上一个请求，请稍候";
+    if (targetRequest) return "等待应用所选码头";
     if (pending) return "参数正在保存，等“参数已保存并应用”后再开始";
     if (active) return "测试正在进行中，请先停止";
@@ -252,8 +343,13 @@

     if (!near) $("dockNearOverride").checked = false;
     const edit = online && idle && admin() && !pending && !busy && !active;
-    $("dockFields").disabled = !edit;
+    const bound = Boolean(runtime?.debug_dock_id);
+    $("dockTarget").disabled = !online || !idle || !operator() || active || busy || Boolean(pending) || Boolean(targetRequest);
+    $("dockFields").disabled = !edit || bound;
     for (const id of ["dockSave", "dockDefaults", "dockPresetSafe", "dockCameraStart", "dockDetectorStart", "dockDetectorStop", "dockCalPoint", "dockCalUndo", "dockCalFit", "dockCalReset"]) $(id).disabled = !edit;
     const calibrated = runtime?.calibration?.status === "valid";
     $("dockPresetNear").disabled = !edit || !calibrated;
+    if (bound) {
+      for (const id of ["dockSave", "dockDefaults", "dockPresetSafe", "dockPresetNear", "dockCalPoint", "dockCalUndo", "dockCalFit", "dockCalReset"]) $(id).disabled = true;
+    }
     $("dockReload").disabled = !online || Boolean(pending) || busy;
     $("dockExport").disabled = !online;
@@ -342,4 +438,5 @@

   function renderResult() {
     const result = runtime?.result;
+    renderStopDetail(result);
     if (!result) { $("dockResult").hidden = true; return; }
     const outcome = OUTCOMES[result.outcome] || result.outcome || "结果";
@@ -370,4 +467,5 @@

     $("dockLateral").textContent = fresh ? `${fmt(s.lateral, 3, " m")} / ${fmt(c.target_lateral, 3)}` : "—";
     $("dockYaw").textContent = fresh ? `${fmt(s.yaw_deg, 1, "°")} / ${fmt(c.target_yaw_deg, 1)}` : "—";
+    $("dockEntryDelta").textContent = fresh ? `按已保存参数估算运行偏差：${axisDetails(entryAxes(s, c))}。偏航和横向按实测与目标的差计算，不代表启动许可。` : "等待有效标签观测";
     $("dockMargin").textContent = fresh && typeof s.margin === "number" ? `${(s.margin * 100).toFixed(1)}%` : (fresh ? "无角点" : "—");
     const calibration = r.calibration || {}, model = calibration.model || {};
@@ -418,4 +516,5 @@

   function renderRuntime() {
     renderPhase(); renderResult(); renderEntry(); renderMetrics(); renderCalibration();
+    renderPoseCapture();
     const cam = runtime?.camera || {}, detector = runtime?.detector || {};
     $("dockSensorInfo").textContent = `相机：${runtime?.camera_fresh ? `${cam.width}×${cam.height} · ${cam.frame}` : "未就绪"}；检测器：${runtime?.detector_fresh ? `ID ${detector.marker_id} / ${Math.round(detector.marker_size * 1000)} mm` : "等待参数"}${runtime?.detector_owned ? " · 本页启动" : ""}。${cam.distortion_nonzero ? "检测到非零畸变，精度须另行标定。" : ""}`;
@@ -831,5 +930,42 @@

       lastResponseAt = Date.now();
       if (!fields) buildFields(data.fields, data.groups);
-      saved = data.config; revision = data.revision; runtime = data.runtime;
+      runtime = data.runtime;
+      const target = runtime?.debug_dock_id || "";
+      const docks = data.docks || [];
+      const signature = JSON.stringify(docks);
+      if (targetSignature !== signature) {
+        targetSignature = signature;
+        const choices = docks.map(dock => {
+          const option = new Option(dock.label || dock.id, dock.id);
+          option.disabled = !dock.ready;
+          if (!dock.ready) option.textContent += "（未绑定）";
+          return option;
+        });
+        $("dockTarget").replaceChildren(new Option("手动参数", ""), ...choices);
+      }
+      if (targetRequest) {
+        const operation = runtime?.operation;
+        const acknowledged = targetRequest.requestId && operation?.id === targetRequest.requestId;
+        if (acknowledged || Date.now() > targetRequest.until) {
+          if (acknowledged && operation.state === "applied" && target === targetRequest.id) {
+            dirty = false;
+          } else {
+            say((acknowledged && operation.message) || "未确认码头选择，请重试。", true);
+          }
+          targetRequest = null;
+        }
+      }
+      if (!targetRequest) {
+        $("dockTarget").value = target;
+        if (appliedTarget !== target) {
+          if (target) {
+            $("dockStrategy").value = docks.find(dock => dock.id === target)?.strategy === "line_v2" ? "line_v2" : "";
+          }
+          $("dockConfirm").checked = $("dockNearOverride").checked = false;
+          appliedTarget = target;
+        }
+      }
+      saved = target && runtime?.config ? runtime.config : data.config;
+      revision = target ? runtime.revision : data.revision;
       $("dockMechanicalSaved").textContent = `已保存：距离 ${fmt(saved.target_distance, 3, " m")} · 横向 ${fmt(saved.target_lateral, 4, " m")} · 角度 ${fmt(saved.target_yaw_deg, 1, "°")}；容差 ±${fmt(saved.distance_tolerance * 1000, 1, " mm")}。`;
       robot = data.robot || robot;
@@ -862,5 +998,7 @@

         }
       }
-      $("dockRevision").textContent = `已应用版本 ${revision}${dirty ? " · 有未保存修改" : ""}`;
+      $("dockRevision").textContent = target
+        ? `码头 ${target} · 绑定版本 ${revision}`
+        : `已应用版本 ${revision}${dirty ? " · 有未保存修改" : ""}`;
       if (data.error) say(data.error, true);
       else if (!dirty && !pending && !$("dockReason").textContent) {
@@ -916,4 +1054,5 @@

     $("dockNearOverride").checked = false;
     updateButtons();
+    renderPoseCapture();
     if (visible()) { refresh(); if ($("dockPreview").checked) preview(cameraEpoch); }
   }
@@ -966,4 +1105,23 @@

   });
   $("dockConfirm").addEventListener("change", () => { updateButtons(); });
+  $("dockTarget").addEventListener("change", async () => {
+    const id = $("dockTarget").value;
+    if (dirty && !window.confirm("放弃未保存的修改并切换码头？")) {
+      $("dockTarget").value = runtime?.debug_dock_id || "";
+      return;
+    }
+    $("dockConfirm").checked = $("dockNearOverride").checked = false;
+    targetRequest = { id, until: Date.now() + 6000 };
+    updateButtons();
+    try {
+      const response = await api("/api/v1/docking/target", "POST", { dock_id: id });
+      if (targetRequest) targetRequest.requestId = response.request_id;
+    } catch (error) {
+      targetRequest = null;
+      $("dockTarget").value = runtime?.debug_dock_id || "";
+      say(error.message, true);
+    }
+    refresh();
+  });
   $("dockNearOverride").addEventListener("change", () => { updateButtons(); });
   $("dockCameraStart").addEventListener("click", () => action("/api/modules/camera/start"));
@@ -989,4 +1147,5 @@

       const body = { confirm_motion: true, revision };
       if ($("dockStrategy").value) body.strategy = $("dockStrategy").value;
+      if (runtime?.debug_dock_id) body.dock_id = runtime.debug_dock_id;
       if (allowUncalibratedNear) body.allow_uncalibrated_near = true;
       const data = await api("/api/v1/docking/start", "POST", body);
@@ -1111,4 +1270,12 @@

   }
   $("dockPreview").addEventListener("change", syncVisibility);
+  $("dockSamplePose").addEventListener("click", () => {
+    if (!canSamplePose() || poseCapture) return;
+    const previous = runtime?.sample?.stamp_str;
+    poseCapture = { revision, deadline: Date.now() + 8000, stamps: new Set(previous ? [previous] : []), samples: [] };
+    $("dockSampleResult").textContent = "正在采样 0/5；保持车辆和标签不动。";
+    renderPoseCapture();
+    refresh();
+  });
   $("dockFreeze").addEventListener("change", () => {
     frozen = $("dockFreeze").checked; $("dockFrozenBadge").hidden = !frozen;
@@ -1131,4 +1298,5 @@

     }
     updateButtons();
+    renderPoseCapture();
     renderConveyor();
   });