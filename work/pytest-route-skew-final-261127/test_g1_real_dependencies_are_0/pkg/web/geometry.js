/* Map-frame geometry for the topology calibration overlay.
 *
 * The laser frame contract is deliberately hard-coded here and covered by
 * test/test_lidar_web_frontend.mjs:
 *
 *   base_link -> laser       xyz=(0.089, 0.001, 0.083)  yaw=0
 *   base_link -> laser_link  xyz=(0.156, 0.000, 0.118)  yaw=pi
 *
 * `/scan` publishes frame_id="laser", so the points must NOT be rotated by
 * 180 degrees.  "laser_link" is only the URDF mesh frame; using it would put
 * the cloud behind the robot.  If the incoming frame is anything else this
 * module refuses to transform, and the UI shows a blocking message instead of
 * silently drawing a wrong cloud.
 */
(function attachGeometry(global) {
  const LASER_X = 0.089;
  const LASER_Y = 0.001;
  const SCAN_FRAME_ID = "laser";
  const URDF_LASER_LINK_FRAME = "laser_link";
  const URDF_LASER_LINK_YAW = Math.PI;

  function finite(value) {
    return typeof value === "number" && Number.isFinite(value);
  }

  function poseIsUsable(pose) {
    return Boolean(pose)
      && finite(pose.x) && finite(pose.y) && finite(pose.yaw)
      && pose.frame_id !== undefined
      && (pose.frame_id === "" || pose.frame_id === "map");
  }

  function frameCheck(scan) {
    const frame = scan && scan.frame_id ? scan.frame_id : SCAN_FRAME_ID;
    if (frame === SCAN_FRAME_ID) return { ok: true, message: "" };
    if (frame === URDF_LASER_LINK_FRAME) {
      return {
        ok: false,
        message: "雷达帧是 laser_link（与 laser 相差 180°），已拒绝绘制",
      };
    }
    return {
      ok: false,
      message: `未知雷达帧 ${frame}，无法安全变换到 map`,
    };
  }

  /**
   * Project one scan into map coordinates.
   *
   * @param {object} scan  {ranges, angle_min, angle_increment, stride,
   *                        range_min, range_max}
   * @param {object} pose  {x, y, yaw}
   * @param {Float32Array|Float64Array} out interleaved x/y buffer
   * @param {object} [options] {step, rangeLimit}
   * @returns {number} number of points written
   */
  function scanPointsToMap(scan, pose, out, options) {
    if (!scan || !scan.ranges || !poseIsUsable(pose)) return 0;
    const settings = options || {};
    const stride = Math.max(1, Number(scan.stride) || 1);
    const step = Math.max(1, Math.round(Number(settings.step) || 1));
    const rangeMin = finite(scan.range_min) ? scan.range_min : 0;
    const rangeMax = finite(scan.range_max) ? scan.range_max : Infinity;
    const rangeLimit = finite(settings.rangeLimit)
      ? Math.min(rangeMax, settings.rangeLimit) : rangeMax;
    const cos = Math.cos(pose.yaw);
    const sin = Math.sin(pose.yaw);
    let count = 0;
    for (let index = 0; index < scan.ranges.length; index += stride * step) {
      const range = scan.ranges[index];
      if (!finite(range) || range < rangeMin || range > rangeLimit) continue;
      const angle = scan.angle_min + index * scan.angle_increment;
      const lx = range * Math.cos(angle) + LASER_X;
      const ly = range * Math.sin(angle) + LASER_Y;
      out[count * 2] = pose.x + cos * lx - sin * ly;
      out[count * 2 + 1] = pose.y + sin * lx + cos * ly;
      count += 1;
    }
    return count;
  }

  function yawFromDrag(startX, startY, endX, endY) {
    return Math.atan2(endY - startY, endX - startX);
  }

  // ---- V3 S1: scan-stamp paired projection ------------------------------
  // When the backend sends a pairing block, the transform below is the one TF
  // reported for THIS scan's stamp.  It already contains the laser mounting
  // offset, so the hard-coded LASER_X/LASER_Y must not be added again.
  function pairedTransform(pairing) {
    if (!pairing || !pairing.available || !pairing.transform) return null;
    const value = pairing.transform.scan_to_map;
    if (!value) return null;
    if (!finite(value.x) || !finite(value.y) || !finite(value.yaw)) return null;
    return { x: value.x, y: value.y, yaw: value.yaw };
  }

  // The body pose TF reported at the scan stamp.  It is fresher than a latched
  // /amcl_pose and it belongs to the same transform chain as the cloud.
  function pairedBodyPose(pairing) {
    const base = pairing && pairing.base;
    if (!base) return null;
    if (!finite(base.x) || !finite(base.y) || !finite(base.yaw)) return null;
    return {
      x: base.x,
      y: base.y,
      yaw: base.yaw,
      frame_id: "map",
      stamp: finite(base.stamp) ? base.stamp : null,
      age_s: finite(base.age_s) ? base.age_s : null,
      source: "tf",
    };
  }

  /**
   * Project a scan with an explicit `map <- scan.frame_id` transform.
   *
   * @param {object} scan {ranges, angle_min, angle_increment, stride, ...}
   * @param {object} transform {x, y, yaw}
   * @param {Float32Array|Float64Array} out interleaved x/y buffer
   * @param {object} [options] {step, rangeLimit}
   * @returns {number} number of points written
   */
  function scanPointsWithTransform(scan, transform, out, options) {
    if (!scan || !scan.ranges || !transform) return 0;
    if (!finite(transform.x) || !finite(transform.y)
        || !finite(transform.yaw)) return 0;
    const settings = options || {};
    const stride = Math.max(1, Number(scan.stride) || 1);
    const step = Math.max(1, Math.round(Number(settings.step) || 1));
    const rangeMin = finite(scan.range_min) ? scan.range_min : 0;
    const rangeMax = finite(scan.range_max) ? scan.range_max : Infinity;
    const rangeLimit = finite(settings.rangeLimit)
      ? Math.min(rangeMax, settings.rangeLimit) : rangeMax;
    const cos = Math.cos(transform.yaw);
    const sin = Math.sin(transform.yaw);
    let count = 0;
    for (let index = 0; index < scan.ranges.length; index += stride * step) {
      const range = scan.ranges[index];
      if (!finite(range) || range < rangeMin || range > rangeLimit) continue;
      const angle = scan.angle_min + index * scan.angle_increment;
      const lx = range * Math.cos(angle);
      const ly = range * Math.sin(angle);
      out[count * 2] = transform.x + cos * lx - sin * ly;
      out[count * 2 + 1] = transform.y + sin * lx + cos * ly;
      count += 1;
    }
    return count;
  }

  // Shift a segment sideways so reciprocal edges (A->B and B->A) do not
  // overlap when drawn on the same canvas.
  function offsetSegment(ax, ay, bx, by, distance) {
    const dx = bx - ax;
    const dy = by - ay;
    const length = Math.hypot(dx, dy);
    if (!length) return { ax, ay, bx, by };
    const nx = -dy / length;
    const ny = dx / length;
    return {
      ax: ax + nx * distance,
      ay: ay + ny * distance,
      bx: bx + nx * distance,
      by: by + ny * distance,
    };
  }

  function pointSegmentDistance(px, py, ax, ay, bx, by) {
    const dx = bx - ax;
    const dy = by - ay;
    const lengthSq = dx * dx + dy * dy;
    if (!lengthSq) return Math.hypot(px - ax, py - ay);
    const ratio = Math.max(0, Math.min(1,
      ((px - ax) * dx + (py - ay) * dy) / lengthSq));
    return Math.hypot(px - (ax + ratio * dx), py - (ay + ratio * dy));
  }

  global.S100Geometry = Object.freeze({
    LASER_X,
    LASER_Y,
    SCAN_FRAME_ID,
    URDF_LASER_LINK_FRAME,
    URDF_LASER_LINK_YAW,
    frameCheck,
    poseIsUsable,
    pairedTransform,
    pairedBodyPose,
    scanPointsToMap,
    scanPointsWithTransform,
    yawFromDrag,
    offsetSegment,
    pointSegmentDistance,
  });
}(typeof globalThis === "undefined" ? window : globalThis));

// plan54 identity probe
