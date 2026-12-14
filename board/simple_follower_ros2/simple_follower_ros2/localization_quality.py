"""Read-only localization quality at rest. No ROS subscriptions or commands.

The controller hands off immutable message references at the status rate.
Projection, scan matching and scoring run on a single worker, even with no
browser open. One latest observation replaces the previous one; no backlog.
"""

from dataclasses import dataclass
import itertools
import math
import threading
import time

from simple_follower_ros2.map_data import OccupancyGrid
from simple_follower_ros2.visual_tf import project_scan


CHECK_INTERVAL = 10.
MAX_RESULT_AGE = 15.
WINDOW_TIMEOUT = 4.
MIN_FRAMES = 4


@dataclass(frozen=True)
class Observation:
    status: dict
    scan: object
    amcl: object
    amcl_received: float
    initial_stamp: float
    last_motion: float
    amcl_updates: int

    @property
    def session(self):
        s = self.status
        return (s.get('pose_map_id'), s.get('pose_map_revision'),
                s.get('localization_session'), s.get('pose_required_at'),
                s.get('pose_sent_at'), self.initial_stamp)


def _stamp(message):
    stamp = message.header.stamp
    return stamp.sec + stamp.nanosec / 1e9


def _unavailable(obs, now):
    if obs is None or now - obs.status['status_mono'] > .8:
        return '等待站控状态更新'
    s = obs.status
    if not s.get('pose_map_id') or not s.get('map_available'):
        return '等待加载定位地图'
    if not s.get('amcl_available'):
        return '等待 AMCL 定位服务'
    if (not s.get('pose_confirmed') or not obs.initial_stamp
            or s['initial_pose_sent_at'] < s['pose_sent_at']):
        return '请设置初始位姿，等待定位确认'
    if (obs.amcl is None or obs.amcl_received < s['initial_pose_sent_at']
            or obs.amcl.header.frame_id != 'map'
            or _stamp(obs.amcl) < obs.initial_stamp):
        return '等待本次重定位后的 AMCL 更新'
    if not s.get('base_fresh'):
        return '底盘速度数据过期，请检查底盘'
    if now - obs.last_motion < .45:
        return '车辆运动中，停稳后自动检查'
    if not s.get('scan_fresh') or obs.scan is None:
        return '激光数据缺失或过期，请检查雷达'
    if not s.get('tf_fresh'):
        return '定位 TF 不可用或过期，请检查定位服务'
    return ''


def _deviation(amcl):
    covariance = amcl.pose.covariance
    x, y, yaw = (float(covariance[i]) for i in (0, 7, 35))
    if not all(math.isfinite(v) and v >= 0 for v in (x, y, yaw)):
        raise ValueError('AMCL 协方差无效')
    return round(math.sqrt(max(x, y)), 4), round(math.degrees(math.sqrt(yaw)), 3)


def _broad(sigma_m, sigma_deg):
    return sigma_m > .20 or sigma_deg > 10


def _geometry(grid):
    # Import off the control path. MapBuffer is ROS bottom-up, while the
    # geometry input uses PGM row order. Keep the 8-bit array compact.
    import numpy as np
    from simple_follower_ros2.localization_geometry import LocalizationGeometry

    width, height = grid['width'], grid['height']
    shades = np.frombuffer(grid['shades'], np.uint8).reshape(height, width)
    cells = np.full(shades.shape, -1, dtype=np.int8)
    cells[shades == 0] = 100
    cells[shades == 254] = 0
    return LocalizationGeometry(OccupancyGrid(
        width, height, grid['resolution'], grid['origin_x'],
        grid['origin_y'], grid['origin_yaw'], cells[::-1]))


def _score(m, baseline):
    """Keep the measured fit independent of the operator's diagnostic grade."""
    if not m['sufficient'] and not m.get('ambiguous'):
        return 'unknown', None, m['reason']
    jitter = max(m['jitter_m'] / .03, m['jitter_deg'] / 1.5)
    score = round(45 * m['match_ratio']
                  + 25 * max(0., 1 - m['residual_m'] / .10)
                  + 20 * max(0., 1 - m['gain'] / .20)
                  + 10 * max(0., 1 - jitter))
    if jitter >= 1:
        return 'poor', score, '静止时位姿仍在跳变，请等待收敛后复查'
    # A newly seeded AMCL cloud can keep its initial 50 cm / 15° spread
    # indefinitely at rest. Rechecking four scans is not four filter updates.
    if _broad(m['sigma_m'], m['sigma_deg']):
        if m['amcl_updates'] < 2:
            hint = '仅收到初始 AMCL 估计，静止时更新可能暂停。'
            if m.get('ambiguous'):
                hint += '附近有多组相似匹配，请核对点云。'
            elif score < 60 or m['gain'] >= .04:
                hint += '点云有偏移迹象，请核对墙线。'
            return 'converging', score, hint
        return 'poor', score, 'AMCL 更新后位置或角度仍分散，请核对定位'
    if m.get('ambiguous'):
        reason = m['reason']
        if score < 60 or (baseline is not None and baseline - score >= 15):
            reason = '贴合较差且位姿多解，请检查固定墙线和遮挡'
        return 'unknown', score, reason
    shift = math.hypot(m['best_dx_m'], m['best_dy_m'])
    angle = abs(m['best_yaw_deg'])
    if m['gain'] >= .04 and (shift >= .06 or angle >= 2.):
        return 'poor', score, '试算位姿与当前定位偏差较大，请核对点云与固定墙线'
    if score < 60:
        return 'poor', score, '激光地图匹配较差，请检查遮挡并重定位'
    if baseline is not None and baseline - score >= 15:
        return 'fair', score, '较同位基准明显下降，请检查遮挡并重新定位'
    if m['gain'] >= .04 and (shift >= .035 or angle >= 1.):
        return 'fair', score, '局部匹配提示偏移，请复查点云贴合情况'
    if jitter > .5 or m['sigma_m'] > .10 or m['sigma_deg'] > 5:
        return 'fair', score, '定位波动或分散较大，请静止复查'
    if m['confidence'] < .30:
        return 'fair', score, '邻近位姿匹配相近，请核对点云并复查'
    if score < 80:
        return 'fair', score, '激光地图贴合一般，请检查遮挡或重新定位'
    return 'good', score, '静止位姿稳定，激光与地图贴合良好'


class LocalizationQuality:
    def __init__(self, map_buffer, lookup, ros_now, trace, *,
                 clock=time.monotonic, map_tolerance=1.):
        self._map = map_buffer
        self._map_tolerance = map_tolerance
        self._lookup = lookup
        self._ros_now = ros_now
        self._trace = trace
        self._clock = clock
        self._latest = None
        self._result = None
        self._baseline = None
        self._baseline_pose = None
        self._initial_xy = None
        self._amcl_key = None
        self._amcl_stamp = 0.
        self._amcl_updates = 0
        self._session = None
        self._map_seq = None
        self._geometry = None
        self._motion = None
        self._frames = []
        self._pending = None
        self._started = None
        self._retry_at = 0.
        self._manual = threading.Event()
        self._stop = threading.Event()
        self._thread = threading.Thread(
            target=self._run, name='localization-quality', daemon=True)

    def start(self):
        self._thread.start()

    def stop(self):
        self._stop.set()
        if self._thread.is_alive():
            self._thread.join(timeout=1.)

    def observe(self, status, scan, amcl, amcl_received, initial_stamp, last_motion):
        # Count only distinct source stamps observed by diagnostics. Repeated
        # status snapshots and duplicate deliveries cannot advance the count.
        key = (status.get('pose_map_id'), status.get('pose_map_revision'),
               status.get('localization_session'), initial_stamp)
        if key != self._amcl_key:
            self._amcl_key = key
            self._amcl_stamp = 0.
            self._amcl_updates = 0
        if (initial_stamp and amcl and amcl.header.frame_id == 'map'
                and amcl_received >= status['initial_pose_sent_at']):
            stamp = _stamp(amcl)
            if stamp >= initial_stamp and stamp > self._amcl_stamp:
                self._amcl_stamp = stamp
                self._amcl_updates += 1
        self._latest = Observation(status, scan, amcl, amcl_received,
                                   initial_stamp, last_motion, self._amcl_updates)

    def request(self):
        reason = _unavailable(self._latest, self._clock())
        if not reason:
            self._manual.set()
        return reason

    def snapshot(self):
        obs = self._latest
        now = self._clock()
        problem = _unavailable(obs, now)
        empty = dict(level='unknown', score=None, checked_at=None, reason=problem)
        if problem:
            return empty
        # The status and HTTP threads only read fully published results.
        result = self._result
        if self._manual.is_set() or not self._same_place(result, obs):
            return dict(empty, level='checking', reason='正在采集静止激光帧')
        age = now - result[2]
        if age > MAX_RESULT_AGE:
            return dict(empty, reason='定位检查已过期，请重新检查')
        return dict(result[3], age_s=round(age, 2))

    @staticmethod
    def _same_place(result, obs):
        if not result or result[0] != obs.session or result[1] != obs.last_motion:
            return False
        metrics = result[3]['metrics']
        if (result[3]['level'] == 'converging'
                and obs.amcl_updates > metrics['amcl_updates']):
            return False
        pose = result[3]['pose']
        current = obs.status['tf'].get('map_pose')
        if not pose or not current:
            return True
        return (math.dist(pose[:2], current[:2]) <= .025
                and abs(math.remainder(pose[2] - current[2], math.tau)) <= math.radians(1.))

    def _run(self):
        while not self._stop.wait(.1):
            try:
                self.step()
            except Exception as exc:
                # A broken sensor or matcher cannot interrupt the station loop.
                self._frames.clear()
                self._started = None
                self._retry_at = self._clock() + 3.
                self._manual.clear()
                obs = self._latest
                if obs:
                    self._publish(obs, {}, None, '定位检查数据异常，请复查传感器',
                                  error=type(exc).__name__)

    def _sample(self, obs, ros_now):
        # The fused TF may trail the latest scan by more than one 5 Hz
        # status interval. Retain one pending scan until it can be paired.
        scan = self._pending
        if scan is None or ros_now - _stamp(scan) > .6:
            scan = obs.scan
        self._pending = None
        stamp = _stamp(scan)
        if (not scan.header.frame_id or not -.05 <= ros_now - stamp <= .6
                or stamp < obs.initial_stamp
                or stamp < _stamp(obs.amcl) - .001
                or (self._frames and stamp <= self._frames[-1][0])):
            return
        edges = obs.status.get('tf_edges') or {}
        map_stamp = (edges.get('map->odom_combined') or {}).get('stamp')
        body_stamp = (edges.get('odom_combined->base_footprint') or {}).get('stamp')
        # A transform generated *before* initialpose can be stamped in
        # the future. Require the previous correction to have expired.
        if (not map_stamp or not body_stamp
                or map_stamp < obs.initial_stamp + self._map_tolerance
                or not -self._map_tolerance - .1 <= ros_now - map_stamp <= .6
                or not -.05 <= ros_now - body_stamp <= .5):
            return
        if body_stamp + .0001 < stamp:
            self._pending = scan
            return
        try:
            laser = self._lookup(scan.header.frame_id, stamp)
            base = self._lookup('base_footprint', stamp)
        except Exception:
            # The odometry buffer can still be catching up with this scan.
            self._pending = scan
            return
        correction = base['correction_stamp']
        if (correction != laser['correction_stamp']
                or correction < max(obs.initial_stamp + self._map_tolerance, _stamp(obs.amcl))
                or not -self._map_tolerance - .1 <= ros_now - correction <= .6):
            return
        if any(abs(t['stamp'] - stamp) > .001 for t in (laser, base)):
            return
        pose = (base['x'], base['y'], base['yaw'])
        if not all(math.isfinite(v) for v in pose):
            return
        points = project_scan(scan.ranges, scan.angle_min, scan.angle_increment,
                              laser['x'], laser['y'], laser['yaw'],
                              scan.range_min, scan.range_max)
        self._frames.append((stamp, pose, points, ros_now - body_stamp))

    def _measure(self, obs, grid):
        if self._geometry is None:
            self._geometry = _geometry(grid)
        poses = [f[1] for f in self._frames]
        cloud = [point for frame in self._frames for point in frame[2]]
        metrics = self._geometry.evaluate(cloud, poses[-1][:2])
        pairs = list(itertools.combinations(poses, 2))
        sigma, yaw_sigma = _deviation(obs.amcl)
        metrics.update(
            samples=len(poses), sigma_m=sigma, sigma_deg=yaw_sigma,
            amcl_updates=obs.amcl_updates, amcl_stamp=_stamp(obs.amcl),
            amcl_age_s=round(self._clock() - obs.amcl_received, 2),
            tf_age_ms=round(max(f[3] for f in self._frames) * 1000),
            jitter_m=round(max(math.dist(a[:2], b[:2]) for a, b in pairs), 4),
            jitter_deg=round(max(abs(math.degrees(math.remainder(
                a[2] - b[2], math.tau))) for a, b in pairs), 3))
        return metrics, poses[-1]

    def _publish(self, obs, metrics, pose, problem='', **extra):
        now = self._clock()
        baseline = self._baseline
        if pose and self._baseline_pose:
            ref = self._baseline_pose
            if (math.dist(pose[:2], ref[:2]) > .25
                    or abs(math.remainder(pose[2] - ref[2], math.tau)) > math.radians(15)):
                baseline = None
        if problem:
            level, score, reason = 'unknown', None, problem
        else:
            level, fit, reason = _score(metrics, baseline)
            metrics['fit_score'] = fit
            score = None if level in ('converging', 'unknown') else fit
        if score is None:
            baseline = None
        # Anchor to the first paired scan, after the old map TF has expired.
        # A later parked return nearby may be the first reliable measurement.
        if (self._initial_xy is None and pose is not None
                and obs.last_motion <= obs.status['initial_pose_sent_at']):
            self._initial_xy = tuple(pose[:2])
        if (self._baseline is None and level == 'good' and self._initial_xy
                and not obs.status.get('mission_id')
                and math.dist(pose[:2], self._initial_xy) <= .6):
            self._baseline = baseline = score
            self._baseline_pose = tuple(pose)
        result = dict(
            level=level, score=score, reason=reason, checked_at=time.time(),
            baseline_score=baseline,
            delta=None if score is None or baseline is None else score - baseline,
            metrics=metrics, pose=pose, mission_id=obs.status.get('mission_id'),
            map_id=obs.status.get('pose_map_id'), map_revision=obs.status.get('pose_map_revision'),
            initial_pose_stamp=obs.initial_stamp, **extra)
        self._result = (obs.session, obs.last_motion, now, result)
        self._trace('localization_quality', **result)

    def step(self):
        obs = self._latest
        now = self._clock()
        if obs is None:
            return
        grid = self._map.snapshot()
        seq = grid and grid['seq']
        if self._session != obs.session or self._map_seq != seq:
            self._session = obs.session
            self._map_seq = seq
            self._baseline = None
            self._baseline_pose = None
            self._initial_xy = None
            self._geometry = None
            self._result = None
            self._started = None
            self._retry_at = 0.
        if self._motion != obs.last_motion:
            self._motion = obs.last_motion
            self._started = None
            self._result = None
            self._retry_at = 0.
        if _unavailable(obs, now):
            self._started = None
            self._result = None
            self._retry_at = 0.
            self._manual.clear()
            return
        if self._manual.is_set() or (self._result and not self._same_place(self._result, obs)):
            self._manual.clear()
            self._result = None
            self._retry_at = 0.
            self._started = None
        if now < self._retry_at:
            return
        if self._started is None:
            self._frames.clear()
            self._pending = None
            self._started = now
        if grid:
            self._sample(obs, self._ros_now())
        if len(self._frames) >= MIN_FRAMES:
            metrics, pose = self._measure(obs, grid)
            current = self._latest
            if (obs.session == current.session and obs.last_motion == current.last_motion
                    and not _unavailable(current, self._clock())
                    and self._map.snapshot()['seq'] == seq):
                self._publish(obs, metrics, pose)
                self._retry_at = now + CHECK_INTERVAL
            self._started = None
        elif now - self._started >= WINDOW_TIMEOUT:
            reason = ('未收到地图栅格' if not grid else '有效激光帧或同时间 TF 不足，请复查')
            self._publish(obs, {'samples': len(self._frames)}, None, reason)
            self._started = None
            self._retry_at = now + 2.
