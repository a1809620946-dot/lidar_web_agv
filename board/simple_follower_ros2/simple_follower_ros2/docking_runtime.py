"""ROS-thread adapter for workbench docking commissioning.

The HTTP server only submits commands.  This object is owned by
StationController and is the only place that turns a marker observation into
a docking velocity.  The optional detector child never owns or publishes
vehicle velocity.

Plan 33 (D1/D2/D3):

* every start/refusal goes through :func:`evaluate_docking_entry`, shared with
  the page and the HTTP layer, and the control thread re-evaluates it before
  the first non-zero command;
* the terminal reason is retained until the next explicit request instead of
  decaying back to "仅观察";
* a run snapshots its configuration, keeps a bounded record and stops through
  ``StationController.begin_stop`` (one velocity exit, real stop
  confirmation);
* the run's forward strategy is fixed at creation: the restored early
  ``legacy_lateral_servo_20261112`` proportional servo drives the actual
  velocity, the cubic terminal-pose controller stays in ``docking_debug``
  unchanged as the undo candidate, and the old sampled shadow planner is kept
  outside the live control loop.
"""

from collections import deque
import json
import math
import os
import signal
import subprocess
import threading
import time
import uuid

from geometry_msgs.msg import Twist
from rcl_interfaces.srv import GetParameters
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, CompressedImage

from simple_follower_ros2 import docking_controller, docking_geometry
from simple_follower_ros2.docking_debug import (
    DockingRun, EntryTracker, FIELDS, FORWARD_STRATEGY, LINE_BRAKE, LINE_STRATEGY,
    ORIENTATION_HOLD_MAX_POSITION_SHIFT,
    MIN_STABLE_FRAMES, SCHEMA_VERSION, calibration_config_hash, camera_readiness,
    evaluate_docking_entry, line_entry_metrics, manual_near_entry, migrate_config,
    retreat_config_from_policy, validate_config)
from simple_follower_ros2.waypoint_pilot import scan_has_obstacle
from simple_follower_ros2.path_guidance import brake_bound


PHASE_LABELS = {
    'idle': '观察中',
    'preparing': '准备检查中',
    'waiting': '等待标签',
    'centering': '回中接近中',
    'approaching': '低速对接中',
    'settling': '稳定确认中',
    'stopping': '停车确认中',
    'docked': '达标',
    'stopped': '已停止',
    'rejected': '未启动',
    'fault': '故障',
    'retreating': '视觉倒退退出中',
    'returned': '已回到交接参考',
}

MESSAGES = {
    'idle': '仅观察；点击开始测试才会运动',
    'preparing': '准备检查中：复核传感器、控制权与 IMU 偏置冻结',
    'waiting': '等待新鲜标签或传感器数据，保持停车',
    'centering': '回中接近中',
    'approaching': '低速对接中',
    'settling': '误差达标，正在保持验证',
    'stopping': '停车确认中：等待里程计停稳',
    'docked': '调试精停完成（输送带机械对接精度仍需现场实测）',
    'too_close': '标签距离过近，停止；本阶段不自动倒车',
    'alignment_required': '剩余空间内无法同时满足距离、横向与角度，请退出后重新对准',
    'outside_entry': '偏差超出调试入口范围，已停车',
    'lost': '有效标签或传感器持续丢失，已退出',
    'timeout': '达到单次测试最长时间，已退出',
    'stalled': '接近过程误差长时间无改善，已退出',
}

TERMINAL_PHASES = frozenset((
    'docked', 'too_close', 'alignment_required', 'outside_entry', 'lost',
    'timeout', 'stalled'))

ENTRY_CONFIRM_SECONDS = 2.0
PREPARE_TIMEOUT_SECONDS = 5.0
FOV_RECHECK_SECONDS = 1.2
SHADOW_PERIOD_SECONDS = 0.5
SHADOW_BUDGET_SECONDS = 0.05
RUN_RECORD_LIMIT_BYTES = 512 * 1024

_HEALTH_CODES_REQUIRED_DURING_RUN = frozenset((
    'SETTINGS_ERROR', 'ESTOP', 'TELEOP', 'BASE_UNAVAILABLE',
    'DETECTOR_COUNT', 'DETECTOR_NOT_OWNED', 'DETECTOR_CONFIG',
    'CAMERA_NOT_READY', 'DETECTOR_PARAMS',
    'DETECTOR_MISMATCH', 'FRAME_MISMATCH', 'SIZE_MISMATCH', 'SCAN_STALE',
    'OBSTACLE', 'IMU_NOT_READY', 'IMU_FREEZE_ACK', 'NAV_ACTIVE'))


def _wall():
    return time.time()


class DockingRuntime:
    def __init__(self, node, settings, preview):
        self.node, self.settings, self.preview = node, settings, preview
        # Astra S and Astra Pro report the same default CameraInfo. Only an
        # explicit per-vehicle selection may enable a tape correction.
        self.distance_profile = os.environ.get('S100_DOCK_Z_PROFILE', '').strip()
        self.distance_error = ''
        if self.distance_profile not in ('', docking_geometry.ASTRA_PRO_PROFILE):
            self.distance_error = '未知的精停测距配置，请检查 S100_DOCK_Z_PROFILE'
        self.sample = None
        self.camera = {}
        self.camera_time = 0.
        self.detector = {}
        self.detector_time = 0.
        self.future = None
        self.polled = 0.
        self.child = None
        self.stopping = 0.
        self.child_config = None
        self.run = None
        self._approach_frames = deque(maxlen=2)
        self._fov_recheck = None
        self.phase = 'idle'
        self.message = MESSAGES['idle']
        self.result = None
        self.operation = None
        # Plan 72 P2: when a NAV_DOCK mission owns this runtime, every read
        # (evaluate/health/geometry/result) must use this frozen snapshot, not
        # the live debug page settings.  ``None`` means the manual debug mode.
        self._mission = None
        self._debug_dock = None
        #: True when *this mission* started the ArUco child; only that child is
        #: stopped when the mission ends (never an operator's own detector).
        self._mission_detector_started = False
        #: Plan 79: frozen handover reference + return policy while the same
        #: NAV_DOCK mission runs its visual reverse segment.  ``None`` means no
        #: retreat is armed; the approaching entry is untouched.
        self._retreat = None
        self._wrong_marker = False
        self.shadow = None
        self._shadow_at = 0.
        self._shadow_disabled = False
        self.calibration_message = ''
        self._prepare_deadline = 0.
        self._run_config = None
        self._run_generation = 0
        self._record_lock = threading.Lock()
        self.entry = EntryTracker()
        self.params = node.create_client(GetParameters, '/aruco_single/get_parameters')
        self.names = ['marker_id', 'marker_size', 'reference_frame',
                      'camera_frame', 'image_is_rectified']
        self.info_sub = node.create_subscription(
            CameraInfo, '/camera/color/camera_info', self.camera_cb,
            qos_profile_sensor_data)
        # The compressed image is the highest-bandwidth topic in the system.
        # Subscribing permanently costs CPU in the control thread even while no
        # page is watching, so the reader is leased together with the preview
        # (plan 7.2: the preview must not sit on the motion critical path).
        self.image_sub = None
        self.image_topic = '/camera/color/image_raw/compressed'
        self._image_qos = qos_profile_sensor_data

    # ------------------------------------------------------------------
    # Sensors
    # ------------------------------------------------------------------
    def source_age(self, stamp):
        timestamp = stamp.sec + stamp.nanosec / 1e9
        return self.node.get_clock().now().nanoseconds / 1e9 - timestamp

    # ------------------------------------------------------------------
    # Frozen settings: mission mode vs debug mode
    # ------------------------------------------------------------------
    def _settings_view(self):
        """The configuration this runtime is *actually* executing.

        A NAV_DOCK mission freezes its parameters in the task snapshot; the
        debug page keeps using the live ``DockingSettings`` file.  Every read
        path goes through here so evaluate/health/geometry/result can never
        report three different revisions (plan 70 §5).
        """

        mission = self._mission or self._debug_dock
        if mission is None:
            return self.settings.snapshot()
        return {
            'config': dict(mission['config']),
            'revision': int(mission.get('revision') or 0),
            'config_hash': str(mission.get('config_hash') or ''),
            'error': '', 'review': [], 'schema_version': SCHEMA_VERSION,
            'last_request': '', 'migrated': False,
        }

    def _calibration_view(self):
        context = self._mission or self._debug_dock
        if context is None:
            return self.settings.calibration_snapshot()
        calibration = dict(context.get('calibration') or {})
        calibration.setdefault('status', 'none')
        calibration.setdefault('model', None)
        calibration.setdefault('points', [])
        calibration.setdefault('error', '')
        return calibration

    def _enter_fine_for_mission(self):
        """Enter the fine state without turning a mission into a debug refusal.

        The production controller accepts ``mission=True`` so a vision-blocked
        mission is failed with the dock failure vocabulary instead of having
        its state overwritten to IDLE (the debug behaviour).
        """

        enter = getattr(self.node, '_enter_fine', None)
        if enter is None:
            return True
        try:
            return bool(enter(mission=True))
        except TypeError:
            # Test double with the pre-P2 signature.
            return bool(enter())

    def intrinsics(self):
        camera = self.camera
        if not camera.get('calibrated'):
            return None
        return {'fx': camera.get('fx', 0.), 'fy': camera.get('fy', 0.),
                'cx': camera.get('cx', 0.), 'cy': camera.get('cy', 0.)}

    def camera_cb(self, msg):
        if not 0 <= self.source_age(msg.header.stamp) <= 1.:
            return
        k = list(msg.k) + [0.] * 9
        self.camera = {
            'frame': msg.header.frame_id, 'width': msg.width,
            'height': msg.height, 'calibrated': bool(k[0] > 0 and k[4] > 0),
            'fx': float(k[0]), 'fy': float(k[4]), 'cx': float(k[2]),
            'cy': float(k[5]),
            'distortion_nonzero': any(abs(v) > 1e-8 for v in msg.d)}
        if self.distance_profile == docking_geometry.ASTRA_PRO_PROFILE:
            matches = docking_geometry.matches_astra_pro_projection(
                self.camera, getattr(msg, 'p', ()))
            self.distance_error = '' if matches else 'Astra Pro 测距配置与当前分辨率或内参不符'
            if not matches:
                self.sample = None
                self.entry.reset()
        self.camera_time = time.monotonic()

    def _corrects_distance(self, config):
        # Mechanical gap models and their frozen targets use detector z.
        return (self.distance_profile == docking_geometry.ASTRA_PRO_PROFILE
                and not self.distance_error and self.camera.get('calibrated', False)
                and config['target_gap'] == 0
                and math.isclose(config['marker_size'], .06, abs_tol=1e-6))

    def image_cb(self, msg):
        stamp = msg.header.stamp.sec * 1000000000 + msg.header.stamp.nanosec
        self.preview.update(msg.data, self.source_age(msg.header.stamp),
                            str(stamp))

    def observe(self, msg):
        if self.distance_error:
            return
        age = self.source_age(msg.header.stamp)
        stamp = msg.header.stamp.sec * 1000000000 + msg.header.stamp.nanosec
        # Reject replay/future/invalid observations, including while stationary.
        if (not 0 <= age <= .5 or (self.sample and stamp <= self.sample['stamp'])
                or msg.action != 0):
            return
        if self._mission is not None:
            # /aruco_single/marker is an RViz Marker. Upstream single filters
            # decoded tags by marker_id but publishes a constant display id=1;
            # msg.id is not the physical tag ID. Authenticate using the actual
            # fresh detector parameters, never the requested child config.
            if (not self.detector
                    or time.monotonic() - self.detector_time > 5.):
                return
            try:
                expected = int(self._settings_view()['config']['marker_id'])
                marker_id = int(self.detector['marker_id'])
            except (KeyError, TypeError, ValueError):
                return
            if marker_id != expected:
                self._wrong_marker = True
                return
            if not self.detector_matches_mission():
                return
        p, q = msg.pose.position, msg.pose.orientation
        values = (p.x, p.z, q.x, q.y, q.z, q.w)
        norm = sum(v * v for v in (q.x, q.y, q.z, q.w))
        if not all(math.isfinite(v) for v in values) or p.z <= 0 or not .9 < norm < 1.1:
            self.sample = None
            return
        # Marker normal in optical coordinates: x right, y down, z forward.
        nx = 2 * (q.x * q.z + q.w * q.y) / norm
        nz = 1 - 2 * (q.x * q.x + q.y * q.y) / norm
        config = self._settings_view()['config']
        sample = {'stamp': stamp, 'stamp_str': str(stamp),
                  'received': time.monotonic() - age, 'distance': p.z,
                  'lateral': p.x,
                  'yaw_deg': math.degrees(math.atan2(nx, -nz)),
                  'frame': msg.header.frame_id, 'size': msg.scale.x}
        # Compute image geometry with the actual detector pose. The tape
        # correction changes the axial distance, never the observed pixels.
        corners, margin = self._project(sample, config)
        sample['corners'], sample['margin'] = corners, margin
        if self._corrects_distance(config) and math.isclose(msg.scale.x, .06, abs_tol=1e-6):
            sample['raw_distance'] = p.z
            sample['distance'] = docking_geometry.astra_pro_distance(p.z)
            sample['distance_profile'] = self.distance_profile
        sample['range'] = docking_geometry.range_of(sample['distance'], p.x)
        self.sample = sample
        if corners:
            self.preview.remember(sample['stamp_str'], {
                'stamp': sample['stamp_str'],
                'corners': [[round(x, 1), round(y, 1)] for x, y in corners],
                'margin': None if margin is None else round(margin, 4),
                'distance': round(sample['distance'], 4), 'lateral': round(p.x, 4),
                'yaw_deg': round(sample['yaw_deg'], 2),
                'width': self.camera.get('width'),
                'height': self.camera.get('height'),
            })
        if self.entry is not None:
            self.entry.observe(stamp, True, time.monotonic())

    def _project(self, sample, config):
        intrinsics = self.intrinsics()
        width, height = self.camera.get('width'), self.camera.get('height')
        if not intrinsics or not width or not height:
            return None, None
        corners = docking_geometry.project_corners(
            sample['distance'], sample['lateral'], sample['yaw_deg'],
            sample['size'] or config['marker_size'], intrinsics)
        if len(corners) != 4:
            return None, None
        return corners, docking_geometry.fov_margin(corners, width, height)

    def observation(self):
        if self.sample is None:
            return None
        if self.distance_profile:
            # A frozen dock can switch between direct and gap targets while
            # the detector is running. Wait for a frame in the new units.
            context = self._mission or self._debug_dock
            config = context['config'] if context else self.settings.config
            if self._corrects_distance(config) != ('raw_distance' in self.sample):
                return None
        return {**self.sample,
                'age': max(0., time.monotonic() - self.sample['received'])}

    # ------------------------------------------------------------------
    # Equipment health (everything except the marker entry geometry)
    # ------------------------------------------------------------------
    def _mission_control_blockers(self, block):
        """Plan 70 §6.2: in mission mode the *same task* must own the vehicle.

        ``NAV_ACTIVE`` means "another speed source may exist, so a manual debug
        run must wait for NAV2 to be stopped".  A ``NAV_DOCK`` mission is the
        opposite case: its coarse leg *used* NAV2, so an online action server is
        expected and proves nothing about the vehicle.  What must hold is that
        this mission's navigation output has stopped and that this mission still
        owns the activity slot and the control state.  A navigation goal that is
        still executing is a real external motion output and stays a blocker;
        so does a slot owned by somebody else (plan 72 F1).

        Only called when a mission context is installed, so the debug page keeps
        its stricter rule.
        """

        node = self.node
        mission_id = str(self._mission.get('mission_id') or '')
        goal = getattr(node, 'goal_handle', None)
        if goal is not None:
            block('NAV_ACTIVE', '本任务导航目标仍在执行，速度输出尚未停止')
        pilot = getattr(node, 'pilot', None)
        if getattr(pilot, 'active', False):
            block('NAV_ACTIVE', '本任务路径控制器仍在输出，导航尚未停止')
        state = str(getattr(node, 'state', '') or '')
        if state in ('COARSE', 'CANCELING', 'STOPPING'):
            block('CONTROL_NOT_HANDED_OVER',
                  f'车辆仍处于 {state}，未完成导航到精停的内部交接')
        owner = getattr(node, 'mission_id', None)
        if mission_id and owner and str(owner) != mission_id:
            block('ACTIVITY_SLOT_OWNED', '控制权属于其他任务，拒绝启动精停')
        store = getattr(node, 'site_store', None)
        if store is None or not mission_id:
            return
        try:
            active = store.active_activity()
        except Exception:  # noqa: BLE001 - store query must not kill health
            return
        if active is None:
            block('ACTIVITY_SLOT_MISSING',
                  '任务活动槽未持有，拒绝启动精停')
            return
        owner_id = str((active or {}).get('ident') or '')
        if owner_id and owner_id != mission_id:
            block('ACTIVITY_SLOT_OWNED', '活动槽被其他任务占用，拒绝启动精停')

    def health(self, during_run=False):
        n, now = self.node, time.monotonic()
        blockers, warnings = [], []

        def block(code, message, field=''):
            blockers.append({'code': code, 'message': message,
                             'field': field})

        s = self._settings_view()
        c, d = s['config'], self.detector
        if s.get('error'):
            block('SETTINGS_ERROR', s['error'], 'config')
        if self.distance_error:
            block('SETTINGS_ERROR', self.distance_error, 'camera')
        if getattr(n, 'estop_active', False):
            block('ESTOP', '急停锁定中')
        claimed = getattr(n, '_web_teleop_claimed', lambda: False)()
        if claimed:
            block('TELEOP', '手动驾驶占用控制权')
        nav = getattr(n, 'nav_client', None)
        server_ready = bool(nav is not None and nav.server_is_ready())
        if self._mission is None:
            if server_ready:
                block('NAV_ACTIVE', '独立调试要求先停止 NAV2，避免其他速度源')
        else:
            self._mission_control_blockers(block)
        try:
            if n.count_publishers('/odom') == 0:
                block('BASE_UNAVAILABLE', '底盘里程计未就绪')
        except Exception:  # noqa: BLE001 - graph query may fail mid-startup
            block('ROS_GRAPH', 'ROS 图状态不可用')
        try:
            publishers = n.count_publishers('/aruco_single/marker')
        except Exception:  # noqa: BLE001
            publishers = 0
        if publishers != 1:
            block('DETECTOR_COUNT', '需要且只能有一个 ArUco 检测发布者')
        if self._mission is None:
            # Debug mode: the page must own the detector it tests with.  Task
            # mode (plan 70 §6.2) accepts the detector the unified runtime
            # already manages, as long as its *parameters match the frozen
            # task* -- that is checked below by DETECTOR_PARAMS/MISMATCH.
            if self.child is None or self.child.poll() is not None \
                    or self.stopping:
                block('DETECTOR_NOT_OWNED',
                      '调试测试需要由本页启动标签识别；外部检测器可观察但不能用于本页测试')
            if (not self.child_config or any(
                    self.child_config[k] != c[k]
                    for k in ('marker_id', 'marker_size'))):
                block('DETECTOR_CONFIG',
                      'ID／尺寸变更后需要停止并重新启动标签识别')
        if now - self.camera_time > 2. or not self.camera.get('calibrated'):
            block('CAMERA_NOT_READY', '相机内参未就绪或已过期')
        if now - self.detector_time > 5.:
            block('DETECTOR_PARAMS', '等待检测器实际参数')
        if (d.get('marker_id') != c['marker_id']
                or abs(d.get('marker_size', 0) - c['marker_size']) > 1e-6):
            block('DETECTOR_MISMATCH',
                  '标签 ID／尺寸与检测器不一致，请停止识别后按已保存参数重启')
        sample = self.observation()
        camera_frame = self.camera.get('frame')
        if sample is not None:
            if (sample['frame'] != camera_frame
                    or d.get('reference_frame') not in ('', sample['frame'])
                    or d.get('camera_frame') != sample['frame']):
                block('FRAME_MISMATCH', '检测器坐标系与相机光学坐标系不一致')
            if abs(sample['size'] - c['marker_size']) > 1e-6:
                block('SIZE_MISMATCH', '标签消息尺寸不匹配')
        if c['target_gap'] > 0 and self._calibration_view()[
                'status'] != 'valid':
            block('CALIBRATION_REQUIRED', '目标间隙模式需要先完成静态标定')
        health = getattr(n, 'imu_health', None)
        if health is not None and during_run:
            try:
                if not health.snapshot(now).task_healthy:
                    block('IMU_NOT_READY', 'IMU 去偏数据未就绪')
            except Exception:  # noqa: BLE001
                block('IMU_NOT_READY', 'IMU 健康状态不可用')
        if during_run:
            bridge = getattr(n, 'imu_bridge', None)
            if bridge is not None:
                status = bridge.freeze_status()
                if status == 'TIMEOUT':
                    block('IMU_FREEZE_ACK',
                          'IMU 偏置冻结未确认（IMU_FREEZE_ACK_TIMEOUT）')
                elif status != 'CONFIRMED':
                    block('IMU_FREEZE_ACK', '等待 IMU 偏置冻结确认')
        scan = getattr(n, 'last_scan', None)
        scan_mono = getattr(n, 'last_scan_mono', 0.)
        if scan is None or now - scan_mono > .75:
            block('SCAN_STALE', '雷达数据未就绪或已过期')
        else:
            try:
                stop_distance = c['front_stop_distance']
                run = self.run
                if during_run and run is not None and run.strategy == LINE_STRATEGY:
                    commanded = run.last['command'][0]
                    measured = getattr(n, '_odom_vx', 0.) or 0.
                    near_speed = run.config['v2_near_speed']
                    speed = max(measured, commanded + LINE_BRAKE.a_brake_min * .20)
                    extra = brake_bound(speed, LINE_BRAKE) - brake_bound(near_speed, LINE_BRAKE)
                    if run.config['v2_far_speed'] > near_speed:
                        stop_distance += max(0., extra)
                if scan_has_obstacle(
                        scan.ranges, scan.angle_min, scan.angle_increment,
                        scan.range_min, scan.range_max, driving=True,
                        drive_distance=stop_distance,
                        rotate_distance=.25,
                        forward_half_angle=math.radians(40)):
                    block('OBSTACLE', '雷达前方停车范围内有障碍物')
            except (AttributeError, TypeError, ValueError):
                block('SCAN_STALE', '雷达数据格式无效')
        if c['target_gap'] > 0:
            warnings.append({
                'code': 'GAP_MODE', 'message': '按目标间隙控制，需有效标定'})
        return {'blockers': blockers, 'warnings': warnings}

    def geometry_info(self):
        s = self._settings_view()
        calibration = self._calibration_view()
        model = calibration.get('model') or {}
        status = calibration.get('status')
        valid = status == 'valid'
        target_z = (docking_geometry.target_from_gap(s['config'], model)
                    if valid else None)
        if target_z is None:
            target_z = s['config']['target_distance']
        frozen_direct_distance = False
        context = self._mission or self._debug_dock
        if context is not None:
            # The mission executes the target frozen at binding time, not a
            # value recomputed from today's calibration file.
            frozen = context.get('target_z')
            if frozen is not None:
                target_z = float(frozen)
                frozen_direct_distance = self._mission is not None and math.isclose(
                    target_z, s['config']['target_distance'], rel_tol=0., abs_tol=1e-9)
            valid = bool(context.get('calibration_valid'))
            status = 'valid' if valid else 'none'
        return {
            'target_z': target_z,
            'frozen_direct_distance': frozen_direct_distance,
            'validated_min_z': model.get('validated_min_z') if valid else None,
            'calibration_valid': valid,
            'calibration_status': status,
            'intrinsics': self.intrinsics(),
            'width': self.camera.get('width'),
            'height': self.camera.get('height'),
        }

    def evaluate(self, during_run=False, *, capture=False):
        s = self._settings_view()
        stable = self.entry.stable(s['config'], time.monotonic()) or during_run
        observation = self.observation()
        health = self.health(during_run)
        geometry = self.geometry_info()
        entry_yaw_limit = None if self._mission is None or during_run else self._mission.get('entry_yaw_limit_deg')
        evaluation = evaluate_docking_entry(
            s['config'], observation, health, geometry, stable=stable, revision=s['revision'],
            require_entry_yaw=self._mission is not None, entry_yaw_limit_deg=entry_yaw_limit)
        if capture and self._mission is not None:
            # Freeze the exact inputs checked above. Camera callbacks can
            # replace self.sample before the control thread records its verdict.
            evaluation['decision_frame'] = self._decision_frame(observation)
            config = s['config']
            evaluation['decision_limits'] = {key: config.get(key) for key in (
                'entry_max_range', 'entry_max_lateral', 'entry_max_yaw_deg',
                'fov_margin', 'entry_stable_seconds', 'lost_timeout',
                'target_lateral', 'target_yaw_deg')}
            if entry_yaw_limit is not None:
                evaluation['decision_limits']['entry_max_yaw_deg'] = entry_yaw_limit
            evaluation['decision_limits']['target_distance_m'] = geometry.get('target_z')
        return evaluation

    @staticmethod
    def _decision_frame(observation):
        if not observation:
            return None
        return {key: observation[key] for key in (
            'stamp_str', 'stamp', 'frame', 'received', 'age', 'distance',
            'raw_distance', 'distance_profile', 'lateral', 'yaw_deg', 'range',
            'margin') if key in observation}

    def record_entry_decision(self, evaluation, gate, run_id=None):
        mission = self._mission or {}
        trace = getattr(self.node, '_trace_event', None)
        if not trace or not mission.get('mission_id'):
            return
        trace('dock_entry_decision', mission_id=mission['mission_id'], node_id=mission['node_id'],
              run_id=run_id, gate=gate, config_hash=mission['config_hash'],
              config_revision=mission['revision'], allowed=evaluation.get('can_start'),
              code=evaluation.get('code'), blockers=evaluation.get('blockers'),
              frame=evaluation.get('decision_frame'), limits=evaluation.get('decision_limits'),
              units={'distance': 'm', 'lateral': 'm', 'yaw_deg': 'deg', 'age': 's'})

    def reference(self, info=None):
        """Calibrated target projection: where the tag should sit in pixels."""

        if info is None:
            info = self.geometry_info()
        intrinsics = info.get('intrinsics')
        target_z = info.get('target_z')
        if not intrinsics or not target_z:
            return None
        config = self._settings_view()['config']
        projection_z = (docking_geometry.astra_pro_distance(target_z, inverse=True)
                        if self._corrects_distance(config) else target_z)
        u = (intrinsics['cx']
             + intrinsics['fx'] * config['target_lateral'] / projection_z)
        return {'u': round(u, 2), 'v': round(intrinsics['cy'], 2),
                'band': config['centering_band'],
                'target_z': round(float(target_z), 4),
                'note': '目标投影来自相机内参与目标姿态，不是画面中心'}

    def blocked_reason(self):
        evaluation = self.evaluate()
        if evaluation['blockers']:
            return evaluation['blockers'][0]['message']
        return ''

    # ------------------------------------------------------------------
    # Mission visual retreat (plan 79)
    # ------------------------------------------------------------------
    def start_retreat_for_mission(self, context):
        """Arm the visual reverse segment of the *same* NAV_DOCK mission.

        The camera, detector and frozen docking parameters stay the ones the
        approaching run already used: this is not a browser-initiated
        ``DOCK_DEBUG`` task and it must not restart the detector.  Only the
        motion law and the frozen handover reference are new.

        Returns ``(ok, message)``.  A refusal is reported to the caller, which
        fails the mission with its own vocabulary.
        """

        reference = dict(context.get('reference') or {})
        policy = dict(context.get('return_policy') or {})
        if policy.get('mode') != 'visual_reverse_experiment':
            return False, '本任务不是视觉退出实验模式'
        if self._mission is None:
            # The docking touchdown callback clears the mission runtime context
            # before it hands the segment over; the same frozen snapshot is
            # re-installed here so every read keeps using it.
            try:
                self._mission = self._mission_context(context)
            except (ValueError, TypeError) as error:
                return False, f'视觉退出参数无效: {error}'
        elif str(context.get('mission_id') or '') != str(
                self._mission.get('mission_id') or ''):
            # A retreat always belongs to the mission that docked; the runtime
            # must not silently adopt a stale snapshot.
            return False, '视觉退出上下文与当前任务不一致'
        try:
            reference_values = (float(reference['distance']),
                                float(reference['lateral']),
                                float(reference['yaw_deg']))
        except (KeyError, TypeError, ValueError):
            return False, '缺少有效的交接视觉参考，不能启动视觉退出'
        if not all(math.isfinite(value) for value in reference_values) \
                or reference_values[0] <= 0.0:
            return False, '交接视觉参考数值无效，不能启动视觉退出'
        try:
            retreat_config = retreat_config_from_policy(
                policy, context.get('config') or {})
        except ValueError as error:
            return False, f'视觉退出参数无效: {error}'
        self._retreat = {
            'mission_id': str(context.get('mission_id') or ''),
            'node_id': str(context.get('node_id') or ''),
            'reference': reference,
            'return_policy': policy,
            'config': retreat_config,
            'started_at': time.monotonic(),
        }
        self._wrong_marker = False
        self._set_phase('retreating', '视觉倒退退出中')
        return True, ''

    def retreat_sample(self):
        """The freshest marker observation for the retreat controller."""

        return self.observation()

    def retreat_reference(self):
        return None if self._retreat is None else dict(
            self._retreat.get('reference') or {})

    def retreat_policy(self):
        return None if self._retreat is None else dict(
            self._retreat.get('return_policy') or {})

    def retreat_health(self):
        """``(ok, code, message)`` equipment gate for the retreat segment.

        Deliberately different from :meth:`health`: the front obstacle check is
        *not* applied (the workbench is always in front while the vehicle is
        backing away from it, and plan 79 §6.2 forbids interpreting that as a
        rear collision), while camera/detector/frame/size/scan freshness and the
        mission's ownership of the vehicle remain hard requirements.
        """

        if self._retreat is None:
            return False, 'DOCK_CONFIG_INVALID', '视觉退出上下文未安装'
        blockers = []

        def block(code, message):
            blockers.append({'code': code, 'message': message})

        n, now = self.node, time.monotonic()
        s = self._settings_view()
        c = s['config']
        if s.get('error'):
            block('SETTINGS_ERROR', s['error'])
        if self.distance_error:
            block('SETTINGS_ERROR', self.distance_error)
        if getattr(n, 'estop_active', False):
            block('ESTOP', '急停锁定中')
        if getattr(n, '_web_teleop_claimed', lambda: False)():
            block('TELEOP', '手动驾驶占用控制权')
        self._mission_control_blockers(block)
        try:
            if n.count_publishers('/odom') == 0:
                block('BASE_UNAVAILABLE', '底盘里程计未就绪')
        except Exception:  # noqa: BLE001 - graph query may fail mid-startup
            block('ROS_GRAPH', 'ROS 图状态不可用')
        try:
            publishers = n.count_publishers('/aruco_single/marker')
        except Exception:  # noqa: BLE001
            publishers = 0
        if publishers != 1:
            block('DETECTOR_COUNT', '需要且只能有一个 ArUco 检测发布者')
        if now - self.camera_time > 2. or not self.camera.get('calibrated'):
            block('CAMERA_NOT_READY', '相机内参未就绪或已过期')
        if now - self.detector_time > 5.:
            block('DETECTOR_PARAMS', '等待检测器实际参数')
        d = self.detector
        if (d.get('marker_id') != c['marker_id']
                or abs(d.get('marker_size', 0) - c['marker_size']) > 1e-6):
            block('DETECTOR_MISMATCH',
                  '标签 ID／尺寸与检测器不一致，视觉退出已停止')
        sample = self.observation()
        if sample is not None:
            camera_frame = self.camera.get('frame')
            if (sample['frame'] != camera_frame
                    or d.get('reference_frame') not in ('', sample['frame'])
                    or d.get('camera_frame') != sample['frame']):
                block('FRAME_MISMATCH', '检测器坐标系与相机光学坐标系不一致')
            if abs(sample['size'] - c['marker_size']) > 1e-6:
                block('SIZE_MISMATCH', '标签消息尺寸不匹配')
        scan = getattr(n, 'last_scan', None)
        scan_mono = getattr(n, 'last_scan_mono', 0.)
        if scan is None or now - scan_mono > .75:
            block('SCAN_STALE', '雷达数据未就绪或已过期')
        imu = self._imu_ready()
        if imu is False:
            block('IMU_NOT_READY', 'IMU 去偏数据未就绪')
        if not blockers:
            return True, '', ''
        return False, blockers[0]['code'], blockers[0]['message']

    def clear_retreat(self):
        self._retreat = None

    # ------------------------------------------------------------------
    # Detector lifecycle
    # ------------------------------------------------------------------
    def _sync_image_subscription(self, now):
        """Subscribe only while a page holds a preview lease."""

        leased = now < self.preview.until
        if leased and self.image_sub is None:
            self.image_sub = self.node.create_subscription(
                CompressedImage, self.image_topic, self.image_cb,
                self._image_qos)
        elif not leased and self.image_sub is not None:
            self.node.destroy_subscription(self.image_sub)
            self.image_sub = None

    def poll(self):
        now = time.monotonic()
        self._sync_image_subscription(now)
        if self.child is not None and self.child.poll() is not None:
            code = self.child.returncode
            self.child = None
            self.stopping = 0.
            self.child_config = None
            self.detector, self.detector_time = {}, 0.
            self.message = f'调试识别进程已停止（退出码 {code}）；可重新启动识别'
        if self.child and self.stopping and now - self.stopping > 3.:
            try:
                os.killpg(self.child.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
            self.stopping = 0.
        if self.future is not None and self.future.done():
            try:
                result = self.future.result()
                values = result.values
                if len(values) != 5 or values[0].type != 2 or values[1].type != 3:
                    raise ValueError('检测器参数类型无效')
                self.detector = dict(zip(self.names, [
                    values[0].integer_value, values[1].double_value,
                    values[2].string_value, values[3].string_value,
                    values[4].bool_value]))
                self.detector_time = now
            except Exception:  # noqa: BLE001 - a bad service reply is not fatal
                self.detector, self.detector_time = {}, 0.
            self.future = None
        if self.future is not None and now - self.polled > 3.:
            self.future.cancel()
            self.future = None
        if self.future is None and now - self.polled >= 2.:
            self.polled = now
            if self.params.service_is_ready():
                request = GetParameters.Request()
                request.names = self.names
                self.future = self.params.call_async(request)

    # ------------------------------------------------------------------
    # Snapshot and commands
    # ------------------------------------------------------------------
    def snapshot(self):
        now = time.monotonic()
        sample = self.observation()
        if sample:
            sample['age'] = min(60., round(sample['age'], 2))
            sample['corners'] = [[round(x, 1), round(y, 1)]
                                 for x, y in (sample.get('corners') or [])]
            sample['margin'] = (None if sample.get('margin') is None
                                else round(sample['margin'], 4))
        evaluation = self.evaluate()
        settings_snapshot = self._settings_view()
        run = self.run
        config = run.config if run is not None else settings_snapshot['config']
        geometry = self.geometry_info()
        line_entry = None
        if sample and sample['age'] <= config['lost_timeout']:
            target_z = (config['target_distance'] if run is not None
                        else geometry['target_z'])
            line_entry = line_entry_metrics(sample, {**config, 'target_distance': target_z})
        run_info = None
        if run is not None:
            command = run.last.get('command', (0., 0.))
            run_info = {
                'run_id': run.run_id,
                'elapsed': round(now - run.started, 2),
                'phase': run.last.get('phase'),
                'forward_strategy': getattr(run, 'strategy', ''),
                'command': [round(command[0], 4), round(command[1], 4)],
                'generation': self._run_generation,
                'moved': run.moved,
                'arrival': run.arrival(sample, now),
                'terminal_pose_control': dict(run.control),
            }
        calibration = self._calibration_view()
        calibration['message'] = self.calibration_message
        result = self._current_result()
        return {
            **settings_snapshot,
            'sample': sample,
            'distance_profile': self.distance_profile if self._corrects_distance(config) else '',
            'line_entry': line_entry,
            'updated_at': int(time.time()),
            'camera': self.camera,
            'camera_fresh': now - self.camera_time < 2.,
            'detector': self.detector,
            'detector_fresh': now - self.detector_time < 5.,
            'detector_owned': self.child is not None or self._mission is not None,
            'mission_mode': self._mission is not None,
            'debug_dock_id': (self._debug_dock or {}).get('node_id', ''),
            'detector_stopping': bool(self.stopping),
            'phase': self.phase,
            'phase_label': PHASE_LABELS.get(self.phase, self.phase),
            'message': self.message,
            'entry': evaluation,
            'start_blocked': (evaluation['blockers'][0]['message']
                              if evaluation['blockers'] else ''),
            'active': self.run is not None,
            'run': run_info,
            'result': result,
            'operation': self.operation,
            'calibration': calibration,
            'controller': self.shadow,
            'reference': self.reference(geometry),
            'retreat': (None if self._retreat is None else {
                'mission_id': self._retreat.get('mission_id'),
                'node_id': self._retreat.get('node_id'),
                'reference': self._retreat.get('reference'),
                'policy': self._retreat.get('return_policy'),
                'config': self._retreat.get('config'),
            }),
            'health': {
                'freeze': (self._freeze_status()),
                'imu_ready': self._imu_ready(),
                'stable': self.entry.stable(settings_snapshot['config'], now),
                'stable_frames': MIN_STABLE_FRAMES,
            },
        }

    def _freeze_status(self):
        bridge = getattr(self.node, 'imu_bridge', None)
        if bridge is None:
            return None
        try:
            return bridge.freeze_status()
        except Exception:  # noqa: BLE001
            return None

    def _imu_ready(self):
        health = getattr(self.node, 'imu_health', None)
        if health is None:
            return None
        try:
            return bool(health.snapshot(time.monotonic()).task_healthy)
        except Exception:  # noqa: BLE001
            return None

    def _current_result(self):
        result = self.result
        if result is None:
            return None
        if (not result.get('stop_confirmed')
                and getattr(self.node, 'state', '') in (
                    'FAULT', 'ESTOP', 'IDLE', 'DOCKED')):
            result = dict(result)
            result['phase'] = 'fault'
            result['outcome'] = 'fault'
            result['message'] = ('停车未确认，进入 FAULT；原始原因：'
                                 + (result.get('message') or ''))
        return result

    def _set_phase(self, phase, message=''):
        self.phase = phase
        self.message = message or MESSAGES.get(phase, phase)

    def _note_operation(self, request_id, state, message=''):
        self.operation = {
            'id': request_id or '',
            'state': state,
            'message': message,
            'at': _wall(),
        }

    def command(self, action, value):
        n = self.node
        idle = (n.state in ('IDLE', 'DOCKED')
                and not n._web_teleop_claimed())
        if action == 'docking_config':
            request = json.loads(value)
            request_id = request.get('request_id', '')
            try:
                if not idle:
                    raise ValueError('车辆忙碌，参数未应用')
                if self._debug_dock is not None:
                    raise ValueError('请先切回手动参数，再编辑已保存配置')
                config, migrated = migrate_config(request['config'])
                self.settings.save(config, request_id)
                self._note_operation(request_id, 'applied',
                                     '参数已保存' + ('（旧格式已补齐）' if migrated else ''))
                self.message = ('参数已保存；只有改动 ID／尺寸才需要重启识别；'
                                '勾选现场确认后可开始测试')
                self.entry.reset()
            except (ValueError, OSError, KeyError, TypeError) as error:
                self.settings.reject(request_id, str(error))
                self._note_operation(request_id, 'rejected', str(error))
            return
        if action == 'docking_calibration':
            try:
                if self._debug_dock is not None:
                    raise ValueError('所选码头使用绑定标定，请切回手动参数后标定')
                self._calibration_command(json.loads(value))
            except (ValueError, KeyError, TypeError) as error:
                # Calibration problems belong to the calibration card, not to
                # the motion/phase message at the top of the page.
                self.calibration_message = str(error)
                self.node._warn(f'标定未生效：{error}')
            return
        if action == 'docking_select':
            request = json.loads(value)
            request_id = request['request_id']
            try:
                if not idle or n.estop_active:
                    raise ValueError('车辆忙碌或处于急停，调试码头未切换')
                dock_id = request['dock_id']
                self._debug_dock = self._bound_debug_dock(dock_id) if dock_id else None
                self.entry.reset()
                self.sample = None
                self.result = None
                self._note_operation(request_id, 'applied', '调试码头已切换')
            except ValueError as error:
                self._note_operation(request_id, 'rejected', str(error))
            return
        if not idle:
            n._warn('车辆忙碌，精停调试操作未执行')
            return
        if action == 'docking_detector':
            try:
                if value == 'stop':
                    self.stop_detector()
                elif value == 'start':
                    self.start_detector()
                else:
                    raise ValueError('未知识别操作')
                self._note_operation('', 'applied', '识别操作已执行')
            except (OSError, ValueError) as error:
                self.message = str(error)
                self._note_operation('', 'rejected', str(error))
                n._warn(self.message)
        elif action == 'docking_start':
            payload = value
            if isinstance(value, str):
                try:
                    payload = json.loads(value)
                except ValueError:
                    payload = {'revision': value}
            if not isinstance(payload, dict):
                payload = {'revision': payload}
            self._start(payload)

    # ------------------------------------------------------------------
    # Start, prepare, run
    # ------------------------------------------------------------------
    def _bound_debug_dock(self, node_id):
        from simple_follower_ros2.data_store import NotFound

        store = self.node.site_store
        active = store.active_map() if store is not None else None
        if not active:
            raise ValueError('请先激活拓扑地图')
        graph = store.get_graph(active['id'], active['revision'])
        node = next((node for node in graph.nodes if node.id == node_id
                     and node.kind == 'dock'), None)
        dock = node.docking if node else None
        if dock is None or not dock.profile_id or dock.profile_revision is None:
            raise ValueError('请先在拓扑编辑器绑定该码头的精停配置')
        try:
            profile = store.get_dock_profile(dock.profile_id, dock.profile_revision)
        except NotFound as error:
            raise ValueError('码头绑定版本不存在，请重新绑定') from error
        calibration = profile.get('calibration') or {}
        target = profile.get('target_z')
        if profile['node_id'] != node_id or not isinstance(target, (int, float)) \
                or not math.isfinite(target) or target <= 0.:
            raise ValueError('码头绑定的停靠目标无效')
        return self._mission_context({
            'config': profile['params'], 'revision': profile['revision'],
            'config_hash': profile['source_hash'], 'target_z': target,
            'calibration_valid': calibration.get('status') == 'valid',
            'calibration': calibration, 'node_id': node_id,
            'forward_strategy': dock.forward_strategy,
        }) | {'binding': (active['id'], active['revision'], graph.graph_revision,
                          dock.profile_id, dock.profile_revision)}

    def line_pose_sample(self, *, at=None):
        """Read fused base pose, optionally at the exact map TF timestamp."""
        sample = {'valid': False, 'source': 'tf:odom_combined'}
        try:
            query = {} if at is None else {'at': at}
            pose, stamp = self.node._lookup_pose(frame='odom_combined', **query)
            now = self.node.get_clock().now().nanoseconds / 1e9
            sample['source_stamp'] = stamp
            sample['age_s'] = now - stamp
            sample['age_limit_s'] = .25
            if not 0. <= sample['age_s'] <= sample['age_limit_s']:
                sample['reason'] = 'fused_pose_stale'
            elif not all(map(math.isfinite, (pose.x, pose.y, pose.yaw))):
                sample['reason'] = 'fused_pose_invalid'
            else:
                sample.update(valid=True, x=pose.x, y=pose.y, yaw=pose.yaw)
        except Exception as error:  # TF may be unavailable at the requested stamp.
            sample['reason'] = f'fused_tf_unavailable: {error}'
        return sample

    def _start(self, payload):
        n = self.node
        request_id = payload.get('request_id', '')
        revision = payload.get('revision')
        strategy = payload.get('strategy', FORWARD_STRATEGY)
        # A manual start always leaves mission mode: the debug page owns its
        # own settings file and must never execute a stale task snapshot.
        self._mission = None
        self._retreat = None
        self.result = None
        evaluation = self.evaluate()
        selected = self._debug_dock
        if payload.get('dock_id', '') != (selected or {}).get('node_id', ''):
            return self._reject('STALE_CONFIG', '调试码头已变化，请刷新确认',
                                request_id, evaluation)
        if selected is not None:
            try:
                if selected['binding'] != self._bound_debug_dock(selected['node_id'])['binding']:
                    raise ValueError('码头绑定或活动地图已变化，请重新选择码头')
            except ValueError as error:
                return self._reject('STALE_CONFIG', str(error), request_id, evaluation)
        if revision != self._settings_view()['revision']:
            return self._reject('STALE_CONFIG', '参数版本已变更，请刷新后确认',
                                request_id, evaluation)
        if payload.get('confirm_motion') is not True:
            return self._reject('NO_CONFIRMATION', '请确认现场具备运动测试条件',
                                request_id, evaluation)
        if payload.get('allow_uncalibrated_near') is True:
            evaluation = manual_near_entry(evaluation)
        if not evaluation['can_start']:
            blocker = evaluation['blockers'][0]
            return self._reject(blocker.get('code', 'NOT_READY'),
                                blocker.get('message', '未满足启动条件'),
                                request_id, evaluation)
        if strategy not in (FORWARD_STRATEGY, LINE_STRATEGY):
            return self._reject('UNKNOWN_STRATEGY', '未知精停策略',
                                request_id, evaluation)
        if strategy == LINE_STRATEGY and not self.line_pose_sample()['valid']:
            return self._reject('LINE_ODOM_UNAVAILABLE', '精停 V2 缺少新鲜融合里程计位姿',
                                request_id, evaluation)
        if not n._enter_fine():
            return self._reject('ENTER_FINE_FAILED', '未能进入控制状态',
                                request_id, evaluation)
        s = self._settings_view()
        run_config = dict(s['config'])
        info = self.geometry_info()
        run_config['target_distance'] = float(info['target_z'])
        run_id = uuid.uuid4().hex[:12]
        self._run_generation += 1
        self._run_config = run_config
        self.run = DockingRun(run_config, time.monotonic(), run_id=run_id,
                              strategy=strategy, require_entry_yaw=False)
        bridge = getattr(n, 'imu_bridge', None)
        if bridge is not None:
            bridge.begin_freeze()
        self._prepare_deadline = time.monotonic() + PREPARE_TIMEOUT_SECONDS
        self.shadow = None
        self._shadow_disabled = False
        self._set_phase('preparing', MESSAGES['preparing'])
        self._note_operation(request_id, 'accepted', '已接受，准备检查中')
        self._start_record(run_id, s, evaluation, info, request_id)
        current = Twist()
        current.linear.x = current.angular.z = 0.
        self._publish(current)
        n._info(f'精停调试已接受（run {run_id}），准备检查中，车辆保持静止')

    # ------------------------------------------------------------------
    # Mission entry (plan 72 P2)
    # ------------------------------------------------------------------
    def _mission_context(self, context):
        strategy = context.get('forward_strategy', FORWARD_STRATEGY)
        if strategy not in (FORWARD_STRATEGY, LINE_STRATEGY):
            raise ValueError('未知精停策略')
        return {
            'forward_strategy': strategy,
            'config': validate_config(dict(context.get('config') or {})),
            'entry_yaw_limit_deg': context.get('entry_yaw_limit_deg'),
            'revision': int(context.get('revision') or 0),
            'config_hash': str(context.get('config_hash') or ''),
            'target_z': (None if context.get('target_z') is None
                         else float(context['target_z'])),
            'calibration_valid': bool(context.get('calibration_valid')),
            'calibration': dict(context.get('calibration') or {}),
            'mission_id': str(context.get('mission_id') or ''),
            'node_id': str(context.get('node_id') or ''),
            'on_success': context.get('on_success'),
            'on_failure': context.get('on_failure'),
        }

    def set_mission_context(self, context):
        """Take ownership of a dock mission *before* its run is allowed.

        The marker wait must already evaluate with the frozen task parameters
        and the task's detector rules, otherwise a perfectly healthy external
        detector would be reported as ``DETECTOR_NOT_OWNED`` (a debug-only
        concept) and the mission could never start.
        """

        try:
            self._mission = self._mission_context(context)
        except (ValueError, TypeError) as error:
            self._mission = None
            raise ValueError(str(error)) from error
        self._wrong_marker = False
        self.result = None
        return True

    def wrong_marker_detected(self):
        return bool(self._wrong_marker)

    def clear_mission_context(self):
        self._mission = None
        self._wrong_marker = False
        self._retreat = None
        if self._mission_detector_started:
            self._mission_detector_started = False
            try:
                self.stop_detector()
            except (OSError, ValueError):
                pass

    def detector_matches_mission(self):
        """Does the running detector match the frozen task parameters?"""

        mission = self._mission
        if mission is None:
            return False
        config = mission['config']
        params = self.detector or self.child_config or {}
        try:
            return (int(params.get('marker_id')) == int(config['marker_id'])
                    and abs(float(params.get('marker_size', 0.0))
                            - float(config['marker_size'])) <= 1e-6)
        except (TypeError, ValueError):
            return False

    def camera_readiness(self):
        """Shared camera prerequisite verdict (plan 112 S4 / 111 section 4.1).

        Uses this runtime's time source so offline harnesses (which patch it)
        and the board agree; the caller only reports/blocks, it never starts
        the camera automatically.
        """

        if self.distance_error:
            return False, 'SETTINGS_ERROR', self.distance_error
        return camera_readiness(
            self.camera, self.camera_time, time.monotonic())

    def prepare_for_navigation(self):
        """Keep coarse navigation free of marker detection work.

        Stop only our own child, asynchronously. The caller stays stationary
        until both process exit and graph disappearance are observed. External
        detectors are reported to the operator and never terminated here.
        """

        if self.child is not None:
            if self.child.poll() is None and not self.stopping:
                try:
                    self.stop_detector()
                except OSError as error:
                    return False, 'DETECTOR_STOP_FAILED', str(error)
                self.sample = None
                self.entry.reset()
                self.message = '导航前停止标签识别；交接位停稳后自动启动'
            return False, 'DETECTOR_STOPPING', '等待网页标签识别进程退出'
        try:
            active = (self.node.count_publishers('/aruco_single/marker') > 0
                      or self.params.service_is_ready())
        except Exception:  # noqa: BLE001 - no motion on unknown graph state
            return False, 'DETECTOR_GRAPH_UNAVAILABLE', '无法确认标签识别已停止'
        if active:
            return (False, 'DETECTOR_ACTIVE_DURING_NAV',
                    '仍检测到标签识别节点；若由外部服务启动，请先停止该服务，'
                    '任务会在码头交接位停稳后自动启动识别')
        return True, 'READY', ''

    def prepare_for_mission(self):
        """Make the detector ready for the frozen task (plan 70 §6.2).

        Reuses an already running detector (~one publisher) only when its
        marker ID/size match the frozen parameters; otherwise starts the child
        that this runtime owns with those parameters.  The camera itself is a
        site module: if its intrinsics are missing the caller keeps waiting and
        reports the specific reason instead of inventing a detector.
        """

        mission = self._mission
        if mission is None:
            return False, 'DOCK_CONFIG_INVALID'
        now = time.monotonic()
        if now - self.camera_time > 2. or not self.camera.get('calibrated'):
            return False, 'CAMERA_NOT_READY'
        config = mission['config']
        try:
            publishers = self.node.count_publishers('/aruco_single/marker')
        except Exception:  # noqa: BLE001 - graph query may fail
            publishers = 0
        if publishers == 1:
            if self.detector and self.detector_matches_mission():
                return True, 'READY'
            if not self.detector:
                # The detector exists but its parameters have not been read
                # yet; that is a wait, not a mismatch.
                return False, 'DETECTOR_PARAMS'
            return False, 'DETECTOR_MISMATCH'
        if self.child is not None and self.child.poll() is None:
            if self.detector and self.detector_matches_mission():
                return True, 'READY'
            if not self.child_config:
                return False, 'DETECTOR_PARAMS'
            return False, 'DETECTOR_MISMATCH'
        try:
            self.start_detector()
        except (OSError, ValueError) as error:
            return False, f'DETECTOR_START_FAILED: {error}'
        self._mission_detector_started = True
        return False, 'DETECTOR_STARTING'

    def start_for_mission(self, context):
        """Start the *docking run of a NAV_DOCK mission*.

        Shares the entire run core with the manual entry: the same
        ``evaluate/health/prepare/run_gate`` checks, the same ``DockingRun``
        and the same stop confirmation.  What differs is only where the intent
        and the parameters come from:

        * no ``confirm_motion``/``revision`` browser handshake -- the intent is
          already frozen in the task snapshot;
        * every read uses the frozen snapshot (revision/hash reported back);
        * the touchdown is reported to the mission, not written as a global
          ``DOCKED`` success.

        Returns ``(started, evaluation)``.  On refusal the caller maps the first
        blocker to the mission failure vocabulary.
        """

        n = self.node
        mission_id = str(context.get('mission_id') or '')
        if self._mission is None:
            try:
                self._mission = self._mission_context(context)
            except (ValueError, TypeError) as error:
                evaluation = {'blockers': [{'code': 'DOCK_CONFIG_INVALID',
                                            'message': str(error)}],
                              'warnings': [], 'can_start': False}
                self._reject('DOCK_CONFIG_INVALID', str(error), mission_id,
                             evaluation)
                return False, evaluation
        if self.run is not None:
            evaluation = {'blockers': [{
                'code': 'DOCK_RUN_ACTIVE',
                'message': '已有精停运行占用，任务精停未启动'}],
                'warnings': [], 'can_start': False}
            self._reject('DOCK_RUN_ACTIVE', '已有精停运行占用，任务精停未启动',
                         mission_id, evaluation)
            return False, evaluation
        self.result = None
        evaluation = self.evaluate(capture=True)
        if not evaluation['can_start']:
            blocker = evaluation['blockers'][0]
            code = str(blocker.get('code') or 'DOCK_ENTRY_NOT_MET')
            self.record_entry_decision(evaluation, 'generic_entry')
            self._mission = None
            self._reject(code, blocker.get('message') or '任务精停入口未满足',
                         mission_id, evaluation)
            return False, evaluation
        if not self._enter_fine_for_mission():
            self._mission = None
            self._reject('ENTER_FINE_FAILED', '任务精停未能进入控制状态',
                         mission_id, evaluation)
            return False, evaluation
        s = self._settings_view()
        run_config = dict(s['config'])
        info = self.geometry_info()
        run_config['target_distance'] = float(info['target_z'])
        run_id = uuid.uuid4().hex[:12]
        self._run_generation += 1
        self._run_config = run_config
        strategy = self._mission.get('forward_strategy', FORWARD_STRATEGY)
        self.record_entry_decision(evaluation, 'generic_entry', run_id)
        self.run = DockingRun(run_config, time.monotonic(), run_id=run_id,
                              strategy=strategy,
                              require_entry_yaw=strategy != LINE_STRATEGY)
        # The freeze handshake belongs to the mission PREPARING phase and was
        # already requested there; re-requesting it here would add another ACK
        # wait immediately before the first non-zero command.
        self._prepare_deadline = time.monotonic() + PREPARE_TIMEOUT_SECONDS
        self.shadow = None
        self._shadow_disabled = False
        self._set_phase('preparing', MESSAGES['preparing'])
        self._note_operation(mission_id, 'accepted', '任务精停已接受')
        self._start_record(run_id, s, evaluation, info, mission_id)
        current = Twist()
        current.linear.x = current.angular.z = 0.
        self._publish(current)
        n._info(f'任务精停已启动（dock run {run_id}），准备检查中')
        return True, evaluation

    def _reject(self, code, message, request_id, evaluation):
        self.result = {
            'run_id': '',
            'outcome': 'rejected',
            'phase': 'rejected',
            'code': code,
            'message': message,
            'blockers': list(evaluation.get('blockers') or ()),
            'warnings': list(evaluation.get('warnings') or ()),
            'stop_confirmed': True,
            'finished_at': _wall(),
            'config_revision': evaluation.get('config_revision'),
        }
        self._set_phase('rejected', message)
        self._note_operation(request_id, 'rejected', message)
        self.node._warn(message)
        return False

    def _prepare_check(self, now):
        blockers = [
            blocker for blocker in self.health(during_run=True)['blockers']
            if blocker.get('code') not in ('IMU_FREEZE_ACK',)]
        if blockers:
            return False, blockers[0]['code'], blockers[0]['message']
        bridge = getattr(self.node, 'imu_bridge', None)
        if bridge is not None:
            status = bridge.freeze_status()
            if status == 'TIMEOUT':
                return (False, 'IMU_FREEZE_ACK_TIMEOUT',
                        'IMU 偏置冻结未确认，测试未启动')
            if status != 'CONFIRMED':
                if now >= self._prepare_deadline:
                    return (False, 'IMU_FREEZE_ACK_TIMEOUT',
                            '等待 IMU 偏置冻结确认超时，测试未启动')
                return True, 'IMU_FREEZE_ACK', '等待 IMU 偏置冻结确认…'
        return True, '', ''

    def _run_gate(self, evaluation):
        """Only conditions that must abort a moving approach."""

        blockers = []
        for blocker in evaluation.get('blockers') or ():
            if blocker.get('code') in _HEALTH_CODES_REQUIRED_DURING_RUN:
                blockers.append(blocker)
            elif blocker.get('code') in ('ENTRY_FOV_MARGIN',
                                         'ENTRY_RANGE_EXCEEDED'):
                blockers.append(blocker)
        # OBSERVATION_STALE belongs to DockingRun: stop immediately at
        # lost_timeout, then allow fresh observations to resume within
        # abort_timeout. Failing here bypassed that bounded recovery entirely.
        return blockers

    def _terminal_yaw_spike(self, sample, now, line_sample, motion):
        """A projected border violation may be one bad pose fit at contact."""
        run = self.run
        cfg = run.config
        if (run.strategy != LINE_STRATEGY or run._endpoint_since is not None
                or cfg['fov_margin'] != FIELDS['fov_margin'].default
                or len(self._approach_frames) < 2 or len(sample.get('corners') or ()) != 4
                or not line_sample or not line_sample.get('valid')
                or run._stationary_feedback(motion) is None
                or max(abs(motion['wz']), abs(run.last['command'][1])) > .05):
            return False
        arrival = run.arrival(sample, now)
        if (not arrival['observation_fresh'] or not all(
                arrival['axes'][k]['within_tolerance'] for k in ('distance', 'lateral'))):
            return False
        (older, _), (previous, heading) = self._approach_frames
        dt = (sample['stamp'] - previous['stamp']) * 1e-9
        step = (previous['stamp'] - older['stamp']) * 1e-9
        if not (0 < dt <= cfg['lost_timeout'] and 0 < step <= 2 * cfg['lost_timeout']):
            return False
        turn = math.remainder(line_sample['yaw'] - heading, 2 * math.pi)
        jump = math.remainder(sample['yaw_deg'] - previous['yaw_deg'], 360.)
        shift = math.hypot(sample['distance'] - previous['distance'],
                           sample['lateral'] - previous['lateral'])
        return (abs(older['yaw_deg'] - previous['yaw_deg']) <= 3.
                and abs(math.degrees(turn)) <= 2.
                and shift <= ORIENTATION_HOLD_MAX_POSITION_SHIFT
                and abs(jump) > 6. + math.degrees(cfg['max_angular']) * dt)

    def _hold_fov_recheck(self, sample, now, matched, line_sample):
        """Discard the trigger and hold zero until a new in-band pose arrives."""
        run, review = self.run, self._fov_recheck
        projected = (sample and len(sample.get('corners') or ()) == 4
                     and sample.get('margin') is not None
                     and sample['margin'] >= FIELDS['fov_margin'].minimum)
        if review.get('recovered'):
            # Normal entry warns on missing corners. Once this stricter
            # review has started every counted frame must carry FOV evidence.
            if sample and not (matched and projected and sample['stamp'] > review['stamp']):
                self._finish('stopped', 'ENTRY_FOV_MARGIN', '停车复核期间标签视野证据失效')
                return True
            return False
        if now >= review['deadline']:
            self._record_event('fov_recheck_timeout', frame=self._decision_frame(sample))
            self._finish('stopped', 'ENTRY_FOV_MARGIN', review['message'] + '；停车复核超时')
            return True
        if (matched and projected and sample['stamp'] > review['stamp']
                and line_sample and line_sample.get('valid')
                and run.arrival(sample, now)['geometry_accepted']):
            self._record_event('fov_recheck_recovered', frame=self._decision_frame(sample))
            review['recovered'] = True
            return False
        detail = '末端标签法线突变，已锁定零速，等待新帧复核'
        run._set('waiting', detail)
        self._publish_stop()
        self._set_phase('waiting', detail)
        return True

    def tick(self, *, line_sample=None):
        run = self.run
        if run is None:
            return False
        now = time.monotonic()
        if self.phase == 'preparing':
            ok, code, message = self._prepare_check(now)
            if code in ('IMU_FREEZE_ACK_TIMEOUT',):
                self._finish('stopped', code, message)
                return True
            if not ok:
                self._publish_stop()
                if now >= self._prepare_deadline:
                    self._finish('stopped', code, message)
                    return True
                self._set_phase('preparing', message)
                return True
            if code == 'IMU_FREEZE_ACK':
                self._publish_stop()
                self.message = message
                return True
            self.message = '准备检查通过，等待稳定入口观测'
            self._set_phase('waiting')
            self._record_event('prepared')
        sample = self.observation()
        capture_recheck = (self._mission is not None and not run.moved
                           and now - run.started > ENTRY_CONFIRM_SECONDS)
        evaluation = self.evaluate(during_run=run.moved, capture=capture_recheck)
        if self._mission is None and (self._record or {}).get('manual_near_override'):
            evaluation = manual_near_entry(evaluation)
        health_codes = {b.get('code') for b in
                        self.health(during_run=True)['blockers']}
        odom_at = getattr(self.node, '_odom_mono', None)
        motion = dict(vx=getattr(self.node, '_odom_vx', None),
                      wz=getattr(self.node, '_odom_wz', None),
                      age=(now-odom_at if odom_at is not None else float('inf')))
        if not run.moved:
            blockers = evaluation['blockers']
            if blockers:
                self._publish_stop()
                self._set_phase('waiting', blockers[0]['message'])
                if now - run.started > ENTRY_CONFIRM_SECONDS:
                    self.record_entry_decision(evaluation, 'generic_entry_recheck', run.run_id)
                    self._finish('rejected', blockers[0].get('code', 'NOT_READY'),
                                 blockers[0].get('message', '未满足启动条件'))
                    return True
                return True
        else:
            blockers = self._run_gate(evaluation)
            matched = sample and evaluation.get('observation_stamp') == str(sample['stamp'])
            fov_only = (self._mission is not None and len(blockers) == 1
                        and blockers[0]['code'] == 'ENTRY_FOV_MARGIN')
            if fov_only and matched and run.latch_fov_stop(sample, now):
                if self._record is not None and 'fov_stop' not in self._record:
                    self._record['fov_stop'] = self._decision_frame(sample)
            elif (fov_only and matched and not health_codes
                  and self._terminal_yaw_spike(sample, now, line_sample, motion)):
                # One-way stop. Never feed the suspect frame to the controller
                # or extend the deadline on a repeated or second bad frame.
                run._endpoint_since = now
                run._reset_stability()
                self._fov_recheck = dict(
                    stamp=sample['stamp'], message=blockers[0]['message'],
                    deadline=min(now + FOV_RECHECK_SECONDS,
                                 run.started + run.config['max_duration'],
                                 run.last_valid + run.config['abort_timeout']))
                self._record_event('fov_recheck_started', frame=self._decision_frame(sample),
                                   previous=self._decision_frame(self._approach_frames[-1][0]),
                                   wheel_wz=motion['wz'])
            elif blockers and not (fov_only and self._fov_recheck
                                   and not self._fov_recheck.get('recovered')):
                blocker = blockers[0]
                self._finish('stopped', blocker.get('code', 'RUN_BLOCKED'),
                             blocker.get('message', '运行条件失效，已停车'))
                return True
            if self._fov_recheck and self._hold_fov_recheck(
                    sample, now, matched and not health_codes, line_sample):
                return True
        intrinsics = self.intrinsics()
        view = (dict(intrinsics=intrinsics, width=self.camera.get('width'),
                     height=self.camera.get('height'))
                if intrinsics and self.camera.get('width') and self.camera.get('height') else None)
        line_pose = None
        if run.strategy == LINE_STRATEGY:
            if line_sample is None:
                line_sample = self.line_pose_sample()
            if line_sample['valid']:
                line_pose = (line_sample['x'], line_sample['y'], line_sample['yaw'])
        phase, v, w = run.step(sample, now, ready=not health_codes, view=view,
                               motion=motion, line_pose=line_pose)
        if (phase == 'approaching' and self._mission is not None and line_pose
                and sample['stamp'] == run.last_stamp
                and (not self._approach_frames
                     or sample['stamp'] > self._approach_frames[-1][0]['stamp'])):
            self._approach_frames.append((sample, line_pose[2]))
        entry = run.control.get('line_entry')
        if entry is not None and run.run_id != getattr(self, '_traced_line_entry_run', None):
            self._traced_line_entry_run = run.run_id
            allowed = not (entry['lateral_exceeded'] or entry['correction_exceeded'])
            self.record_entry_decision({
                'can_start': allowed, 'code': 'READY' if allowed else 'OUTSIDE_ENTRY',
                'decision_frame': self._decision_frame(sample),
                'decision_limits': {**entry, 'target_distance_m': self._run_config['target_distance'],
                                    'target_lateral': self._run_config['target_lateral'],
                                    'target_yaw_deg': self._run_config['target_yaw_deg']},
            }, 'first_line', run.run_id)
        self._record_progress(run, sample, now, (v, w),
                              terminal=phase in TERMINAL_PHASES)
        # The old sampled shadow planner can exceed a control tick on its
        # first call and uses a different observation model. Keep it available
        # for explicit offline comparisons, outside the live velocity loop.
        if phase in TERMINAL_PHASES:
            message = MESSAGES.get(phase, phase)
            if phase == 'outside_entry' and run.control.get('line_reason'):
                message = run.last['detail']
            if phase == 'alignment_required' and run.last.get('detail'):
                message += '；'+run.last['detail']
            if phase in ('stalled', 'timeout', 'alignment_required', 'too_close'):
                arrival = run.arrival(sample, now)
                unmet = []
                for key, label, scale, unit in (
                        ('distance', '标签距离', 100., 'cm'),
                        ('lateral', '横向', 100., 'cm'),
                        ('yaw_deg', '角度', 1., '°')):
                    axis = arrival['axes'][key]
                    if axis['measured'] is not None and not axis['within_tolerance']:
                        unmet.append(f'{label} {axis["measured"] * scale:.1f}{unit}'
                                     f'，目标 {axis["target"] * scale:.1f}'
                                     f'±{axis["tolerance"] * scale:.1f}{unit}')
                if unmet:
                    message += '；未达标：' + '；'.join(unmet)
            self._finish(phase, phase.upper(), message)
            return True
        if phase == 'approaching':
            near = (sample and
                    sample['distance'] <= self._run_config['target_distance']
                    + self._run_config['final_zone'])
            self._set_phase('approaching' if near else 'centering',
                            MESSAGES['approaching' if near else 'centering'])
        elif phase == 'settling':
            self._set_phase('settling')
        elif phase == 'waiting':
            self._set_phase('waiting', run.last.get('detail') or MESSAGES['waiting'])
        elif phase == 'blocked':
            self._set_phase('waiting')
        command = Twist()
        command.linear.x, command.angular.z = v, w
        self._publish(command)
        return True

    def _record_progress(self, run, sample, now, command, terminal=False):
        # Bounded, 2 Hz evidence: requested speed is not measured chassis speed.
        if not terminal and now - getattr(self, '_progress_record_at', -1e9) < .5:
            return
        self._progress_record_at = now
        odom_at = getattr(self.node, '_odom_mono', None)
        odom_age = max(0., now - odom_at) if odom_at is not None else None
        self._record_event(
            'progress', phase=run.last['phase'],
            elapsed=round(now - run.started, 3),
            observation={key: sample[key] for key in (
                'distance', 'raw_distance', 'lateral', 'yaw_deg', 'age', 'stamp_str')
                if key in sample}
            if sample else None,
            requested_command={'linear_m_s': command[0], 'angular_rad_s': command[1]},
            odom={'linear_m_s': getattr(self.node, '_odom_vx', None),
                  'angular_rad_s': getattr(self.node, '_odom_wz', None),
                  'age': odom_age},
            arrival=run.arrival(sample, now), terminal_pose_control=dict(run.control))

    def _update_shadow(self, sample, now, command):
        # A NAV_DOCK task executes the accepted servo, never the candidate
        # planner. Its first ~142 ms computation on the board already exceeds
        # the 50 ms tick before the post-hoc budget guard can disable it.
        # Keep candidate comparisons in explicit standalone commissioning.
        if self._mission is not None:
            return
        if sample is None or now - self._shadow_at < SHADOW_PERIOD_SECONDS:
            return
        if self._run_config is None or self._shadow_disabled:
            return
        self._shadow_at = now
        started = time.perf_counter()
        try:
            plan = docking_controller.shadow_plan(
                self._run_config, sample, self.intrinsics(),
                self.camera.get('width'), self.camera.get('height'),
                target_z=self._run_config['target_distance'],
                current_command=command)
        except (ValueError, TypeError, ZeroDivisionError):
            plan = None
        elapsed = time.perf_counter() - started
        if elapsed > SHADOW_BUDGET_SECONDS:
            # The shadow controller must never eat into the 20 Hz control
            # budget; one overrun disables it for the rest of the run.
            self._shadow_disabled = True
            self.shadow = {'solution': False, 'reason': 'COMPUTE_BUDGET',
                           'v': 0., 'w': 0., 'elapsed_ms':
                           round(elapsed * 1000., 1)}
            self._record_event('shadow_budget_exceeded',
                               elapsed_ms=round(elapsed * 1000., 1))
            self.node._warn('影子控制器计算超预算，已停用（不影响车辆控制）')
            return
        if plan is not None:
            plan['legacy_command'] = [round(command[0], 4),
                                      round(command[1], 4)]
            plan['agrees'] = (plan.get('solution')
                              and abs(plan['v'] - command[0]) <= .005)
            plan['elapsed_ms'] = round(elapsed * 1000., 1)
        self.shadow = plan

    def _publish(self, command):
        publish = getattr(self.node, 'publish_motion', None)
        if publish is not None:
            publish(command)
        else:
            self.node.cmd_pub.publish(command)

    def _publish_stop(self):
        command = Twist()
        command.linear.x = command.angular.z = 0.
        self._publish(command)

    # ------------------------------------------------------------------
    # Terminal handling
    # ------------------------------------------------------------------
    def _finish(self, phase, code, message):
        run = self.run
        if run is None:
            return
        success = phase == 'docked'
        mission = self._mission
        if mission is not None and success:
            # The docking page's wording is wrong for a task: the mission is
            # still running and the reverse return is next.
            message = '精停达标并停稳，任务继续倒车返航'
        self.run = None
        self._set_phase('stopping', MESSAGES['stopping'])
        settings_view = self._settings_view()
        result = {
            'run_id': run.run_id,
            'outcome': ('docked' if success
                        else ('rejected' if not run.moved else 'stopped')),
            'phase': phase,
            'code': code,
            'message': message,
            # Plan 112 S1/S2: keep the terminal planner diagnosis (search
            # status, candidate counts, rejection histogram, margins) with the
            # run record instead of burying it in the free-text message.
            'reason': (run.control or {}).get('reason'),
            'root_cause': ((run.control or {}).get('reason') or code),
            'control': dict(run.control),
            'started_at': _wall() - (time.monotonic() - run.started),
            'finished_at': _wall(),
            'duration': round(time.monotonic() - run.started, 2),
            # Report the revision/hash this run really executed.  In mission
            # mode that is the frozen snapshot, not the debug page's file.
            'config_revision': settings_view['revision'],
            'config_hash': settings_view['config_hash'],
            'mission_mode': mission is not None,
            'operation_id': (self.operation or {}).get('id', ''),
            'entry': (self._record or {}).get('entry'),
            'final_observation': self._sample_summary(),
            'arrival': run.arrival(self.observation(), time.monotonic()),
            'shadow': self.shadow,
            'stop_confirmed': False,
            'moved': run.moved,
        }
        self.result = result
        self._note_operation(result['operation_id'], 'finished', message)

        def after_stop():
            result['stop_confirmed'] = True
            self.phase = 'docked' if success else 'stopped'
            self.message = message
            self._write_record()
            if mission is not None:
                # The touchdown is an intermediate result: only the mission
                # owner may advance to the return segment and eventually write
                # SUCCEEDED / AT_DOCK (plan 70 §6.3).
                self._mission = None
                callback = mission.get('on_success' if success
                                       else 'on_failure')
                if callable(callback):
                    try:
                        callback(result)
                    except Exception as error:  # noqa: BLE001 - stop is proven
                        self.node._error(f'任务精停回调失败: {error}')
                else:
                    self.node.state = 'DOCKED' if success else 'IDLE'
                return
            if success:
                self.node.state = 'DOCKED'
                self.node.target_station = None
            self.node._info(message)

        self._publish_stop()
        begin_stop = getattr(self.node, 'begin_stop', None)
        if begin_stop is None:
            # Test double / older controller: there is no stop state machine
            # to drive, so hold one zero command and declare the stop.
            result['stop_confirmed'] = True
            self.phase = 'docked' if success else 'stopped'
            if mission is not None:
                self._mission = None
                callback = mission.get('on_success' if success
                                       else 'on_failure')
                if callable(callback):
                    callback(result)
                return
            self.node.state = 'DOCKED' if success else 'IDLE'
            self.node.target_station = None
            self._write_record()
            return
        begin_stop(
            kind='dock_mission' if mission is not None else 'docking',
            ident=run.run_id,
            # A mission stays RUNNING through this internal handover; the slot
            # is not released and no second task may claim it.
            final_state=('RUNNING' if mission is not None and success
                         else ('FAILED' if not success else 'SUCCEEDED')),
            message=message, reason_code=code, phase=phase,
            callback=after_stop, failure_phase=phase, trigger_code=code,
            keep_mission=mission is not None)

    def _sample_summary(self):
        sample = self.observation()
        if not sample:
            return None
        keys = ('distance', 'raw_distance', 'distance_profile', 'lateral',
                'yaw_deg', 'range', 'margin', 'age', 'stamp_str', 'corners')
        return {key: sample[key] for key in keys if key in sample}

    # ------------------------------------------------------------------
    # Runs records
    # ------------------------------------------------------------------
    def _record_path(self):
        return self.settings.path.with_name('docking_runs.jsonl')

    def _start_record(self, run_id, settings_snapshot, evaluation, info,
                      request_id):
        self._approach_frames.clear()
        self._fov_recheck = None
        self._progress_record_at = -1e9
        config = settings_snapshot['config']
        self._record = {
            'schema_version': SCHEMA_VERSION,
            'run_id': run_id,
            'operation_id': request_id,
            'started_at': _wall(),
            'config': config,
            'config_revision': settings_snapshot['revision'],
            'config_hash': settings_snapshot['config_hash'],
            'forward_strategy': getattr(self.run, 'strategy', ''),
            'debug_dock_id': (self._debug_dock or {}).get('node_id', '') if self._mission is None else '',
            'effective_target_z': info.get('target_z'),
            'calibration_status': info.get('calibration_status'),
            'manual_near_override': any(
                item['code'] == 'MANUAL_NEAR_OVERRIDE'
                for item in evaluation['warnings']),
            'entry': {
                'can_start': evaluation.get('can_start'),
                'code': evaluation.get('code'),
                'blockers': evaluation.get('blockers'),
                'warnings': evaluation.get('warnings'),
                'observation_stamp': evaluation.get('observation_stamp'),
            },
            'events': [],
        }
        if self._corrects_distance(config):
            self._record['distance_profile'] = self.distance_profile

    def _record_event(self, kind, **fields):
        record = self._record
        if record is None:
            return
        events = record.setdefault('events', [])
        events.append({'at': _wall(), 'kind': kind, **fields})
        if len(events) > 500:
            del events[:len(events) - 500]

    def _write_record(self):
        record = self._record
        if record is None:
            return
        record = dict(record)
        record['finished_at'] = _wall()
        record['result'] = {key: self.result.get(key) for key in (
            'outcome', 'phase', 'code', 'message', 'stop_confirmed',
            'duration', 'arrival') if self.result}
        record['shadow'] = self.shadow
        record['final_observation'] = (self.result or {}).get('final_observation')
        self._record = record

        def writer():
            try:
                with self._record_lock:
                    path = self._record_path()
                    path.parent.mkdir(parents=True, exist_ok=True)
                    try:
                        if path.stat().st_size > RUN_RECORD_LIMIT_BYTES:
                            os.replace(path, path.with_suffix('.1.jsonl'))
                    except OSError:
                        pass
                    line = json.dumps(record, ensure_ascii=False,
                                      allow_nan=False, separators=(',', ':'))
                    with open(path, 'a', encoding='utf-8') as stream:
                        stream.write(line + '\n')
            except (OSError, TypeError, ValueError):
                pass

        threading.Thread(target=writer, daemon=True,
                         name='docking-record').start()

    def export_report(self):
        return {'generated_at': _wall(), 'runtime': self.snapshot(),
                'run': self._record, 'result': self._current_result()}

    # ------------------------------------------------------------------
    # Calibration
    # ------------------------------------------------------------------
    def _calibration_command(self, request):
        request_id = request.get('request_id', '')
        action = request.get('action')
        if self.run is not None:
            raise ValueError('测试运行中不能标定')
        if self.node.state not in ('IDLE', 'DOCKED'):
            raise ValueError('车辆必须空闲才能标定')
        if action == 'point':
            sample = self.observation()
            if not sample or sample['age'] > self.settings.snapshot()[
                    'config']['lost_timeout']:
                self.calibration_message = '没有新鲜标签观测，未记录标定点'
                raise ValueError(self.calibration_message)
            if sample.get('margin') is not None and sample['margin'] < .03:
                self.calibration_message = '标签距画面边缘过近，未记录标定点'
                raise ValueError(self.calibration_message)
            raw_z = sample.get('raw_distance', sample['distance'])
            try:
                count = self.settings.calibration.add_point(
                    request.get('gap_m'), raw_z,
                    sample['yaw_deg'], sample.get('margin'))
            except ValueError as error:
                self.calibration_message = str(error)
                raise
            self.calibration_message = (
                f'已记录第 {count} 个标定点（间隙 '
                f'{float(request["gap_m"]) * 1000:.0f} mm，z='
                f'{raw_z:.3f} m），至少 3 个不同间隙后保存')
            self._note_operation(request_id, 'applied', self.calibration_message)
        elif action == 'fit':
            model = self.settings.calibration.fit(
                calibration_config_hash(self.settings.snapshot()['config']))
            if model.get('valid'):
                self.calibration_message = (
                    f'标定有效：offset {model["offset_m"]:.3f} m，'
                    f'下限 {model["validated_min_z_m"]:.3f} m')
                self._note_operation(request_id, 'applied',
                                     self.calibration_message)
            else:
                self.calibration_message = model.get('error', '标定无效')
                self._note_operation(request_id, 'rejected',
                                     self.calibration_message)
        elif action == 'remove':
            try:
                count = self.settings.calibration.remove_last()
            except ValueError as error:
                self.calibration_message = str(error)
                raise
            self.calibration_message = f'已删除最后一点，剩余 {count} 点'
            self._note_operation(request_id, 'applied', self.calibration_message)
        elif action == 'reset':
            self.settings.calibration.reset()
            self.calibration_message = '标定已清除'
            self._note_operation(request_id, 'applied', self.calibration_message)
        else:
            raise ValueError('未知标定操作')

    # ------------------------------------------------------------------
    # Detector process
    # ------------------------------------------------------------------
    def start_detector(self):
        if self.child is not None:
            raise ValueError('调试识别已启动；修改 ID／尺寸后请先停止再启动')
        if self.node.count_publishers('/aruco_single/marker') or self.params.service_is_ready():
            raise ValueError('已有外部检测器；请先停止它，避免重复识别节点')
        if time.monotonic() - self.camera_time > 2. or not self.camera.get('calibrated'):
            raise ValueError('请先启动相机，并等待有效内参')
        c = validate_config(self._settings_view()['config'])
        frame = self.camera['frame']
        command = ['ros2', 'run', 'aruco_ros', 'single', '--ros-args',
                   '-r', '__node:=aruco_single',
                   # Docking consumes camera-frame marker messages directly.
                   # Keep the detector's high-rate TF off the navigation FIFO.
                   '-r', '/tf:=/aruco_single/tf',
                   '-r', '/image:=/camera/color/image_raw',
                   '-r', '/camera_info:=/camera/color/camera_info']
        params = {'marker_id': c['marker_id'], 'marker_size': c['marker_size'],
                  'detection_mode': 'DM_FAST',
                  'camera_frame': frame, 'reference_frame': frame,
                  'marker_frame': 'aruco_marker_frame',
                  'image_is_rectified': 'true'}
        for key, val in params.items():
            command.extend(['-p', f'{key}:={val}'])
        self.child = subprocess.Popen(
            command, stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL, start_new_session=True)
        self.child_config, self.stopping = c, 0.
        self.sample, self.detector_time = None, 0.
        self.entry.reset()
        self.message = '识别进程已启动，等待实际参数和标签；车辆保持静止'

    def stop_detector(self):
        if self.child and self.child.poll() is None:
            try:
                os.killpg(self.child.pid, signal.SIGTERM)
                self.stopping = time.monotonic()
            except ProcessLookupError:
                pass
        elif self.node.count_publishers('/aruco_single/marker'):
            raise ValueError('这是外部识别节点，请通过其服务停止；本窗口不终止外部进程')

    def cancel(self):
        if self.run is not None:
            run = self.run
            self.run = None
            emergency = bool(getattr(self.node, 'estop_active', False))
            self.result = {
                'run_id': run.run_id,
                'outcome': 'fault' if emergency else 'canceled',
                'phase': 'stopped', 'code': 'ESTOP' if emergency
                else 'CANCELED',
                'message': '急停触发，调试已停止' if emergency else '调试已停止',
                'stop_confirmed': False,
                'finished_at': _wall(), 'duration': round(
                    time.monotonic() - run.started, 2),
            }
            self._set_phase('stopped', self.result['message'])
            self._record_event('canceled', estop=emergency)
            self._write_record()

    def confirm_canceled(self):
        """Called after the shared stop state machine confirmed the stop."""

        if self.result is not None:
            self.result['stop_confirmed'] = True
            self._write_record()

    def close(self):
        self.cancel()
        if self.child is not None and self.child.poll() is None:
            self.stop_detector()
            try:
                self.child.wait(timeout=3.)
            except subprocess.TimeoutExpired:
                os.killpg(self.child.pid, signal.SIGKILL)
                self.child.wait(timeout=2.)
