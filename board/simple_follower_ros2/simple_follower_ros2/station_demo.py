#!/usr/bin/env python3
"""S100 station controller shared by terminal and web clients.

站点坐标不再写死在代码里：默认从
`~/wheeltec_ros2/src/wheeltec_robot_nav2/routes/stations.yaml` 读取
（用 `station_teach` 在新地图上标定生成）。文件缺失时回退到旧场地内置表，
保证升级期间 station-web 不会因为找不到配置而起不来。
"""

import json
import math
import os
import queue
import signal
import threading
import time
from collections import deque

import rclpy
import yaml
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from nav2_msgs.action import NavigateToPose
from nav2_msgs.srv import SaveMap
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import Imu, LaserScan
from std_msgs.msg import Bool, String
from std_srvs.srv import Empty, Trigger
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer
from visualization_msgs.msg import Marker

from simple_follower_ros2.imu_bias import BiasHealthMonitor
from simple_follower_ros2.monitor_switch import monitor, DISABLED
from simple_follower_ros2 import implementation_id as runtime_identity
from simple_follower_ros2.docking_debug import LINE_STRATEGY
from simple_follower_ros2 import dock_pose_evidence
from simple_follower_ros2.dock_mission import (
    FAILURE_CODES as DOCK_FAILURE_CODES,
    HANDOVER_TOLERANCE_M,
    REAR_KEY_HALF_ANGLE_RAD,
    REAR_KEY_MAX_BLIND_GAP_RAD,
    REAR_MAX_BLIND_GAP_RAD,
    DockMission,
    DockMissionError,
    dock_snapshot_hash,
    dock_sequence_hash,
    rear_scan_status,
    validate_dock_snapshot,
)
from simple_follower_ros2.localization_health import (
    LocalizationTracker,
    Thresholds,
)
from simple_follower_ros2.motion_trace import (
    TraceWriter,
    boot_id,
    source_fingerprint,
    system_sample,
)
from simple_follower_ros2.motion_supervisor import (
    ACK_TOPIC,
    POLICY_TOPIC,
    ImuPolicyBridge,
    ProtocolError,
    parked_learning_blockers,
    parse_ack,
)
from simple_follower_ros2.teleop import TeleopVelocityController
from simple_follower_ros2.topology import hash_route_payload
from simple_follower_ros2.navigation_pilot import (
    PILOT_LEGACY,
    PILOT_V3,
    PILOT_V3_ENABLE_ENV,
    PILOT_V3_SHADOW,
    NavigationPilotV3,
    OrdinaryArrivalPilot,
    ShadowRun,
    normalize_pilot_mode,
    pilot_mode_known,
    route_failure_reason_code,
    start_refusal,
)
from simple_follower_ros2.ordinary_arrival import (
    CONFIG_ENV as ORDINARY_STOP_CONFIG_ENV,
    EXECUTION_PROFILE_NAV_LINE_STOP_V2,
    EXECUTION_PROFILE_NAV_LINE_STOP_V25,
    LINE_STOP_PROFILES,
    FAIL_CONFIG_STALE,
    FAIL_CONTRACT_UNSUPPORTED,
    FAIL_IMPLEMENTATION_MISMATCH,
    FAIL_POLICY_UNSUPPORTED,
    FAIL_PROFILE_MISMATCH,
    FAIL_PROFILE_UNSUPPORTED,
    FAIL_TURN_NOT_ALLOWED,
    GUIDANCE_POLICY_LINE_CAPTURE_V1,
    MotionSample,
    OrdinaryStopError,
    POLICY_INCOMING_HEADING_V2,
    SUPPORTED_CONTRACTS,
    bind_line_stop_config,
    expand_execution_profile,
    load_config,
    normalize_arrival_policy,
    normalize_contract_version,
    unconfigured_readiness,
    validate_line_snapshot,
    validate_snapshot,
)
from simple_follower_ros2.line_capture_pilot import LineCapturePilot
from simple_follower_ros2.conveyor_control import (
    ChassisMotionGuard, ConveyorOperationLog, InterlockedOutputs, WorkPermit,
)
from simple_follower_ros2.conveyor_manual import parse_manual_payload
from simple_follower_ros2.conveyor_tasks import (
    ConveyorTaskRunner, ConveyorTaskStore,
)
from simple_follower_ros2.topology_entry import (
    ENTRY_TOLERANCE, ENTRY_WAYPOINT_TOLERANCE, ENTRY_STOP_TOLERANCE,
)
from simple_follower_ros2.waypoint_pilot import (
    PilotLimits, RouteData, Waypoint,
    ROUTE_NAME_PATTERN,
    PilotState,
    Pose2D,
    RouteError,
    WaypointPilot,
    load_route,
    resolve_route_file,
    route_data_from_payload,
    scan_has_obstacle,
)
from simple_follower_ros2.web_backend.commands import Command
from simple_follower_ros2.web_backend.lifecycle import GenerationCounter


STATIONS_FILE = os.path.expanduser(
    '~/wheeltec_ros2/src/wheeltec_robot_nav2/routes/stations.yaml')
ROUTES_DIR = os.path.dirname(STATIONS_FILE)

# Plan 54 G3: odometry is collected with its pose, frame and both clocks so the
# trace can pair it with the exact map pose the control loop drove with.
ODOM_POSE_BUFFER_SECONDS = 10.0
ODOM_POSE_MAXLEN = 600
#: A pair older/newer than this is not "the same instant" and is reported as
#: unavailable instead of being silently used (the review's latest-TF mistake).
ODOM_PAIR_TOLERANCE_S = 0.12
#: Receiving clock age above which a buffered pose is stale even if its source
#: stamp happens to be close (clock jump / frozen driver).
ODOM_POSE_STALE_S = 1.0

# 旧场地（2026-07）内置表，仅在没有 stations.yaml 时兜底
LEGACY_STATIONS = {
    'a': {'x': -0.661, 'y': 6.021, 'oz': 0.678, 'ow': 0.735},
    'b': {'x': 0.346, 'y': 6.231, 'oz': -0.040, 'ow': 0.999},
    'c': {'x': -1.637, 'y': 6.583, 'oz': 0.997, 'ow': 0.077},
}


def yaw_to_quaternion(yaw):
    return math.sin(yaw / 2.0), math.cos(yaw / 2.0)


def _rounded(value, digits=4):
    """Round for evidence, or ``None`` when the value is missing/not finite."""

    try:
        number = float(value)
    except (TypeError, ValueError):
        return None
    if not math.isfinite(number):
        return None
    return round(number, digits)


def quaternion_to_yaw(oz, ow):
    return 2.0 * math.atan2(oz, ow)


def load_site(path=None):
    """读取站点表，返回 (stations_dict, site_dict)。

    stations_dict: name -> {x, y, oz, ow, yaw, enabled, dock, dock_distance}
    site_dict:     {dock_mode, dock_distance, frame_id, source}

    文件不存在 -> 回退旧场地内置表（enabled=True，保持旧行为）。
    """
    path = path or STATIONS_FILE
    site = {'dock_mode': 'aruco', 'dock_distance': 0.25,
            'frame_id': 'map', 'source': 'builtin'}
    stations = {}

    try:
        with open(path, 'r', encoding='utf-8') as handle:
            data = yaml.safe_load(handle) or {}
    except FileNotFoundError:
        for name, item in LEGACY_STATIONS.items():
            entry = dict(item)
            entry.update({'name': name, 'enabled': True, 'dock': None,
                          'dock_distance': None,
                          'yaw': quaternion_to_yaw(item['oz'], item['ow'])})
            stations[name] = entry
        return stations, site

    site['source'] = path
    site['dock_mode'] = str(data.get('dock_mode', site['dock_mode'])).lower()
    site['dock_distance'] = float(data.get('dock_distance', site['dock_distance']))
    site['frame_id'] = str(data.get('frame_id', site['frame_id']))

    for item in data.get('stations', []):
        name = str(item.get('name', '')).lower()
        if not name:
            continue
        if 'yaw' in item:
            yaw = float(item['yaw'])
            oz, ow = yaw_to_quaternion(yaw)
        else:
            oz = float(item.get('oz', 0.0))
            ow = float(item.get('ow', 1.0))
            yaw = quaternion_to_yaw(oz, ow)
        dock = item.get('dock')
        stations[name] = {
            'name': name,
            'x': float(item.get('x', 0.0)),
            'y': float(item.get('y', 0.0)),
            'oz': oz,
            'ow': ow,
            'yaw': yaw,
            'enabled': bool(item.get('enabled', True)),
            'dock': str(dock).lower() if dock else None,
            'dock_distance': (float(item['dock_distance'])
                              if 'dock_distance' in item else None),
        }
    return stations, site


STATIONS, SITE = load_site()

DOCK_DISTANCE_DEFAULT = 0.25
DOCK_DISTANCE_TOLERANCE = 0.02
DOCK_STABLE_FRAMES = 3
LEGACY_COMMAND_TICK_LIMIT = 8
ANGULAR_GAIN = 0.5
LINEAR_GAIN = 0.3
MIN_LINEAR = 0.03
MAX_ANGULAR = 0.4
MAX_LINEAR = 0.15
CAMERA_IMAGE_TOPIC = '/camera/color/image_raw'
ARUCO_MARKER_TOPIC = '/aruco_single/marker'
AMCL_POSE_TOPIC = '/amcl_pose'
IMU_BIAS_READY_TOPIC = '/imu/bias_ready'
IMU_DATA_EKF_TOPIC = '/imu/data_ekf'
AMCL_FRESH_SECONDS = 2.0
MISSION_START_TOLERANCE = 0.35
# P2 PREPARING: wait for short-lived health, but start only after a continuous
# healthy second, and never longer than this budget.
POSE_WAIT_SECONDS = 10.0
PREPARE_HEALTHY_SECONDS = 1.0
# P2: a task only reaches a terminal state after the robot is provably stopped.
STOP_HOLD_SECONDS = 0.5
STOP_TIMEOUT_SECONDS = 2.0
STOP_LINEAR_LIMIT = 0.01
STOP_ANGULAR_LIMIT = 0.01
ODOM_STALE_SECONDS = 0.5
# Each zero-speed hold needs room for TF recovery, then 0.5 s of fresh
# wheel evidence on both clocks, plus the sampling delay at either end.
RETURN_RECOVERY_SECONDS = 1.6
RETURN_MAX_RECOVERIES = 2
RETURN_TF_WAIT_DEFAULT_SECONDS = 0.75
RETURN_TF_WAIT_MAX_SECONDS = 1.2
RETURN_TF_WAIT_ENV = 'S100_RETURN_TF_WAIT_SECONDS'


def _configured_return_tf_wait_seconds(value):
    try:
        seconds = float(value) if value is not None else RETURN_TF_WAIT_DEFAULT_SECONDS
    except (TypeError, ValueError):
        return RETURN_TF_WAIT_DEFAULT_SECONDS
    if not math.isfinite(seconds) or seconds <= 0. or seconds > RETURN_TF_WAIT_MAX_SECONDS:
        return RETURN_TF_WAIT_DEFAULT_SECONDS
    return seconds


RETURN_TF_WAIT_SECONDS = _configured_return_tf_wait_seconds(
    os.environ.get(RETURN_TF_WAIT_ENV))
RETURN_WAIT_ERRORS = {
    'fused_pose_recovery_timeout': (
        f'零速等待 {RETURN_RECOVERY_SECONDS:g} 秒后仍未同时满足位姿与停稳条件，已停止返航'),
    'fused_pose_retry_limit': (
        f'本段倒车已恢复 {RETURN_MAX_RECOVERIES} 次，融合位姿再次过期，已停止返航'),
}
ACTIVE_MOTION_STATES = ('PREPARING', 'COARSE', 'FINE', 'CANCELING',
                        'STOPPING',
                        # Plan 72 P2: the dock mission owns the slot from the
                        # coarse stop until AT_DOCK.  These states are active so
                        # no second task can start and the idle health probe
                        # does not run twice per tick.
                        'DOCK_ALIGN', 'DOCK_WAIT', 'DOCKING', 'RETURN',
                        'CONVEYOR_TASK',
                        # Plan 79: the visual experiment return and its optional
                        # handover-area turn are part of the same active slot.
                        'RETREAT_VISUAL', 'RETURN_TURN')
#: Plan 72 P2: return monitoring constants.  They are *bounds*, not tuned
#: control gains: the return law itself lives in ``dock_mission.py``.
REAR_STOP_DISTANCE_M = 0.30
REAR_HALF_ANGLE_RAD = math.radians(60.0)
DOCK_ALIGN_MAX_RATE = 0.25
DOCK_PHASE_TRACE_SECONDS = 0.1
#: Plan 79: distinct fresh camera stamps required before the handover visual
#: reference is frozen.  It matches the docking entry's stability floor, so a
#: single replayed frame can never become the reference.
DOCK_REFERENCE_FRAMES = 5

# V2.1 localization chain.  Only the two dynamic edges the controller
# actually consumes are tracked; /tf carries several publishers and
# demanding a single one would be wrong (plan section 3.2).  Static TF is
# configuration, never age-checked.
TF_REQUIRED_EDGES = (('map', 'odom_combined'),
                     ('odom_combined', 'base_footprint'))
TF_QOS_DEPTH = 24
CONTROL_PERIOD_SECONDS = 0.05
SCAN_STALE_SECONDS = 1.0
PREPARE_MIN_NEW_STAMPS = 5
TRACE_ENABLE_ENV = 'S100_TRACE'
# V3 S0 (2026-11-03): a frozen bias leaves a ~1e-4 rad/s residual that the EKF
# integrates into 0.6 deg/min of heading drift (measured 6.06 deg in 10 min).
# Allow residual learning only while the controller is safely IDLE; any task,
# docking, stop or fault immediately publishes allow_residual=false.  Set the
# environment variable to 0 to restore the previous deny-by-default behaviour
# without a code change (rollback switch for the 10-minute drift acceptance).
IDLE_RESIDUAL_ENABLE_ENV = 'S100_IMU_IDLE_RESIDUAL'
# P0 (2026-11-02): a recorder fault is counted, warned at most this often and
# never allowed to interrupt stopping or control.
TRACE_WARN_INTERVAL_SECONDS = 5.0
# S2 interlock: a mission snapshot may ask for ``navigation_v3``, but the
# controller only drives with it when someone deliberately enabled it on this
# board (``PILOT_V3_ENABLE_ENV`` lives with the controller so the rule is
# unit tested).  A database row or an HTTP client must not be able to turn a
# new control law on by itself (plan 11.2: "只启用明确选中的测试任务").
#: Shadow runs publish nothing, so they need no interlock; the report recorded
#: by a shadow run is the prerequisite for asking for the interlock.
SHADOW_TRACE_PERIOD_SECONDS = 0.2


def _config_file_signature(path=None):
    """``(mtime_ns, size)`` of the live permission file, or ``None``.

    Plan 52 R3: one ``stat`` per control cycle lets the running safety gate notice
    a revoked or replaced permission file without parsing it again, so the check
    costs microseconds and never blocks the control period.
    """

    raw = path if path is not None else os.environ.get(
        ORDINARY_STOP_CONFIG_ENV, '')
    raw = str(raw or '').strip()
    if not raw:
        return None
    try:
        stat = os.stat(os.path.expanduser(raw))
    except OSError:
        return None
    return (int(stat.st_mtime_ns), int(stat.st_size))


def _env_flag(name, default):
    """Read a boolean environment switch; anything unrecognised keeps default."""

    raw = os.environ.get(name)
    if raw is None:
        return bool(default)
    text = str(raw).strip().lower()
    if text in ('1', 'on', 'true', 'yes', 'enabled'):
        return True
    if text in ('0', 'off', 'false', 'no', 'disabled'):
        return False
    return bool(default)

STATUS_MAP = {
    0: 'UNKNOWN',
    1: 'ACCEPTED',
    2: 'EXECUTING',
    3: 'CANCELING',
    4: 'SUCCEEDED',
    5: 'CANCELED',
    6: 'ABORTED',
}


class StationController(Node):
    def __init__(self, enable_keyboard=True):
        super().__init__('station_controller')
        self.return_timing = None
        timing_dir = os.environ.get('S100_RETURN_TIMING_DIR')
        if timing_dir and not DISABLED.exists():
            from simple_follower_ros2.return_timing import ReturnTiming
            self.return_timing = ReturnTiming(timing_dir)
        monitor.station_enabled = self.return_timing is not None
        self.declare_parameter('stations_file', STATIONS_FILE)
        self.declare_parameter('dock_mode', '')      # 空 = 用 yaml 里的全局值
        self.declare_parameter('dock_distance', 0.0)  # 0 = 用 yaml 里的全局值
        # AMCL stamps map->odom_combined in the future by
        # transform_tolerance.  The value must match the running AMCL
        # configuration; it is declared, not guessed, so that edge's age is
        # labelled inferred instead of pretending to be a publish time.
        self.declare_parameter('amcl_transform_tolerance', 1.0)

        self.stations_file = str(self.get_parameter('stations_file').value)
        self.stations, self.site = load_site(self.stations_file)

        override_mode = str(self.get_parameter('dock_mode').value).lower()
        if override_mode:
            self.site['dock_mode'] = override_mode
        override_distance = float(self.get_parameter('dock_distance').value)
        if override_distance > 0.0:
            self.site['dock_distance'] = override_distance

        self.nav_client = ActionClient(self, NavigateToPose, '/navigate_to_pose')
        self.tf_buffer = Buffer()
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', QoSProfile(depth=10))
        # One /tf subscription feeds both the tf2 buffer and the per-edge
        # stamp tracking.  A TransformListener would add a second reader for
        # the same stream, doubling the highest-rate topic of the system.
        # Dynamic TF is consumed by timestamp. Keep a short history for
        # interpolation and let fresh transforms pass without replaying a
        # reliable delivery backlog. Required edges still have freshness gates.
        self.tf_edge_sub = self.create_subscription(
            TFMessage, '/tf', self.tf_cb,
            QoSProfile(depth=TF_QOS_DEPTH, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.tf_static_sub = self.create_subscription(
            TFMessage, '/tf_static', self.tf_static_cb,
            QoSProfile(depth=10,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL))
        # A single long-lived executor.  rclpy.spin_once() creates, populates
        # and tears down an executor per call; at 20 Hz x several calls that
        # cost dominated the sensor callback path (measured on the board on
        # 2026-11-02, where scan/odom/IMU callbacks stopped arriving entirely).
        # It is created lazily on the first pump: rclpy builds its wait set
        # when the node is added, so every subscription must exist by then.
        self._executor = None
        # 20 Hz control tick, executed by the executor like any other
        # callback so spinning never stops between ticks.
        self._control_timer = self.create_timer(
            CONTROL_PERIOD_SECONDS, self._control_tick)
        self.aruco_sub = self.create_subscription(
            Marker, ARUCO_MARKER_TOPIC, self.aruco_cb,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        scan_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.scan_sub = self.create_subscription(
            LaserScan, '/scan', self.scan_cb, scan_qos)
        self.amcl_sub = self.create_subscription(
            PoseWithCovarianceStamped, AMCL_POSE_TOPIC,
            self.amcl_cb, scan_qos)
        self.imu_bias_sub = self.create_subscription(
            Bool, IMU_BIAS_READY_TOPIC, self.imu_bias_cb,
            QoSProfile(depth=10))
        self.imu_data_sub = self.create_subscription(
            Imu, IMU_DATA_EKF_TOPIC, self.imu_data_cb,
            QoSProfile(depth=10))
        self.odom_sub = self.create_subscription(
            Odometry, '/odom', self.odom_cb, QoSProfile(depth=10))
        self.ack_sub = self.create_subscription(
            String, ACK_TOPIC, self.policy_ack_cb, QoSProfile(depth=10))
        self.policy_pub = self.create_publisher(
            String, POLICY_TOPIC, QoSProfile(depth=10))
        self.imu_bridge = ImuPolicyBridge(
            idle_residual=_env_flag(IDLE_RESIDUAL_ENABLE_ENV, True))
        self.imu_calibrate_client = self.create_client(
            Trigger, '/imu_bias/calibrate')
        self.imu_cancel_client = self.create_client(
            Trigger, '/imu_bias/cancel')
        self.nomotion_client = self.create_client(Empty, '/request_nomotion_update')
        self._departure_update_job = None
        self.create_service(
            Trigger, '~/imu/calibrate', self.on_imu_calibrate)
        self.create_service(
            Trigger, '~/imu/cancel', self.on_imu_cancel)
        self.create_service(
            Trigger, '~/imu/residual_allow', self.on_residual_allow)
        self.create_service(
            Trigger, '~/imu/residual_revoke', self.on_residual_revoke)
        self.create_timer(0.2, self._publish_imu_policy)
        self.imu_health = BiasHealthMonitor()
        self.initial_pose_pub = self.create_publisher(
            PoseWithCovarianceStamped, '/initialpose', 10)
        self.save_map_client = self.create_client(
            SaveMap, '/map_saver/save_map')
        # Older mapping launches named the node map_saver_server, which puts the
        # service at /map_saver_server/save_map.  Accept either so a board with
        # the previous unit file still saves instead of saying "not ready".
        self.save_map_alt_client = self.create_client(
            SaveMap, '/map_saver_server/save_map')
        self.save_map_future = None
        self.map_save_state = 'idle'
        self.map_save_name = None
        self.map_save_message = ''
        self.map_save_map_id = None
        self.map_save_map_revision = None
        self.map_saved_at = 0.0
        self.create_service(Trigger, '~/reload_stations', self.on_reload_stations)

        self.state = 'IDLE'
        self.target_station = None
        self.dock_distance = DOCK_DISTANCE_DEFAULT
        self.marker_distance = 0.0
        self.marker_y = 0.0
        self.last_marker_time = self.get_clock().now()
        self.marker_visible = False
        self.marker_timeout_sec = 0.5
        self.fine_timeout_sec = 5.0
        self.fine_marker_seen = False
        self.dock_stable_count = 0
        self.goal_handle = None
        self.goal_request_future = None
        self.cancel_future = None
        self.estop_active = False
        self.running = True
        self.command_queue = queue.Queue()
        self.command_bus = None
        self.goal_generations = GenerationCounter()
        self.last_message = '控制器就绪'
        self.web_teleop_manager = None
        self.web_teleop_output = None
        self.conveyor_guard = ChassisMotionGuard(
            clock=lambda: time.monotonic())
        self.conveyor_outputs = None
        self._task_failed = False
        self.conveyor_unavailable_reason = ''
        self.conveyor_work_permit = WorkPermit(ttl_s=610.0)
        self.conveyor_runner = None
        self.conveyor_store = ConveyorTaskStore()
        #: Manual pulses are answered with a ``202`` when queued, so the real
        #: verdict has to be lookup-able by operation id for the page.
        self.conveyor_operations = ConveyorOperationLog(
            clock=lambda: time.monotonic())
        self._conveyor_manual_operation = None
        self._conveyor_manual_seq = 0
        self._dock_conveyor_task = {'schema': 's100.conveyor-task/1', 'steps': []}
        self._conveyor_manual_deadline = None
        self._lamp_test = None
        self._conveyor_guard_wait_until = None
        self._conveyor_return_context = None
        self._plc_handoff = None
        self._dock_uses_plc = False
        self._plc_sensor_cycle = False
        self._plc_sequence = None
        self._external_plc = False
        self._plc_sensor_reader = None
        self._plc_read = None
        self._plc_sensor_ready = False
        self._dock_legs = []
        self.route = None
        self.pilot = None
        self.route_name = None
        self.route_phase = None
        self.route_index = 0
        self.route_point_count = 0
        self.route_hash = None
        self.last_valid_pose_mono = 0.0
        self.route_blocked = False
        self.last_scan = None
        self.last_scan_mono = 0.0
        self.last_amcl_mono = 0.0
        self.last_amcl_source_stamp = 0.0
        self.last_amcl_pose = None
        self.last_amcl_message = None
        self.initial_pose_stamp = 0.0
        self.last_motion_at = 0.0
        self.initial_pose_sent_at = 0.0
        self.mission_id = None
        self.mission_kind = None
        # Plan 72 P2: the frozen dock snapshot of the running NAV_DOCK mission
        # and its orchestration state.  Both survive the internal coarse→dock
        # handover and are cleared only when the mission is really finished.
        self.dock_snapshot = None
        self.dock_mission = None
        self.mission_kind = None
        self._dock_pose = None
        self._dock_trace_at = 0.0
        self._dock_prepare_at = 0.0
        self._dock_detector_state = ''
        # S2: the controller version is frozen when the route starts and is
        # never switched while it runs (plan 8.1).
        self.pilot_mode = PILOT_LEGACY
        self.requested_pilot = None
        # Report 44: the ordinary-node arrival policy of the running route and
        # the already-validated on-site permission snapshot.
        self.arrival_policy = None
        self.arrival_config = None
        # Plan 50: what the snapshot asked for and what this process really runs.
        self.requested_profile = None
        self.active_profile = None
        self._ordinary_cfg = None
        self._ordinary_cfg_error = None
        self._ordinary_cfg_at = 0.0
        self._ordinary_cfg_signature = None
        self._last_permission_problem = None
        self._trace_sample_at = 0.0
        self._trace_sample_seconds = 0.1
        self._trace_phase = None
        self._last_node_stop = None
        self.shadow = None
        self._shadow_last_tick = 0.0
        self._last_shadow_summary = None
        self._last_start_refusal = None
        self._pose_stamp = None
        self.site_store = None
        self.pending_start = None
        self._stop = None
        self._stop_fault = False
        self._stop_rechecked_mission = None
        # Plan 63 A: monotonic time of the stop this controller last *confirmed*.
        # Any new stop, an unconfirmed stop and an emergency stop clear it; the
        # live motion owners (task, route, goal, docking run, teleop) are checked
        # on every policy tick instead of being cached here.  A parked DOCKED may
        # learn the gyro residual only while this proof and a quiet chassis
        # sample agree; see ``_park_learning_ready``.
        self.park_confirmed_at = 0.0
        self._park_learning_blockers = ()
        self._odom_vx = 0.0
        self._odom_vy = 0.0
        self._odom_wz = 0.0
        self._odom_mono = 0.0
        self._odom_poses = deque(maxlen=ODOM_POSE_MAXLEN)
        self._odom_pose_last = None
        self._odom_pose_last_error = None
        self._odom_pose_failures = 0
        self.mission_request_id = None
        self.mission_session_id = None
        self.mission_generation = None
        self.mission_edge_ids = ()
        self._activity_released = False
        self._policy_conflict_reported = False

        # V2.1: one localization model, three callers (readiness, PREPARING,
        # NAVIGATING).  The session string makes a stale verdict detectable
        # and a reset after a real jump explicit rather than silent.
        try:
            tolerance = float(
                self.get_parameter('amcl_transform_tolerance').value)
        except (TypeError, ValueError):
            tolerance = 1.0
        if not math.isfinite(tolerance) or tolerance < 0.0:
            tolerance = 1.0
        self.localization_session = f'{boot_id()}:{int(time.time())}'
        self.loc_tracker = LocalizationTracker(
            thresholds=Thresholds(amcl_future_tolerance=tolerance),
            session=self.localization_session,
            required_edges=TF_REQUIRED_EDGES)
        self.loc_health = None
        self.last_valid_pose_mono = 0.0
        self.invalid_since = None
        self.static_frames = set()
        self.last_scan_stamp = 0.0
        self.odom_stamp = 0.0
        self._last_failure = None
        self._tick_intervals = deque(maxlen=200)
        self._tick_costs = deque(maxlen=200)
        self._tick_calls = 0
        self._lookup_costs = deque(maxlen=200)
        self._snapshot_costs = deque(maxlen=200)
        self._last_tick_mono = 0.0
        self._tick_overruns = 0
        self._trace = None
        self._trace_last_tick = 0.0
        # P0: recorder faults are evidence about the *recorder*, not a reason
        # to stop the robot.  They are counted, rate-limit warned and shown in
        # the status snapshot / run manifest.
        self._trace_failures = 0
        self._trace_last_error = None
        self._trace_last_warn = 0.0
        # Set when the process is going down because of an unexpected error;
        # ``shutdown`` must report that instead of an ordinary "user cancel".
        self._fatal_error = None
        self._shutdown_done = False
        self._shutdown_info = {}
        self._last_idle_eval = 0.0
        self._cb_counts = {}
        self._cb_total = 0
        self._spin_calls = 0
        self._spin_empty = 0
        self._graph_facts_cache = None
        self._graph_facts_mono = 0.0
        self._loop_stats_cache = None
        self._loop_stats_mono = 0.0
        self.status_hook = None
        self._next_status_mono = 0.0
        # 5 Hz status publication from the control thread.  Keeping it here
        # means the executor can block on a long timeout instead of waking
        # 50 times a second, each wake costing ~3.8 ms of WaitSet rebuild.
        self.status_period = 0.2
        self._start_trace()

        if enable_keyboard:
            threading.Thread(target=self.keyboard_loop, daemon=True).start()
            names = '/'.join(sorted(self.stations)) or '(未标定)'
            self._info(f'控制器就绪，输入 {names} | x取消 | e急停 | r复位 | Ctrl-C退出')
        else:
            self._info('Web 控制器就绪')
        self._info(self._site_summary())

    def _site_summary(self):
        names = []
        for name in sorted(self.stations):
            item = self.stations[name]
            if item['enabled']:
                names.append(f"{name}({item['x']:.2f},{item['y']:.2f})")
            else:
                names.append(f'{name}(未标定)')
        return (f"站点表: {self.site['source']} | 精停模式={self.site['dock_mode']}"
                f" | {'  '.join(names) if names else '空'}")

    def effective_dock_mode(self, station):
        """站点自己的 dock 优先，其次全局 dock_mode。"""
        return (station.get('dock') or self.site['dock_mode'] or 'aruco').lower()

    def effective_dock_distance(self, station):
        distance = station.get('dock_distance')
        if distance is None:
            distance = self.site['dock_distance']
        return float(distance)

    def on_reload_stations(self, request, response):
        stations, site = load_site(self.stations_file)
        self.stations = stations
        self.site = site
        self._info(self._site_summary())
        response.success = bool(stations)
        response.message = f"{len(stations)} 个站点，来源 {site['source']}"
        return response

    def _info(self, message):
        self.last_message = message
        self.get_logger().info(message)

    def _warn(self, message):
        self.last_message = message
        self.get_logger().warn(message)

    def _error(self, message):
        self.last_message = message
        self.get_logger().error(message)

    def configure_command_bus(self, command_bus):
        """Attach the bounded command port used by the HTTP thread.

        Only this ROS spin thread drains the bus, so HTTP handlers never
        mutate controller state directly.
        """

        self.command_bus = command_bus

    def configure_conveyor(self, write_output=None, store=None,
                           unavailable_reason=''):
        """Attach the GPIO owner; unavailable hardware leaves web control read-only.

        ``unavailable_reason`` lets the composition root explain *why* the belt
        is unbound (e.g. a static deployment deliberately disabled GPIO) without
        the controller having to guess, and without binding any pin.
        """

        if store is not None:
            self.conveyor_store = store
        self.conveyor_unavailable_reason = str(unavailable_reason or '')
        if write_output is None:
            return False
        self.conveyor_outputs = InterlockedOutputs(
            write_output, outputs_permitted=self.conveyor_guard.permitted,
            work_permit=self.conveyor_work_permit)
        self.conveyor_runner = ConveyorTaskRunner(
            self.conveyor_outputs, self.conveyor_work_permit,
            clock=lambda: time.monotonic())
        return True

    def configure_site_store(self, site_store):
        """Attach the read-only/write-through mission data store."""

        self.site_store = site_store

    def enqueue_command(self, action, value=None):
        if self.command_bus is not None:
            self.command_bus.submit(action, value)
        else:
            self.command_queue.put((action, value))

    def configure_web_teleop(self, manager):
        """Attach the bounded Web intent state to the ROS spin thread."""

        self.web_teleop_manager = manager
        self.web_teleop_output = TeleopVelocityController(manager)
        if manager.output_enabled:
            self._info(
                'Web 手动驾驶已启用: '
                f'{manager.linear_speed:.2f} m/s, '
                f'{manager.angular_speed:.2f} rad/s')
        else:
            self._info('Web 手动驾驶保持模拟模式')

    def _web_teleop_claimed(self):
        if self.web_teleop_manager is None:
            return False
        return self.web_teleop_manager.snapshot()['claimed']

    def _web_teleop_safety(self):
        if self.estop_active:
            return False, 'estop_active', '急停已锁定'
        if self.state not in ('IDLE', 'DOCKED'):
            return False, 'robot_busy', f'控制器状态为 {self.state}'
        try:
            if self.nav_client.server_is_ready():
                return False, 'nav_available', 'NAV2 正在运行'
            if self.count_publishers('/odom') < 1:
                return False, 'base_unavailable', '底盘里程计未就绪'
        except Exception:
            return False, 'ros_graph_unavailable', 'ROS 图状态不可用'
        return True, None, None

    def _process_web_teleop(self):
        if self.web_teleop_output is None:
            return
        was_claimed = self._web_teleop_claimed()
        safe, reason, message = self._web_teleop_safety()
        velocity = self.web_teleop_output.next_velocity(safe, reason)
        if was_claimed and not safe:
            self._warn(f'手动驾驶已安全释放: {message}')
        if velocity is None:
            return

        twist = Twist()
        twist.linear.x, twist.angular.z = velocity
        self.publish_motion(twist)

    def keyboard_loop(self):
        while self.running:
            try:
                command = input().strip().lower()
            except (EOFError, KeyboardInterrupt):
                return

            if command in self.stations:
                self.enqueue_command('navigate', command)
            elif command == 'f':
                self.enqueue_command('fine')
            elif command == 'x':
                self.enqueue_command('cancel')
            elif command == 'e':
                self.enqueue_command('estop')
            elif command == 'r':
                self.enqueue_command('reset_estop')
            elif command == 's':
                self._info(f'状态: {self.state}')

    def _next_command_batch(self, normal_limit=None):
        """Return this tick's commands, preserving the bus operation ids.

        The HTTP layer answers ``202`` with an ``operation_id``; the conveyor
        verdict must be filed under that same id, so the batch is handed over as
        ``Command`` records instead of bare ``(action, value)`` tuples.  The
        legacy keyboard queue has no id and gets an empty one.
        """

        if self.command_bus is not None:
            return list(self.command_bus.drain(normal_limit))
        if normal_limit == 0:
            return []
        limit = (LEGACY_COMMAND_TICK_LIMIT if normal_limit is None
                 else normal_limit)
        batch = []
        for _index in range(limit):
            try:
                action, value = self.command_queue.get_nowait()
            except queue.Empty:
                break
            batch.append(Command(action=str(action), value=value,
                                 operation_id='', high_priority=False,
                                 accepted_at=0.0))
        return batch

    def _process_commands(self, normal_limit=None):
        for command in self._next_command_batch(normal_limit):
            action, value = command.action, command.value
            if action.startswith('docking_') and getattr(self, 'docking', None):
                try:
                    self.docking.command(action, value)
                except (ValueError, KeyError, TypeError) as error:
                    # A malformed payload must never take the control tick
                    # down: the debug action is refused, the robot keeps its
                    # current (stopped) state.
                    self.docking.message = f'精停调试命令被拒绝：{error}'
                    self._warn(self.docking.message)
            elif action == 'navigate':
                self.start_nav(value)
            elif action == 'route':
                self.start_route(value)
            elif action == 'mission':
                self.start_mission(value)
            elif action == 'conveyor_manual':
                self._manual_conveyor(value, command.operation_id)
            elif action == 'external_transfer':
                self._external_transfer_command(value)
            elif action == 'plc_handoff_belt':
                self._plc_handoff_belt(value, command.operation_id)
            elif action == 'plc_handoff_finish':
                self._finish_plc_handoff(value)
            elif action == 'plc_second_pick_ack':
                if self._active_plc_handoff(value) and self._plc_handoff['second']:
                    self._plc_handoff['pick_acked'] = True
            elif action == 'plc_handoff_abort':
                if self._active_plc_handoff(value):
                    self._stop_conveyor_command(reason='PLC 联动已终止')
                elif value == self.mission_id or value == (self.pending_start or {}).get('mission_id'):
                    self.cancel_current_task(value)
            elif action == 'conveyor_lamp_test':
                if self.lamp_test_available():
                    self._lamp_test = (value, time.monotonic() + 2.0)
            elif action == 'conveyor_stop':
                self._stop_conveyor_command(command.operation_id)
            elif action == 'fine':
                # P3: the legacy top-bar entry is retired.  The docking debug
                # page and NAV_DOCK drive the same runtime with their own
                # guards, so this command must never start an approach.
                self._warn(
                    '旧"直接精停"入口已停用：请使用「精停调试」页，'
                    '或创建 NAV_DOCK 任务（终点为码头）')
            elif action == 'cancel':
                self.cancel_current_task(value)
            elif action == 'imu_calibrate':
                ok, message = self._begin_imu_calibration()
                if not ok:
                    self._warn(f'校准未开始: {message}')
            elif action == 'imu_cancel':
                self.imu_bridge.cancel_calibration()
                self._call_imu_service(self.imu_cancel_client, '取消校准')
                self._release_calibration_activity()
            elif action == 'imu_residual_allow':
                ok, message = self.imu_bridge.allow_residual()
                if ok:
                    self._info(message)
                else:
                    self._warn(f'残差学习未授权: {message}')
            elif action == 'imu_residual_revoke':
                self.imu_bridge.revoke_residual()
            elif action == 'estop':
                self.emergency_stop()
            elif action == 'reset_estop':
                self.reset_emergency_stop()
            elif action == 'recheck_stop':
                self.recheck_stop()
            elif action == 'initial_pose':
                self.set_initial_pose(value)
            elif action == 'save_map':
                self.save_map(value)
            elif action == 'mapping_started':
                self.reset_map_session()

    def start_nav(self, name):
        if self._stop_fault:
            self._warn('停车未确认，请先复核停车')
            return False
        if name not in self.stations:
            self._warn(f'未知站点: {name}（可用: {"/".join(sorted(self.stations))}）')
            return False
        if not self.stations[name]['enabled']:
            self._warn(
                f'站点 {name} 还没在新地图上标定：先跑 station_teach 录点，'
                f'或把 stations.yaml 里该站 enabled 改成 true')
            return False
        if self.estop_active:
            self._warn('急停锁定中，请先复位')
            return False
        if self._web_teleop_claimed():
            self._warn('手动驾驶占用控制权，不能启动导航')
            return False
        if self.state in ACTIVE_MOTION_STATES:
            self._warn(f'当前状态为 {self.state}，请先取消或等待任务结束')
            return False

        station = self.stations[name]
        self._reset_fine_tracking()
        self.target_station = name
        self.dock_distance = self.effective_dock_distance(station)
        self.state = 'COARSE'
        self._info(
            f"粗导航 -> 站{name.upper()} ({station['x']:.2f},{station['y']:.2f}) "
            f"精确停靠={self.effective_dock_mode(station)}")

        try:
            nav_ready = self.nav_client.server_is_ready()
        except Exception:
            nav_ready = False
        if not nav_ready:
            self._error('NAV2 未运行，目标未发送')
            self.state = 'IDLE'
            self.target_station = None
            return False

        generation = self.goal_generations.issue()
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = station['x']
        goal.pose.pose.position.y = station['y']
        goal.pose.pose.orientation.z = station['oz']
        goal.pose.pose.orientation.w = station['ow']

        try:
            self.goal_request_future = self.nav_client.send_goal_async(goal)
        except Exception as error:
            self._error(f'发送 NAV2 目标失败: {error}')
            self.state = 'IDLE'
            self.target_station = None
            return False
        self.goal_request_future.add_done_callback(
            lambda future, token=generation: self._goal_cb(future, token))
        return True

    def _lookup_pose(self, timeout=0.0, *, frame='map', at=None):
        transform = self.tf_buffer.lookup_transform(
            frame, 'base_footprint', Time() if at is None else Time.from_msg(at),
            timeout=Duration(seconds=timeout))
        translation = transform.transform.translation
        rotation = transform.transform.rotation
        yaw = math.atan2(
            2.0 * (rotation.w * rotation.z + rotation.x * rotation.y),
            1.0 - 2.0 * (rotation.y ** 2 + rotation.z ** 2))
        pose = Pose2D(float(translation.x), float(translation.y), float(yaw))
        # Seconds since epoch: the health model compares this against ROS now.
        # Returning the Time message (the previous contract) made ``float()``
        # raise, which produced NaN ages and a permanent TF_UNAVAILABLE.
        stamp = (float(transform.header.stamp.sec)
                 + float(transform.header.stamp.nanosec) / 1e9)
        if frame == 'map':
            # Keep exact nanoseconds for the paired lookup at the TF buffer head.
            self._map_tf_stamp = transform.header.stamp
        return pose, stamp

    def _localization_step(self):
        """One TF lookup used for control *and* for health.

        The stamp recorded here is the one the route controller drives with.
        Re-querying later "for evidence" would draw a healthier picture than
        the control thread actually had, which is exactly the mistake plan
        section 3.1 forbids.
        """

        started = time.perf_counter()
        now_mono = time.monotonic()
        now_ros = self._ros_now()
        pose = None
        stamp = None
        error = ''
        self._map_tf_stamp = None
        try:
            pose, stamp = self._lookup_pose()
        except Exception as exc:  # noqa: BLE001 - tf2 raises several types
            error = str(exc)
        elapsed = time.perf_counter() - started
        self._lookup_costs.append(elapsed)
        self.loc_tracker.on_query(
            now_ros, now_mono,
            stamp=stamp,
            pose=(pose.x, pose.y, pose.yaw) if pose is not None else None,
            ok=pose is not None, error=error, elapsed=elapsed)
        result = self.loc_tracker.evaluate(now_ros, now_mono)
        self.loc_health = result
        if result.healthy:
            self.last_valid_pose_mono = now_mono
            self.invalid_since = None
        elif self.invalid_since is None:
            self.invalid_since = now_mono
        self._record_localization(now_mono, now_ros, result, elapsed)
        # S2: the exact stamp this control cycle drove with.  The v3 arrival
        # window counts *distinct* stamps, so a frozen pose must not be able to
        # confirm arrival by repeating one.
        self._pose_stamp = stamp
        return result, pose

    def _ros_now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def tf_cb(self, message):
        self._count_callback('tf')
        now_mono = time.monotonic()
        for transform in message.transforms:
            parent = transform.header.frame_id.lstrip('/')
            child = transform.child_frame_id.lstrip('/')
            if (parent, child) in TF_REQUIRED_EDGES:
                if getattr(self, 'return_timing', None):
                    self.return_timing.message(parent + '->' + child, transform.header.stamp)
                stamp = (float(transform.header.stamp.sec)
                         + float(transform.header.stamp.nanosec) / 1e9)
                self.loc_tracker.on_edge(
                    parent, child, stamp, now_mono, source=parent)
            try:
                self.tf_buffer.set_transform(transform, 'default_authority')
            except Exception:  # noqa: BLE001 - torn-down buffer at shutdown
                return

    def tf_static_cb(self, message):
        """Static frames are configuration: kept, never age-checked."""

        for transform in message.transforms:
            parent = transform.header.frame_id.lstrip('/')
            child = transform.child_frame_id.lstrip('/')
            self.static_frames.add(f'{parent}->{child}')
            try:
                # V3 S1: a static frame inserted with ``set_transform`` is
                # ordinary data stamped at t=0, so any query at a *real* stamp
                # below base_link (``map <- laser``, ``map <- camera_link``)
                # raises ExtrapolationException.  ``set_transform_static`` makes
                # the frame valid at every time, which is what "static" means.
                # Queries at Time(0) behave exactly as before, so the control
                # path is unchanged.
                self.tf_buffer.set_transform_static(
                    transform, 'default_authority')
            except Exception:  # noqa: BLE001
                return

    def _start_trace(self):
        """Start the bounded evidence writer unless explicitly disabled."""

        mode = os.environ.get(TRACE_ENABLE_ENV, '1').strip().lower()
        if mode in ('0', 'off', 'false', 'no'):
            return
        try:
            writer = TraceWriter()
            directory = os.path.dirname(os.path.abspath(__file__))
            writer.start({
                'node': 'station_controller',
                'role': 'channel A - controller view',
                'session': self.localization_session,
                'boot_id': boot_id(),
                'thresholds': self.loc_tracker.thresholds.as_dict(),
                'odom_stale_s': ODOM_STALE_SECONDS,
                'scan_stale_s': SCAN_STALE_SECONDS,
                'prepare_min_new_stamps': PREPARE_MIN_NEW_STAMPS,
                'source_fingerprint': source_fingerprint([
                    os.path.join(directory, name) for name in (
                        'station_demo.py', 'localization_health.py',
                        'motion_trace.py')]),
            })
            self._trace = writer
            self._info(f'取证记录: {writer.summary()["directory"]}')
        except Exception as error:  # noqa: BLE001 - evidence is best effort
            self._warn(f'取证记录器未启动: {error}')

    def _trace_event(self, kind, **fields):
        """Best-effort evidence write; never breaks the stop/control path.

        The 2026-11-02 missions failed *because of* this call: ``begin_stop``
        passed the activity name positionally while also passing ``kind=``, so
        CPython raised ``TypeError`` before ``TraceWriter.record`` ran, and the
        exception escaped the control timer and killed the process.  Evidence
        is optional here, stopping is not.  Any recorder fault is therefore
        counted, warned at most once per interval and swallowed.
        """

        writer = self._trace
        if writer is None:
            return False
        try:
            return bool(writer.record(kind, **fields))
        except Exception as error:  # noqa: BLE001 - recorder must not stop the robot
            self._trace_failures += 1
            self._trace_last_error = f'{type(error).__name__}: {error}'
            now = time.monotonic()
            if now - self._trace_last_warn >= TRACE_WARN_INTERVAL_SECONDS:
                self._trace_last_warn = now
                self._warn(
                    '取证记录失败（已隔离，不影响停车）: '
                    f'{self._trace_last_error}')
            return False

    def trace_health(self):
        """Recorder status for the workbench diagnostics card.

        Never raises: this is a diagnostic view, and an older/foreign writer
        object (the stop-path test injects a broken one on purpose) must not be
        able to turn a status query into an exception.
        """

        writer = self._trace
        counters = {}
        reader = getattr(writer, 'counters', None)
        if callable(reader):
            try:
                counters = dict(reader())
            except Exception:  # noqa: BLE001 - diagnostics only
                counters = {}
        return {
            'enabled': writer is not None,
            'failures': self._trace_failures,
            'last_error': self._trace_last_error,
            'run_id': getattr(writer, 'run_id', None),
            'samples_written': counters.get('written'),
            'samples_dropped': counters.get('dropped'),
            'sample_rate_hz': (
                round(1.0 / getattr(self, '_trace_sample_seconds', 0.1), 3)
                if getattr(self, '_trace_sample_seconds', 0.1) else None),
        }

    def _record_localization(self, now_mono, now_ros, result, elapsed):
        if self._trace is None:
            return
        active = self.state in ACTIVE_MOTION_STATES
        if not active and result.healthy:
            return
        self._trace_event(
            'localization', phase=self.state, healthy=result.healthy,
            code=result.code, detail=result.detail,
            age_s=result.metrics.get('combined_age_s'),
            progress_silence_s=result.metrics.get('progress_silence_s'),
            clock_jump=result.metrics.get('clock_jump'),
            lookup_ms=round(elapsed * 1000.0, 3),
            mission_id=self.mission_id, session=self.localization_session,
            ros_now=round(now_ros, 6),
            edges=result.metrics.get('edges'))

    def _scan_fresh(self, now_mono):
        if self.last_scan is None:
            return False, float('inf'), None
        silence = max(0.0, now_mono - self.last_scan_mono)
        source_age = None
        if self.last_scan_stamp > 0.0:
            source_age = self._ros_now() - self.last_scan_stamp
        fresh = silence <= SCAN_STALE_SECONDS
        if source_age is not None and source_age > SCAN_STALE_SECONDS:
            fresh = False
        return fresh, silence, source_age

    def loop_stats(self):
        """Rolling control-loop budget used by the evidence package."""

        def summary(values, scale=1000.0):
            if not values:
                return None
            ordered = sorted(values)
            p99 = ordered[min(len(ordered) - 1, int(len(ordered) * 0.99))]
            return {
                'count': len(ordered),
                'p50': round(ordered[len(ordered) // 2] * scale, 3),
                'p99': round(p99 * scale, 3),
                'max': round(ordered[-1] * scale, 3),
            }

        return {
            'tick_ms': summary(self._tick_costs),
            'interval_ms': summary(self._tick_intervals),
            'lookup_ms': summary(self._lookup_costs),
            'snapshot_ms': summary(self._snapshot_costs),
            'overruns_100ms': self._tick_overruns,
        }

    def _count_callback(self, name):
        self._cb_counts[name] = self._cb_counts.get(name, 0) + 1
        self._cb_total += 1

    def _graph_facts(self, now_mono):
        """Publisher/action availability, refreshed at most once per second.

        These are ROS graph queries, not sensor readings: at 100 Hz they cost
        more than the control work they describe, and they must never be used
        as evidence that data is fresh (plan 5.1 / 6).
        """

        if (self._graph_facts_cache is not None
                and now_mono - self._graph_facts_mono < 1.0):
            return self._graph_facts_cache
        facts = {
            'base_available': False,
            'lidar_available': False,
            'map_available': False,
            'amcl_available': False,
            'cmd_vel_publishers': 0,
            'nav_available': False,
        }
        try:
            facts['base_available'] = self.count_publishers('/odom') > 0
            facts['lidar_available'] = self.count_publishers('/scan') > 0
            facts['map_available'] = self.count_publishers('/map') > 0
            facts['amcl_available'] = self.count_publishers('/amcl_pose') > 0
            facts['cmd_vel_publishers'] = self.count_publishers('/cmd_vel')
        except Exception:  # noqa: BLE001 - graph may be gone during shutdown
            pass
        try:
            facts['nav_available'] = self.nav_client.server_is_ready()
        except Exception:  # noqa: BLE001
            pass
        self._graph_facts_cache = facts
        self._graph_facts_mono = now_mono
        return facts

    def trace_system(self):
        """1 Hz system sample for channel A (cheap, no psutil)."""

        if self._trace is None:
            return
        sample = system_sample()
        sample['state'] = self.state
        sample['mission_id'] = self.mission_id
        sample['loop'] = self._cached_loop_stats(time.monotonic())
        # The 1 Hz sample also carries the localization verdict: a stationary
        # soak that only recorded unhealthy rows would look like "no evidence".
        loc = self.loc_tracker.snapshot()
        sample['tf_code'] = loc.get('code')
        sample['tf_ok'] = loc.get('healthy')
        sample['tf_age_s'] = loc.get('combined_age_s')
        sample['tf_progress_silence_s'] = loc.get('progress_silence_s')
        sample['tf_session'] = loc.get('session')
        sample['tf_edges'] = {
            edge: item.get('count')
            for edge, item in (loc.get('edges') or {}).items()}
        self._trace_event('system', **sample)

    def _cached_loop_stats(self, now_mono):
        if (self._loop_stats_cache is not None
                and now_mono - self._loop_stats_mono < 0.5):
            return self._loop_stats_cache
        self._loop_stats_cache = self.loop_stats()
        self._loop_stats_mono = now_mono
        return self._loop_stats_cache

    def _note_tick(self, started):
        self._tick_calls += 1
        now = time.monotonic()
        cost = now - started
        self._tick_costs.append(cost)
        interval = (now - self._last_tick_mono
                    if self._last_tick_mono > 0.0 else 0.0)
        if interval > 0.0:
            self._tick_intervals.append(interval)
            if interval > 0.1:
                self._tick_overruns += 1
        self._last_tick_mono = now
        if self._trace is None:
            return
        active = self.state in ACTIVE_MOTION_STATES
        if not active and interval < 0.5:
            return
        if now - self._trace_last_tick < 0.5 and interval < 0.5:
            return
        self._trace_last_tick = now
        self._trace_event(
            'tick', state=self.state, phase=self.route_phase,
            cost_ms=round(cost * 1000.0, 3),
            interval_ms=round(interval * 1000.0, 3),
            route_blocked=self.route_blocked, mission_id=self.mission_id)

    def _queue_start(self, kind, route, mission_id=None, mission_kind=None,
                     node_ids=None, route_hash=None, request_id=None,
                     mission_generation=None, session_id=None,
                     edge_ids=None, dock_snapshot=None, entry=None):
        """Accept one start request and prepare it without losing the old one.

        P2: a second request never overwrites a pending start.  It is closed
        with a real reason instead, so no mission can stay ACCEPTED forever.
        """

        if self.pending_start is not None or self.state in ACTIVE_MOTION_STATES:
            message = '已有任务在准备或执行，本次请求未启动'
            self._warn(message)
            if mission_id:
                self._write_mission_state(
                    mission_id, 'FAILED', message,
                    reason_code='TASK_BUSY', phase='PRECHECK')
            return False
        if self.estop_active:
            self._warn('急停锁定中，任务未启动')
            if mission_id:
                self._write_mission_state(
                    mission_id, 'FAILED', '急停锁定中，任务未启动',
                    reason_code='ESTOP', phase='PRECHECK')
            return False
        self.pending_start = {
            'kind': kind,
            'route': route,
            'mission_id': mission_id,
            'mission_kind': mission_kind,
            'node_ids': node_ids,
            'route_hash': route_hash,
            # Plan 54 G3: the trace must name the request/generation/edges that
            # really drove, not ``None`` placeholders.
            'request_id': request_id,
            'mission_generation': mission_generation,
            'session_id': session_id,
            'edge_ids': tuple(edge_ids or ()),
            # Plan 72 P2: the mission's frozen dock snapshot travels with the
            # pending start so the controller cannot re-read a changed config
            # between acceptance and motion.
            'dock_snapshot': dock_snapshot,
            'entry': entry,
            'continuation': bool(mission_id and mission_id == self.mission_id),
            'deadline': time.monotonic() + POSE_WAIT_SECONDS,
            'healthy_since': None,
        }
        self.state = 'PREPARING'
        self.imu_bridge.begin_freeze()
        if mission_id:
            self._task_failed = False
        if mission_id and self.site_store is not None and not self.pending_start['continuation']:
            try:
                self.site_store.update_mission_state(
                    str(mission_id), 'PREPARING',
                    actor='station_controller', phase='PREPARING',
                    performance_monitor=bool(getattr(self, 'return_timing', None)))
            except Exception as error:
                self._warn(f'任务准备状态写回失败: {error}')
        self._info(
            f'{kind == "mission" and "任务" or "路线"}已接受，'
            f'等待定位与传感器健康（最多 {POSE_WAIT_SECONDS:.0f}s）…')
        self._poll_pending_start()
        return True

    def _poll_pending_start(self):
        pending = self.pending_start
        if pending is None:
            return
        if self.estop_active or self._web_teleop_claimed():
            self._drop_pending_start(
                '启动被中断（急停或手动驾驶占用）', code='ESTOP')
            return
        now_mono = time.monotonic()
        if pending.get('mission_kind') == 'NAV_DOCK' \
                and getattr(self, 'docking', None) is None:
            self._drop_pending_start(
                '精停运行时未装配，任务未启动', code='DOCK_CONFIG_INVALID')
            return
        if pending.get('mission_kind') == 'NAV_DOCK':
            # Plan 111 section 4.1 / plan 112 S4: a NAV_DOCK task must not start
            # driving towards a dock when the camera or its intrinsics are not
            # ready -- the plan-110 field tasks only discovered this after the
            # whole coarse leg, then reported RETREAT_REFERENCE_MISSING.  A
            # NAV_ONLY task deliberately does not require the camera.
            camera_check = getattr(self.docking, 'camera_readiness', None)
            if camera_check is not None:
                camera_ok, camera_code, camera_detail = camera_check()
                if not camera_ok:
                    self._publish_zero()
                    pending['healthy_since'] = None
                    if pending.get('camera_wait_code') != camera_code:
                        pending['camera_wait_code'] = camera_code
                        self._warn(
                            f'NAV_DOCK 出发前检查未通过：[{camera_code}] '
                            f'{camera_detail}')
                    if now_mono >= pending['deadline']:
                        self._drop_pending_start(
                            f'NAV_DOCK 出发前相机未就绪：{camera_detail}',
                            code=camera_code)
                    return
        if pending.get('mission_kind') in ('NAV_DOCK', 'NAV_ONLY') \
                and getattr(self, 'docking', None) is not None:
            ready, detector_code, detector_reason = \
                self.docking.prepare_for_navigation()
            if not ready:
                self._publish_zero()
                pending['healthy_since'] = None
                if pending.get('detector_wait_code') != detector_code:
                    pending['detector_wait_code'] = detector_code
                    self._info(detector_reason)
                if now_mono >= pending['deadline']:
                    self._drop_pending_start(detector_reason, code=detector_code)
                return
        healthy, reason, code, pose = self._prepare_health(now_mono)
        if not healthy:
            pending['healthy_since'] = None
            if now_mono >= pending['deadline']:
                self._drop_pending_start(reason, code=code)
            return
        if pending['healthy_since'] is None:
            pending['healthy_since'] = now_mono
            self._info('启动条件已满足，保持 1 秒并等待定位连续更新后开始')
            return
        if now_mono - pending['healthy_since'] < PREPARE_HEALTHY_SECONDS:
            return
        # Re-querying the same frame is not progress: the window needs several
        # different stamps before the first non-zero command (plan 5.2).
        stamps = self.loc_tracker.distinct_stamps_since(
            pending['healthy_since'])
        pending['stamps'] = stamps
        if stamps < PREPARE_MIN_NEW_STAMPS:
            if now_mono >= pending['deadline']:
                self._drop_pending_start(
                    f'定位更新不足：{PREPARE_HEALTHY_SECONDS:.0f}s 内仅 '
                    f'{stamps} 个新时间戳（需要 {PREPARE_MIN_NEW_STAMPS} 个）',
                    code='TF_NO_PROGRESS')
            return
        if pose is None:
            pending['healthy_since'] = None
            if now_mono >= pending['deadline']:
                self._drop_pending_start(
                    '定位还没就绪（map→base_footprint 不可用）。'
                    '请在拓扑页重新「设置初始位姿」，等出现 AMCL 位姿后再启动。',
                    code='TF_UNAVAILABLE')
            return
        self.pending_start = None
        route = pending['route']
        first = route.points[0]
        distance = math.hypot(first.x - pose.x, first.y - pose.y)
        tolerance = ENTRY_TOLERANCE if pending.get('entry') is not None else MISSION_START_TOLERANCE
        if distance > tolerance:
            message = (f'车辆距起点 {distance:.2f}m 超过 '
                       f'{tolerance:.2f}m 容差')
            self._warn(f'任务未启动，{message}')
            self._fail_pending_mission(
                pending, message, reason_code='START_POSE_TOO_FAR')
            # Report 60: this early return used to leave the controller in
            # PREPARING (an active motion state) with no pending start and no
            # pilot, so every later mission was refused with TASK_BUSY until the
            # service was restarted.  Release the slot exactly like the other
            # start-refusal branch below.
            self.state = 'IDLE'
            self.target_station = None
            return
        if pending['kind'] == 'mission':
            if not self._start_route_data(
                    route, source_label='拓扑任务',
                    mission_id=pending['mission_id'],
                    mission_kind=pending.get('mission_kind'),
                    node_ids=pending.get('node_ids'),
                    route_hash=pending.get('route_hash'),
                    request_id=pending.get('request_id'),
                    mission_generation=pending.get('mission_generation'),
                    session_id=pending.get('session_id'),
                    edge_ids=pending.get('edge_ids'),
                    dock_snapshot=pending.get('dock_snapshot'),
                    access_goal=(pending['entry'].get('goal') if pending.get('entry') else None)):
                message, code = self._last_start_refusal or (
                    '路线启动失败', 'ROUTE_START_FAILED')
                self._fail_pending_mission(pending, message, reason_code=code)
                # ``pending_start`` is already cleared above; leaving the state
                # at PREPARING would block every later mission (PREPARING is an
                # active motion state) with no pilot and no pending start.
                self.state = 'IDLE'
                self.target_station = None
                return
            entry = pending.get('entry')
            if entry is not None:
                self._topology_entry = entry
                tolerance = ENTRY_STOP_TOLERANCE if entry['mode'] == 'node' else ENTRY_WAYPOINT_TOLERANCE
                self.pilot.limits = PilotLimits(waypoint_tolerance=tolerance)
                # The preparation gate already verified the frozen origin.
                self.pilot.index = 1
                self._info(f'自导航正在接入拓扑节点 {route.station}')
            if self.site_store is not None:
                try:
                    self.site_store.update_mission_state(
                        str(pending['mission_id']), 'RUNNING',
                        actor='station_controller', phase='TOPOLOGY_ENTRY' if entry is not None else 'NAVIGATING',
                        expected='RUNNING' if pending['continuation'] else 'PREPARING')
                except Exception as error:
                    # The mission must not keep moving if RUNNING cannot be
                    # persisted: fail it and stop holding the slot.
                    self._error(f'任务 RUNNING 写回失败，任务停止: {error}')
                    self._abort_route(
                        '无法持久化 RUNNING 状态，任务已停止')
                    return
            return
        if not self._start_route_data(route, source_label='路径点导航'):
            message, _code = self._last_start_refusal or (
                '路线启动失败', 'ROUTE_START_FAILED')
            self.state = 'IDLE'
            self.target_station = None
            self._warn(message)
            return

    def _prepare_health(self, now_mono):
        """Return ``(healthy, reason, code, pose)`` for the start conditions.

        The same localization verdict the route loop uses is evaluated here, so
        a task cannot be released by a check that would immediately fail.
        """

        health = self.imu_health.snapshot(now_mono)
        if not health.task_healthy:
            return (False,
                    'IMU 去偏数据未就绪，任务未启动。请保持车辆静止并执行 IMU '
                    f'校准 [{self.imu_health.describe(now_mono)}]',
                    'IMU_NOT_CALIBRATED', None)
        scan_fresh, scan_silence, _scan_age = self._scan_fresh(now_mono)
        if not scan_fresh:
            detail = (f'回调 {scan_silence:.2f}s'
                      if scan_silence != float('inf') else '无数据')
            return (False, f'雷达数据不可用或已过期（{detail}），任务未启动',
                    'SCAN_STALE', None)
        freeze = self.imu_bridge.freeze_status()
        if self._policy_conflict_reported:
            return False, '检测到多个策略发布者，任务未启动', \
                'CONTROL_SOURCE_CONFLICT', None
        if freeze == 'TIMEOUT':
            return (False,
                    'IMU 偏置冻结未确认（IMU_FREEZE_ACK_TIMEOUT），任务未启动',
                    'IMU_FREEZE_ACK_TIMEOUT', None)
        if freeze != 'CONFIRMED':
            return False, '等待 IMU 偏置冻结确认…', 'IMU_FREEZE_ACK', None
        result, pose = self._localization_step()
        if not result.healthy:
            return (False, f'定位不健康：{result.detail}（{result.code}）',
                    result.code, None)
        return True, '', '', pose

    def _drop_pending_start(self, message, code=''):
        pending = self.pending_start
        self.pending_start = None
        self._warn(message)
        if pending is not None:
            self._fail_pending_mission(
                pending, message, reason_code=code or 'PREPARE_TIMEOUT')
            if self.state == 'PREPARING':
                self.state = 'IDLE'
                self.target_station = None

    def _fail_pending_mission(self, pending, message, reason_code=''):
        self._set_pending_mission_state(
            pending, 'FAILED', message, reason_code=reason_code,
            phase='PRECHECK')

    def _set_pending_mission_state(self, pending, state, message,
                                   reason_code='', phase=''):
        mission_id = pending.get('mission_id')
        if mission_id:
            self._task_failed = state == 'FAILED'
        if mission_id and mission_id == self.mission_id:
            self._clear_route()
        if not mission_id or self.site_store is None:
            return
        try:
            self.site_store.update_mission_state(
                str(mission_id), state,
                actor='station_controller', message=message,
                reason_code=reason_code or None, phase=phase or None)
            self.site_store.release_activity(
                str(mission_id), reason=state.lower())
        except Exception as error:
            self._warn(f'任务状态写回失败: {error}')

    def _route_station(self):
        if self.route.station:
            station = dict(self.stations.get(self.route.station, {}))
        else:
            station = {'dock': 'nav', 'dock_distance': None}
        if self.route.dock:
            station['dock'] = self.route.dock
        if self.route.dock_distance is not None:
            station['dock_distance'] = self.route.dock_distance
        return station

    def scan_cb(self, message):
        self._count_callback('scan')
        self.last_scan = message
        self.last_scan_mono = time.monotonic()
        self.last_scan_stamp = (float(message.header.stamp.sec)
                                + float(message.header.stamp.nanosec)
                                / 1e9)
        buffer = getattr(self, 'web_scan_buffer', None)
        if buffer is not None:
            buffer.update(message)

    def amcl_cb(self, message):
        self._count_callback('amcl')
        self.last_amcl_message = message
        self.last_amcl_pose = None
        pose = getattr(getattr(message, 'pose', None), 'pose', None)
        if pose is not None and message.header.frame_id == 'map':
            q = pose.orientation
            yaw = math.atan2(2. * (q.w*q.z + q.x*q.y),
                             1. - 2. * (q.y*q.y + q.z*q.z))
            self.last_amcl_pose = (pose.position.x, pose.position.y, yaw)
        self.last_amcl_mono = time.monotonic()
        self.last_amcl_source_stamp = (float(message.header.stamp.sec)
                                       + float(message.header.stamp.nanosec) / 1e9)
        buffer = getattr(self, 'web_pose_buffer', None)
        if buffer is not None:
            buffer.update(message)

    def imu_bias_cb(self, message):
        self.imu_health.on_heartbeat(
            bool(message.data), time.monotonic())

    def imu_data_cb(self, _message):
        self._count_callback('imu_data')
        self.imu_health.on_imu(time.monotonic())

    def odom_cb(self, message):
        self._count_callback('odom')
        if getattr(self, 'return_timing', None):
            self.return_timing.message('/odom', message.header.stamp)
        twist = message.twist.twist
        self._odom_vx = float(twist.linear.x)
        self._odom_vy = float(twist.linear.y)
        self._odom_wz = float(twist.angular.z)
        now_mono = time.monotonic()
        if not self._odom_quiet():
            self.last_motion_at = now_mono
        if self._stop_fault and self._stop and self._stop['kind'] == 'fault_recheck':
            if not self._odom_fresh(now_mono) or not self._odom_quiet():
                self._stop['still_since'] = None
        if self.conveyor_outputs is not None:
            self.conveyor_guard.observe_odometry(
                self._odom_vx, self._odom_vy, self._odom_wz, now_mono)
        self._odom_mono = now_mono
        stamp = (float(message.header.stamp.sec)
                 + float(message.header.stamp.nanosec) / 1e9)
        self.odom_stamp = stamp
        sample = self._odom_pose_sample(message, stamp, now_mono)
        if sample is None:
            return
        # Bounded by both count and receive age; a stopped/changed driver must
        # not leave an ancient "latest" pose that could be paired by stamp.
        while (self._odom_poses and now_mono
               - self._odom_poses[0]['received_mono']
               > ODOM_POSE_BUFFER_SECONDS):
            self._odom_poses.popleft()
        self._odom_poses.append(sample)
        self._odom_pose_last = sample

    def _odom_pose_sample(self, message, stamp, received_mono):
        """``{x, y, yaw, frame_id, source_stamp, received_mono}`` or ``None``.

        Never raises: a driver message without a pose must be visible as a
        collection failure in the trace, not kill the callback (plan 54 G3).
        """

        try:
            pose = message.pose.pose
            position = pose.position
            orientation = pose.orientation
            x = float(position.x)
            y = float(position.y)
            qx = float(orientation.x)
            qy = float(orientation.y)
            qz = float(orientation.z)
            qw = float(orientation.w)
            yaw = math.atan2(
                2.0 * (qw * qz + qx * qy),
                1.0 - 2.0 * (qy * qy + qz * qz))
            if not all(math.isfinite(value) for value in (x, y, yaw)):
                raise ValueError('非有限 odom 位姿')
            frame = getattr(getattr(message, 'header', None),
                            'frame_id', '') or ''
            child = getattr(message, 'child_frame_id', '') or ''
            return {
                'x': x, 'y': y, 'yaw': yaw,
                'frame_id': str(frame),
                'child_frame_id': str(child),
                'source_stamp': float(stamp),
                'received_mono': float(received_mono),
            }
        except (AttributeError, TypeError, ValueError) as error:
            self._odom_pose_failures += 1
            self._odom_pose_last_error = f'{type(error).__name__}: {error}'
            return None

    def _paired_odom_pose(self, pose_stamp):
        """The odom pose nearest ``pose_stamp`` (never the latest one).

        ``valid`` is false with an explicit reason when no sample is close
        enough, when the buffer is empty, or when the matched sample is stale on
        the *receive* clock.  The caller records the reason verbatim; it never
        substitutes the newest TF for a same-time sample (plan 54 G3).
        """

        result = {
            'valid': False,
            'reason': None,
            'x': None, 'y': None, 'yaw': None,
            'frame_id': None, 'child_frame_id': None,
            'source_stamp': None, 'received_mono': None,
            'stamp_delta_s': None,
        }
        if pose_stamp is None or not math.isfinite(float(pose_stamp)):
            result['reason'] = 'pose_stamp_unavailable'
            return result
        pose_stamp = float(pose_stamp)
        samples = list(getattr(self, '_odom_poses', ()))
        if not samples:
            result['reason'] = (
                'no_odom_pose_samples'
                if not getattr(self, '_odom_pose_failures', 0)
                else f'odom_pose_parse_failed: {self._odom_pose_last_error}')
            return result
        sample = min(samples, key=lambda item: abs(
            float(item['source_stamp']) - pose_stamp))
        delta = float(sample['source_stamp']) - pose_stamp
        result.update({
            'x': sample['x'], 'y': sample['y'], 'yaw': sample['yaw'],
            'frame_id': sample.get('frame_id'),
            'child_frame_id': sample.get('child_frame_id'),
            'source_stamp': sample['source_stamp'],
            'received_mono': sample['received_mono'],
            'stamp_delta_s': round(delta, 6),
        })
        if abs(delta) > ODOM_PAIR_TOLERANCE_S:
            result['reason'] = 'no_odom_sample_within_tolerance'
            return result
        age = time.monotonic() - float(sample['received_mono'])
        if age > ODOM_POSE_STALE_S:
            result['reason'] = 'odom_pose_stale'
            return result
        result['valid'] = True
        return result

    @staticmethod
    def _map_to_odom(map_pose, paired, pose_stamp=None):
        """``T_map_odom`` from same-time map/odom poses (no latest-TF lookup)."""

        result = {
            'valid': False, 'reason': None, 'source': 'paired_odom_pose',
            'x': None, 'y': None, 'yaw': None,
            'pose_stamp': None, 'odom_stamp': None, 'stamp_delta_s': None,
        }
        if not paired or not paired.get('valid'):
            result['reason'] = (paired or {}).get(
                'reason') or 'paired_odom_unavailable'
            return result
        try:
            mx, my, myaw = (float(map_pose.x), float(map_pose.y),
                            float(map_pose.yaw))
            ox, oy, oyaw = (float(paired['x']), float(paired['y']),
                            float(paired['yaw']))
        except (AttributeError, TypeError, ValueError):
            result['reason'] = 'map_pose_unavailable'
            return result
        if not all(math.isfinite(value) for value in
                   (mx, my, myaw, ox, oy, oyaw)):
            result['reason'] = 'map_pose_unavailable'
            return result
        delta_yaw = math.atan2(math.sin(myaw - oyaw), math.cos(myaw - oyaw))
        cos_yaw, sin_yaw = math.cos(delta_yaw), math.sin(delta_yaw)
        result.update({
            'valid': True,
            'x': mx - (cos_yaw * ox - sin_yaw * oy),
            'y': my - (sin_yaw * ox + cos_yaw * oy),
            'yaw': delta_yaw,
            'pose_stamp': (None if pose_stamp is None
                           else float(pose_stamp)),
            'odom_stamp': paired.get('source_stamp'),
            'stamp_delta_s': paired.get('stamp_delta_s'),
        })
        return result

    def _incoming_edge(self, point_index):
        """``(edge_id, status)`` for the edge a point was entered from."""

        edges = tuple(getattr(self, 'mission_edge_ids', ()) or ())
        if not isinstance(point_index, int):
            return None, 'unavailable'
        if point_index == 0:
            return None, 'start_anchor'
        index = point_index - 1
        if 0 <= index < len(edges):
            return edges[index], 'value'
        return None, 'unavailable'

    # ------------------------------------------------------------------
    # Motion output and stop confirmation (P2)
    # ------------------------------------------------------------------
    def publish_motion(self, twist):
        """The single non-zero velocity exit of this controller.

        Every internal producer (route pilot, fine docking, teleop) goes through
        here, so ownership, finiteness and estop are checked in one place.  The
        permission side (IMU frozen, generation) is enforced by the callers that
        own the task; this method is the last line of defence.
        """

        if self.estop_active or self._stop_fault:
            self._publish_zero()
            return False
        if not all(math.isfinite(value) for value in (
                twist.linear.x, twist.linear.y, twist.linear.z,
                twist.angular.x, twist.angular.y, twist.angular.z)):
            self._warn('拒绝非有限速度指令')
            self._publish_zero()
            return False
        if self.conveyor_outputs is not None:
            self.conveyor_guard.observe_command(
                float(twist.linear.x), float(twist.linear.y),
                float(twist.angular.z))
        self.cmd_pub.publish(twist)
        return True

    def _publish_zero(self):
        self.cmd_pub.publish(Twist())

    # ------------------------------------------------------------------
    # IMU permit channel (P2-B2)
    # ------------------------------------------------------------------
    def _motion_state_name(self):
        if self.estop_active or self.state == 'ESTOP':
            return 'ESTOP'
        if self.state == 'FAULT':
            return 'FAULT'
        if self.state in ('STOPPING', 'CANCELING'):
            return 'STOPPING'
        if self.state == 'PREPARING':
            return 'PREPARING'
        if self.state == 'COARSE':
            return 'NAVIGATING'
        if self.state == 'FINE':
            return 'DOCKING'
        if self.state in ('DOCK_ALIGN', 'DOCK_WAIT', 'DOCKING', 'RETURN'):
            return 'DOCKING'
        if self.state == 'DOCKED':
            return 'DOCKED'
        if self.imu_bridge.mode == 'CALIBRATING':
            return 'CALIBRATING'
        return 'IDLE'

    def _publish_imu_policy(self):
        """Publish the 5 Hz permission channel this controller now owns."""

        self._policy_tick = getattr(self, '_policy_tick', 0) + 1
        if self._policy_tick % 5 == 0:
            try:
                extra = self.count_publishers(POLICY_TOPIC)
            except Exception:
                extra = 1
            if extra > 1:
                if not self._policy_conflict_reported:
                    self._policy_conflict_reported = True
                    self._error(
                        f'检测到 {extra} 个 {POLICY_TOPIC} 发布者：请停止 '
                        'motion_policy_node，否则去偏节点会拒绝授权')
            elif self._policy_conflict_reported:
                self._policy_conflict_reported = False
                self._info('策略发布者冲突已解除')
        request_id = (self.imu_bridge.request_id
                      if self.imu_bridge.mode == 'CALIBRATING' else '')
        policy = self.imu_bridge.next_policy(
            self._motion_state_name(), parked=self._park_learning_ready())
        if request_id and not policy.allow_calibrate:
            self._release_calibration_activity(request_id)
            self._warn(self.imu_bridge.message)
        message = String()
        message.data = policy.to_json()
        self.policy_pub.publish(message)
        self._advance_imu_calibration()

    def _odom_quiet(self):
        """Fresh chassis sample below the existing stop limits (not a command)."""

        return (abs(self._odom_vx) <= STOP_LINEAR_LIMIT
                and abs(self._odom_vy) <= STOP_LINEAR_LIMIT
                and abs(self._odom_wz) <= STOP_ANGULAR_LIMIT)

    def _park_learning_ready(self, now=None):
        """Plan 63 A: may this *parked* DOCKED learn the gyro residual?

        ``DOCKED`` is not proof on its own: a failed ``NAV_DOCK`` keeps its
        mission, the Web can still drive the vehicle, and a stop can still be in
        progress.  The rule itself lives in :func:`parked_learning_blockers` so
        it is testable without ROS; this method only collects the facts.
        """

        now = time.monotonic() if now is None else float(now)
        docking = getattr(self, 'docking', None)
        blockers = parked_learning_blockers(
            state=self.state,
            stop_confirmed=self.park_confirmed_at > 0.0,
            stop_in_progress=self._stop is not None,
            pending_start=self.pending_start is not None,
            mission_active=(self.mission_id is not None
                            or self.mission_kind is not None),
            route_active=(self.pilot is not None or self.route is not None),
            goal_active=self.goal_handle is not None,
            docking_active=bool(docking is not None
                                and getattr(docking, 'run', None) is not None),
            teleop_claimed=self._web_teleop_claimed(),
            odom_fresh=self._odom_fresh(now),
            odom_quiet=self._odom_quiet())
        self._park_learning_blockers = blockers
        return not blockers

    def _advance_imu_calibration(self):
        bridge = self.imu_bridge
        status = bridge.calibration_status()
        if status == 'READY':
            self._finish_imu_calibration('IMU 校准完成', ok=True)
            return
        if status in ('REJECTED', 'TIMEOUT'):
            self._finish_imu_calibration(
                f'IMU 校准未完成（{status}）', ok=False)
            return
        if bridge.mode != 'CALIBRATING' or bridge.armed:
            return
        ack = bridge.last_ack
        if ack is None or not bridge.ack_fresh():
            return
        if ack.calibration_request_id != bridge.request_id:
            return
        self._call_imu_service(self.imu_calibrate_client, '校准')
        bridge.mark_armed()

    def _call_imu_service(self, client, label):
        if not client.service_is_ready():
            self._warn(f'{label}服务不可用')
            return None
        future = client.call_async(Trigger.Request())
        future.add_done_callback(
            lambda result, name=label: self._imu_service_done(result, name))
        return future

    def _imu_service_done(self, future, label):
        try:
            response = future.result()
        except Exception as error:
            self._warn(f'{label}调用失败: {error}')
            return
        if not response.success:
            self._warn(f'{label}未执行: {response.message}')
        else:
            self._info(f'{label}: {response.message}')

    def _finish_imu_calibration(self, message, ok):
        if ok:
            self.imu_bridge.complete_calibration()
            self._info(message)
        else:
            self.imu_bridge.fail_calibration(message)
            self._warn(message)
        self._release_calibration_activity()

    def _release_calibration_activity(self, request_id=None):
        if self.site_store is None:
            return
        try:
            activity = self.site_store.active_activity()
            if activity and activity['kind'] == 'calibration':
                if request_id is None or activity['ident'] == request_id:
                    self.site_store.release_activity(
                        activity['ident'], reason='calibration_finished')
        except Exception as error:
            self._warn(f'释放校准占用失败: {error}')

    def policy_ack_cb(self, message):
        try:
            ack = parse_ack(message.data, time.monotonic())
        except ProtocolError as error:
            self._warn(f'忽略无效 IMU ack: {error}')
            return
        self.imu_bridge.on_ack(ack)

    def _begin_imu_calibration(self):
        if self.estop_active:
            return False, '急停锁定中，不能校准'
        if self.state not in ('IDLE', 'DOCKED'):
            return False, f'当前状态为 {self.state}，不能校准'
        if (not self.imu_calibrate_client.service_is_ready()
                or not self.imu_bridge.ack_fresh()):
            return False, 'IMU 去偏节点未就绪，无法校准'
        ok, message, request_id = self.imu_bridge.request_calibration()
        if not ok:
            return False, message
        if self.site_store is not None:
            try:
                self.site_store.claim_activity(
                    'calibration', request_id, self.imu_bridge.session)
            except Exception as error:
                self.imu_bridge.cancel_calibration()
                return False, f'活动槽被占用，不能校准: {error}'
        self._info(f'{message} request={request_id}')
        return True, f'{message} request={request_id}'

    def on_imu_calibrate(self, request, response):
        del request
        ok, message = self._begin_imu_calibration()
        response.success = ok
        response.message = message
        return response

    def on_imu_cancel(self, request, response):
        del request
        was = self.imu_bridge.cancel_calibration()
        self._call_imu_service(self.imu_cancel_client, '取消校准')
        self._release_calibration_activity()
        response.success = True
        response.message = '已中止本次校准' if was else '当前没有进行中的校准'
        return response

    def on_residual_allow(self, request, response):
        del request
        if self.state not in ('IDLE', 'DOCKED') or self.pending_start is not None:
            response.success = False
            response.message = f'当前状态为 {self.state}，不能允许残差学习'
            return response
        ok, message = self.imu_bridge.allow_residual()
        response.success = ok
        response.message = message
        if ok:
            self._info(message)
        return response

    def on_residual_revoke(self, request, response):
        del request
        was = self.imu_bridge.revoke_residual()
        response.success = True
        response.message = ('残差学习授权已撤销' if was else '当前没有生效的授权')
        return response

    def _odom_fresh(self, now):
        return (self._odom_mono > 0.0
                and now - self._odom_mono <= ODOM_STALE_SECONDS)

    def begin_stop(self, kind, ident, final_state, message='',
                   reason_code='', phase='', callback=None,
                   failure_phase='', trigger_code='', keep_mission=False,
                   verify=None, root_cause=''):
        """Hold zero velocity until the robot is provably stopped.

        The terminal state is written only after this completes.  If the robot
        cannot be confirmed stopped within the timeout the controller reports
        FAULT and keeps the motion suppression instead of pretending to be idle.

        ``failure_phase`` / ``trigger_code`` keep the original cause when the
        stop itself fails, so ``STOP_NOT_CONFIRMED`` never hides ``TF_STALE``.

        ``verify`` is an optional final check evaluated once the quiet window is
        satisfied, *before* the terminal state is written.  It must return
        ``(ok, code, message)``; ``ok=False`` rewrites this stop as
        ``FAILED`` with that code instead of the requested ``final_state``
        (plan 72 F4: a proven stop is not a proven position).

        ``kind`` names the *activity* being stopped ('mission', 'route').
        It is stored as ``activity_kind`` in evidence: the 2026-11-02 crash was
        a payload field that reused the trace event's own argument name, so the
        row schema must not contain a second ``kind``.
        """

        if self.conveyor_runner is not None and self.conveyor_runner.active:
            self.conveyor_runner.cancel('底盘任务进入停车流程')
            self._conveyor_return_context = None
        self._stop_manual_conveyor('底盘任务进入停车流程')
        if self._plc_handoff is not None:
            self._plc_handoff = None
            self._conveyor_return_context = None
        now = time.monotonic()
        self._stop = {
            'kind': kind,
            'ident': ident,
            'final_state': final_state,
            'message': message,
            'reason_code': reason_code,
            'phase': phase,
            'failure_phase': failure_phase,
            'trigger_code': trigger_code,
            'root_cause': str(root_cause or ''),
            'started': now,
            'zero_sent_at': now,
            'zero_sent_at_mono': now,
            'still_since': None,
            'callback': callback,
            # Plan 72 P2: an *internal* handover (coarse→dock, dock→return)
            # stops the vehicle but keeps the mission and its activity slot.
            'keep_mission': bool(keep_mission),
            # Plan 72 F4: optional "is this the right place?" proof, run once
            # the stop itself is proven and before any success is written.
            'verify': verify,
        }
        self.state = 'STOPPING'
        # Plan 63 A: a stop is starting, so any earlier park proof is void.
        self.park_confirmed_at = 0.0
        self._park_learning_blockers = ()
        self._publish_zero()
        # Not part of the safety path: a recorder fault here must not stop the
        # stop state machine or the zero-velocity hold that just started.
        self._trace_event(
            'stop_begin', activity_kind=kind, final_state=final_state,
            reason_code=reason_code, failure_phase=failure_phase,
            trigger_code=trigger_code, mission_id=ident,
            phase=phase, root_cause=str(root_cause or '') or None)

    def recheck_stop(self):
        """Re-prove parking without restarting or rewriting the failed task."""
        if (self.state != 'FAULT' or not self._stop_fault or self.estop_active
                or self._stop or self.mission_id or self.pending_start or self.pilot
                or self._plc_handoff or self._web_teleop_claimed()
                or self._conveyor_manual_deadline is not None
                or (self.conveyor_runner and self.conveyor_runner.active)
                or (getattr(self, 'docking', None) and self.docking.run is not None)):
            self._warn('当前状态不允许复核停车')
            return
        if not self._stop_manual_conveyor('复核停车') or not self._odom_fresh(time.monotonic()):
            self._warn('复核停车需要传送带关闭且底盘里程计在线')
            return
        self.begin_stop('fault_recheck', None, 'IDLE', '停车复核通过，已恢复待命')

    def _tick_stop(self):
        stop = self._stop
        if stop is None:
            self.state = 'IDLE'
            return
        now = time.monotonic()
        self._publish_zero()
        fresh = self._odom_fresh(now)
        quiet = (
            fresh
            and abs(self._odom_vx) <= STOP_LINEAR_LIMIT
            and abs(self._odom_vy) <= STOP_LINEAR_LIMIT
            and abs(self._odom_wz) <= STOP_ANGULAR_LIMIT)
        if stop['kind'] == 'fault_recheck':
            quiet = (quiet and now - stop['started'] <= STOP_TIMEOUT_SECONDS
                     and self._odom_mono > stop['started']
                     and (self.conveyor_outputs is None or self.conveyor_guard.permitted()))
        if quiet:
            if stop['still_since'] is None:
                stop['still_since'] = now
            proof_time = self._odom_mono if stop['kind'] == 'fault_recheck' else now
            if proof_time - stop['still_since'] >= STOP_HOLD_SECONDS:
                self._stop_final_check(stop)
                self._finish_stop(confirmed=True)
                return
        else:
            stop['still_since'] = None
        if now - stop['started'] > STOP_TIMEOUT_SECONDS:
            stop['feedback'] = {
                'odom_age_s': round(now - self._odom_mono, 3) if self._odom_mono > 0 else None,
                'odom_fresh': fresh,
                'velocity': [round(v, 5) if math.isfinite(v) else None
                             for v in (self._odom_vx, self._odom_vy, self._odom_wz)],
                'quiet_s': (round(now - stop['still_since'], 3)
                            if stop['still_since'] is not None else 0.0),
            }
            self._finish_stop(confirmed=False)

    def _stop_final_check(self, stop):
        """Run the optional ``verify`` hook and rewrite the stop on refusal.

        The stop itself stays *proven* here: the vehicle is quiet and the hold
        window passed.  What fails is the claim about where it stopped, so the
        terminal write keeps ``stop_confirmed=True`` while replacing the
        requested success state and reason with the failure the check reported.
        The post-stop callback (which would declare success) is dropped.
        """

        check = stop.get('verify')
        if check is None:
            return
        stop['verify'] = None
        try:
            result = check()
        except Exception as error:  # noqa: BLE001 - a check fault is a refusal
            code = 'ENTRY_POSE_INVALID' if stop.get('phase') == 'TOPOLOGY_ENTRY' else 'DOCK_INTERNAL_ERROR'
            result = (False, code,
                      f'停车后核实异常: {type(error).__name__}: {error}')
        if result is None:
            return
        try:
            ok, code, message = result
        except (TypeError, ValueError):
            self._warn('停车后核实返回值无效，按未通过处理')
            ok, code, message = (False, 'DOCK_INTERNAL_ERROR',
                                 '停车后核实返回值无效')
        if ok:
            return
        code = str(code or 'STOP_NOT_CONFIRMED')
        if code not in DOCK_FAILURE_CODES and not (stop.get('phase') == 'TOPOLOGY_ENTRY' and code == 'ENTRY_POSE_INVALID'):
            code = 'DOCK_INTERNAL_ERROR'
        message = str(message or code)
        stop['final_state'] = 'FAILED'
        stop['message'] = message
        stop['reason_code'] = code
        stop['failure_phase'] = stop.get('phase') or 'STOPPING'
        stop['trigger_code'] = code
        stop['callback'] = None
        if stop['kind'] == 'mission':
            stop['keep_mission'] = False
        self._trace_event(
            'stop_final_check_failed', mission_id=stop.get('ident'),
            activity_kind=stop.get('kind'), phase=stop.get('phase'),
            code=code, message=message)
        self._error(f'停车后核实未通过（{code}）: {message}')

    def _finish_stop(self, confirmed):
        stop = self._stop
        self._stop = None
        if stop is None:
            self.state = 'ESTOP' if self.estop_active else 'IDLE'
            return
        summary = stop.get('return_pose_summary')
        check = self._dock_check_at_stop(stop, confirmed)
        if summary and self.site_store:
            try:
                self.site_store.add_event(
                    'info' if confirmed and not stop.get('reason_code') and not summary['step_code'] else 'warning',
                    'dock_return_pose_summary', operation_id=summary['mission_id'],
                    payload={**summary, 'stop_confirmed': confirmed,
                             **({'dock_pose_check': check} if check else {}),
                             'stop_code': stop.get('reason_code') or None})
            except Exception as exc:
                self._warn(f'返航位姿任务事件未写入: {exc}')
        elif check and self.site_store:
            # A partial leg can end before the first reverse tick.
            try:
                self.site_store.add_event(
                    'warning' if check['stop_code'] else 'info',
                    'dock_pose_check', operation_id=check['mission_id'], payload=check)
            except Exception as exc:
                self._warn(f'停靠位姿任务事件未写入: {exc}')
        kind = stop['kind']
        if kind == 'fault_recheck':
            if confirmed and not self.estop_active:
                confirmed = self._stop_manual_conveyor('复核停车完成')
            else:
                confirmed = False
            self._stop_fault = not confirmed
            self.state = 'ESTOP' if self.estop_active else ('IDLE' if confirmed else 'FAULT')
            if confirmed:
                self._stop_rechecked_mission = (self._last_failure or {}).get('mission_id')
                self.target_station = None
                self._info(stop['message'])
            else:
                self._error('停车复核未通过，保持 FAULT')
            self._trace_event('stop_recheck', confirmed=confirmed, feedback=stop.get('feedback'))
            return
        mission_ident = (stop['ident'] if kind == 'mission'
                         else self.mission_id)
        if not confirmed:
            self._stop_fault = True
            self._stop_rechecked_mission = None
            if kind in ('mission', 'dock_mission') and mission_ident \
                    and self.site_store:
                self._write_mission_state(
                    mission_ident, 'FAILED',
                    '未能确认停车（STOP_NOT_CONFIRMED）',
                    reason_code='STOP_NOT_CONFIRMED', phase='STOPPING',
                    failure_phase=stop.get('failure_phase')
                    or stop.get('phase'),
                    trigger_code=stop.get('trigger_code')
                    or stop.get('reason_code'),
                    stop_confirmed=False, root_cause=stop.get('root_cause'))
            self._last_failure = {
                'mission_id': mission_ident,
                'root_cause': stop.get('root_cause') or '',
                'feedback': stop.get('feedback'),
                'reason_code': 'STOP_NOT_CONFIRMED',
                'failure_phase': (stop.get('failure_phase')
                                  or stop.get('phase')),
                'trigger_code': (stop.get('trigger_code')
                                 or stop.get('reason_code')),
                'stop_confirmed': False,
                'at': time.time(),
            }
            self._clear_route()
            self.state = 'ESTOP' if self.estop_active else 'FAULT'
            # Plan 63 A: an unconfirmed stop is never a park proof.
            self.park_confirmed_at = 0.0
            self._error('停车未确认：保持零速并进入 FAULT')
            self._trace_event(
                'stop_timeout', mission_id=mission_ident,
                trigger_code=self._last_failure['trigger_code'],
                root_cause=stop.get('root_cause'), feedback=stop.get('feedback'),
                reason_code='STOP_NOT_CONFIRMED',
                activity_kind=kind)
            return
        if stop.get('keep_mission') and self.mission_id:
            # Internal handover of one NAV_DOCK mission: the stop is proven but
            # the mission stays RUNNING, keeps its activity slot and is *not*
            # written as SUCCEEDED here (plan 70 §6.3).
            self._end_route_control()
            self.state = 'ESTOP' if self.estop_active else 'IDLE'
            self.park_confirmed_at = 0.0
            if not self.estop_active:
                self.target_station = None
            self._info(stop['message'] or '停车已确认（任务内部交接）')
            self._trace_event(
                'stop_confirmed', mission_id=self.mission_id,
                final_state='RUNNING', activity_kind=kind,
                reason_code=stop['reason_code'],
                elapsed_ms=round(
                    (time.monotonic() - stop['started']) * 1000.0, 1))
            callback = stop.get('callback')
            if callback is not None and not self.estop_active:
                try:
                    callback()
                except Exception as error:  # noqa: BLE001
                    self._error(f'任务内部交接失败（已保持停止）: {error}')
                    self._trace_event(
                        'dock_handover_error', mission_id=self.mission_id,
                        error=f'{type(error).__name__}: {error}')
                    self._publish_zero()
                    self.state = 'ESTOP' if self.estop_active else 'IDLE'
                    self._fail_dock_mission(
                        'DOCK_INTERNAL_ERROR',
                        f'任务内部交接失败: {error}', phase='DOCK_STOP_CONFIRM')
            return
        if kind == 'mission' and stop['ident'] and self.site_store:
            self._write_mission_state(
                stop['ident'], stop['final_state'], stop['message'],
                reason_code=stop['reason_code'], phase=stop['phase'],
                failure_phase=(stop.get('failure_phase')
                               if stop['final_state'] == 'FAILED' else ''),
                trigger_code=stop.get('trigger_code'),
                stop_confirmed=True, root_cause=stop.get('root_cause'))
        if stop['final_state'] == 'FAILED':
            self._last_failure = {
                'mission_id': stop.get('ident'),
                'reason_code': stop['reason_code'],
                'failure_phase': (stop.get('failure_phase')
                                  or stop.get('phase')),
                'trigger_code': (stop.get('trigger_code')
                                 or stop['reason_code']),
                'root_cause': stop.get('root_cause') or '',
                'stop_confirmed': True,
                'at': time.time(),
            }
        self._clear_route()
        self.state = 'ESTOP' if self.estop_active else 'IDLE'
        # Plan 63 A: this stop was confirmed (fresh, quiet chassis odometry for
        # the hold window), so a DOCKED entered by the post-stop hook may learn
        # the residual until something owns motion again.  The learning itself
        # still requires the IMU-side stillness streak and a fresh READY ack.
        self.park_confirmed_at = 0.0 if self.estop_active else time.monotonic()
        if not self.estop_active:
            self.target_station = None
        self._info(stop['message'] or f'停车已确认（{stop["final_state"]}）')
        self._trace_event(
            'stop_confirmed', mission_id=stop.get('ident'),
            final_state=stop['final_state'],
            activity_kind=kind,
            reason_code=stop['reason_code'],
            elapsed_ms=round((time.monotonic() - stop['started']) * 1000.0, 1))
        callback = stop.get('callback')
        if callback is not None and not self.estop_active:
            # The mission state is already written and the robot is stopped;
            # a fault in the post-stop hook (e.g. entering FINE) must not kill
            # the controller or leave the state machine claiming motion.
            try:
                callback()
            except Exception as error:  # noqa: BLE001
                self._error(f'停车后处理失败（已保持停止）: {error}')
                self._trace_event(
                    'stop_callback_error', mission_id=stop.get('ident'),
                    error=f'{type(error).__name__}: {error}')
                self._publish_zero()
                self.state = 'ESTOP' if self.estop_active else 'IDLE'
                self.target_station = None

    def _write_mission_state(self, mission_id, state, message='',
                             reason_code='', phase='', failure_phase='',
                             trigger_code='', stop_confirmed=None,
                             root_cause=None):
        if mission_id:
            self._task_failed = state == 'FAILED'
        if self.site_store is None or not mission_id:
            return
        try:
            self.site_store.update_mission_state(
                str(mission_id), state, actor='station_controller',
                message=message or None, reason_code=reason_code or None,
                phase=phase or None,
                failure_phase=failure_phase or None,
                trigger_code=trigger_code or None,
                stop_confirmed=stop_confirmed,
                root_cause=root_cause or None)
        except TypeError as error:
            # An older store in the same process (tests, rollback image) does
            # not accept the attribution columns; keep the state write alive
            # but say so instead of silently dropping the reason.
            self._warn(f'任务状态写回缺少归因字段支持: {error}')
            try:
                self.site_store.update_mission_state(
                    str(mission_id), state, actor='station_controller',
                    message=message or None, reason_code=reason_code or None,
                    phase=phase or None)
            except Exception as inner:
                self._warn(f'任务状态写回失败: {inner}')
        except Exception as error:
            self._warn(f'任务状态写回失败: {error}')
        try:
            self.site_store.release_activity(
                str(mission_id), reason=state.lower())
        except Exception as error:
            self._warn(f'活动槽释放失败: {error}')

    def set_initial_pose(self, value):
        if self.estop_active:
            self._warn('急停锁定中，拒绝设置初始位姿')
            return False
        try:
            parts = str(value).split(',')
            if len(parts) != 3:
                raise ValueError('需要 x,y,yaw')
            x, y, yaw = (float(part) for part in parts)
            if not all(math.isfinite(item) for item in (x, y, yaw)):
                raise ValueError('坐标必须是有限数值')
        except (TypeError, ValueError) as error:
            self._warn(f'初始位姿无效: {error}')
            return False
        message = PoseWithCovarianceStamped()
        message.header.frame_id = 'map'
        message.header.stamp = self.get_clock().now().to_msg()
        message.pose.pose.position.x = x
        message.pose.pose.position.y = y
        message.pose.pose.orientation.z = math.sin(yaw / 2.0)
        message.pose.pose.orientation.w = math.cos(yaw / 2.0)
        message.pose.covariance[0] = 0.25
        message.pose.covariance[7] = 0.25
        message.pose.covariance[35] = 0.0685
        self.last_amcl_mono = 0.0
        self.initial_pose_sent_at = time.monotonic()
        self.initial_pose_pub.publish(message)
        self.initial_pose_stamp = (message.header.stamp.sec
                                   + message.header.stamp.nanosec / 1e9)
        self._info(
            f'已发布初始位姿 map ({x:.2f},{y:.2f},{yaw:.3f})，'
            f'等待新的 AMCL 位姿')
        return True

    def reset_map_session(self):
        """A new MAPPING session starts with no saved map of its own.

        Without this the previous session's "saved" state survives, so the Web
        page would neither warn before stopping nor show that this run is still
        unsaved.
        """
        self.map_save_state = 'idle'
        self.map_save_name = None
        self.map_save_message = ''
        self.map_save_map_id = None
        self.map_save_map_revision = None
        self.map_saved_at = 0.0
        self.save_map_future = None
        self._info('开始建图：本次地图尚未保存')

    def save_map(self, name):
        if self.site_store is None:
            self._map_save_failed('地图保存失败，数据存储未就绪')
            return False
        name = str(name or 'candidate').strip()
        if not ROUTE_NAME_PATTERN.fullmatch(name):
            self._map_save_failed('地图名称只能包含字母、数字、下划线和连字符')
            return False
        client = None
        for candidate in (self.save_map_client, self.save_map_alt_client):
            if candidate is not None and candidate.service_is_ready():
                client = candidate
                break
        if client is None:
            self._map_save_failed(
                '地图保存服务未就绪：请确认 MAPPING 模式已启动且 map_saver 为 active')
            return False
        if self.save_map_future is not None and not self.save_map_future.done():
            self._map_save_failed('已有地图保存在进行中，请等待完成')
            return False
        base = (self.site_store.exports_dir
                / f'candidate-{name}-{int(time.time())}')
        request = SaveMap.Request()
        request.map_url = str(base)
        request.image_format = 'pgm'
        request.map_mode = 'trinary'
        request.free_thresh = 0.25
        request.occupied_thresh = 0.65
        self.map_save_state = 'saving'
        self.map_save_name = name
        self.map_save_message = f'正在保存候选地图 {name}'
        self.map_save_future = client.call_async(request)
        self.map_save_future.add_done_callback(
            lambda future, target=base, map_name=name:
            self._save_map_cb(future, target, map_name))
        self._info(self.map_save_message)
        return True

    def _map_save_failed(self, message):
        self.map_save_state = 'failed'
        self.map_save_message = message
        self.map_saved_at = time.time()
        self._warn(message)
        if self.site_store is not None:
            try:
                self.site_store.add_event(
                    'warn', 'map_save_failed', None, None,
                    {'message': message, 'name': self.map_save_name})
            except Exception:
                pass

    def _save_map_cb(self, future, target, name):
        try:
            result = future.result()
            if result is None or not result.result:
                raise RuntimeError('map_saver 返回失败')
            yaml_path = target.with_suffix('.yaml')
            # Keep the operator's name as the map id so saving the same name
            # again becomes r2/r3 of that map instead of a new id per save.
            record = self.site_store.import_map(
                yaml_path, name=name, map_id=name, actor='map_saver')
            self.map_save_state = 'saved'
            self.map_save_map_id = record['id']
            self.map_save_map_revision = record['revision']
            self.map_saved_at = time.time()
            self.map_save_message = (
                f"候选地图已保存: {record['id']} r"
                f"{record['revision']}，需在 Web 中激活替换")
            self._info(self.map_save_message)
        except Exception as error:
            self._map_save_failed(f'地图保存失败: {error}')
        finally:
            self.save_map_future = None

    def _route_scan_blocked(self):
        scan = self.last_scan
        if (self.pilot is not None and self.arrival_policy != POLICY_INCOMING_HEADING_V2
                and getattr(self, '_topology_entry', None) is None):
            # Preserve legacy pilot behavior. Its dock handover retains its own
            # source-time precheck; the new continuous gate belongs to V2.
            if scan is None or time.monotonic() - self.last_scan_mono > .75:
                return True, '雷达数据不可用或已过期'
        else:
            fresh, _silence, source_age = self._scan_fresh(time.monotonic())
            if (not fresh or source_age is None or not math.isfinite(source_age)
                    or source_age < -0.25):
                return True, '雷达源时间或接收时间无效/已过期'
        driving = self.pilot is not None and self.pilot.state == PilotState.DRIVE
        if scan_has_obstacle(
                scan.ranges, scan.angle_min, scan.angle_increment,
                scan.range_min, scan.range_max, driving):
            reason = '前向障碍物进入保护距离' if driving else '周身障碍物影响原地旋转'
            return True, reason
        return False, ''

    def start_route(self, name):
        if self._stop_fault:
            self._warn('停车未确认，请先复核停车')
            return False
        if self.estop_active:
            self._warn('急停锁定中，请先复位')
            return False
        if self._web_teleop_claimed():
            self._warn('手动驾驶占用控制权，不能启动路线')
            return False
        if self.state in ACTIVE_MOTION_STATES:
            self._warn(f'当前状态为 {self.state}，请先取消或等待任务结束')
            return False
        if self.last_scan is None or time.monotonic() - self.last_scan_mono > 0.75:
            self._warn('路线未启动，雷达数据不可用或已过期')
            return False
        try:
            route = load_route(resolve_route_file(ROUTES_DIR, name))
        except RouteError as error:
            self._warn(str(error))
            return False
        if route.station and (
                route.station not in self.stations
                or not self.stations[route.station]['enabled']):
            self._warn(f'路线终点站点 {route.station} 未标定')
            return False
        self._queue_start('route', route)
        return True

    def _reject_mission(self, mission_id, message, reason_code):
        """Close a mission that cannot run, so it never stays ACCEPTED."""

        self._warn(message)
        self._write_mission_state(
            mission_id, 'FAILED', message,
            reason_code=reason_code, phase='PRECHECK')
        return False

    def start_mission(self, mission_id):
        self._dock_conveyor_task = {'schema': 's100.conveyor-task/1', 'steps': []}
        if self._stop_fault:
            return self._reject_mission(mission_id, '停车未确认，请先复核停车', 'STOP_NOT_CONFIRMED')
        if self.estop_active:
            return self._reject_mission(
                mission_id, '急停锁定中，任务未启动', 'ESTOP')
        if self._web_teleop_claimed():
            return self._reject_mission(
                mission_id, '手动驾驶占用控制权，任务未启动',
                'CONTROL_SOURCE_CONFLICT')
        if self.state in ACTIVE_MOTION_STATES:
            return self._reject_mission(
                mission_id,
                f'当前状态为 {self.state}，任务未启动', 'TASK_BUSY')
        if self.last_scan is None or time.monotonic() - self.last_scan_mono > 0.75:
            return self._reject_mission(
                mission_id, '雷达数据不可用或已过期，任务未启动',
                'SCAN_STALE')
        if self.site_store is None:
            return self._reject_mission(
                mission_id, '数据存储未就绪，任务未启动', 'STORE_UNAVAILABLE')
        try:
            mission = self.site_store.get_mission(str(mission_id))
        except Exception as error:
            return self._reject_mission(
                mission_id, f'读取任务失败: {error}', 'MISSION_NOT_FOUND')
        if mission.get('state') != 'ACCEPTED':
            self._warn(f'任务状态为 {mission.get("state")}，不能启动')
            return False
        active = self.site_store.active_map()
        if active is None or (
                mission['map_id'] != active['id']
                or mission['map_revision'] != active['revision']):
            return self._reject_mission(
                mission_id, '任务地图与活动地图不一致', 'MAP_REVISION_STALE')
        try:
            graph = self.site_store.get_graph(
                active['id'], active['revision'])
            if graph.graph_revision != mission['graph_revision']:
                return self._reject_mission(
                    mission_id, '任务图 revision 已过期，请重新规划',
                    'MAP_REVISION_STALE')
            route_data = mission.get('route') or {}
            try:
                policy = normalize_arrival_policy(
                    route_data.get('arrival_policy'))
                goal = str(mission.get('goal_node') or '')
                snapshot = mission.get('dock_snapshot')
                sequence = isinstance(snapshot, dict) and 'legs' in snapshot
                dock_goal = (
                    mission.get('kind') == 'NAV_DOCK'
                    and isinstance(snapshot, dict)
                    and str(snapshot.get('node_id') or '') == goal
                    and any(node.id == goal and node.kind == 'dock'
                            for node in graph.nodes))
                # Dock tasks use the arrival policy for coarse navigation;
                # their snapshot is still fully validated below before queueing.
                if (policy and mission.get('kind') != 'NAV_ONLY'
                        and not (dock_goal or sequence)):
                    return self._reject_mission(
                        mission_id,
                        '普通节点按驶入方向停车只支持仅导航任务（NAV_ONLY）',
                        FAIL_POLICY_UNSUPPORTED)
                if hash_route_payload(route_data) != mission.get('route_hash'):
                    raise ValueError('任务路线 hash 不一致')
                # Lossless snapshot restore: dropping the report 44 point
                # metadata here would silently downgrade a new-policy route.
                entry = route_data.get('topology_entry')
                if entry is not None:
                    external = entry.get('external_plc') is True
                    if mission.get('kind') != ('NAV_DOCK' if external else 'NAV_ONLY'):
                        raise ValueError('自动接入仅适用于导航任务')
                    anchor = next((n for n in graph.nodes if n.id == mission['start_node'] and n.enabled), None)
                    points = tuple(Waypoint(*xy) for xy in entry['points'])
                    if (anchor is None or len(points) < 2
                            or not all(math.isfinite(p.x) and math.isfinite(p.y) and p.yaw is None for p in points)
                            or (points[-1].x, points[-1].y) != (anchor.x, anchor.y)):
                        raise ValueError('自动接入路径与拓扑起点不一致')
                    access_route = RouteData('接入 ' + anchor.id, points, anchor.id, 'nav', None)
                only_entry = entry is not None and mission['start_node'] == mission['goal_node']
                route = access_route if only_entry else route_data_from_payload(
                    route_data, name=str(mission_id),
                    station=mission.get('goal_node'))
            except OrdinaryStopError as error:
                return self._reject_mission(
                    mission_id, error.message, error.code)
            if policy:
                config, error = self._load_ordinary_config(force=True)
                if error is not None:
                    return self._reject_mission(
                        mission_id, error.message, error.code)
                try:
                    if policy == POLICY_INCOMING_HEADING_V2:
                        validate_line_snapshot(
                            route.arrival_config, route.points,
                            tuple(mission.get('node_ids') or ()), config,
                            implementation_id=runtime_identity
                            .implementation_id(),
                            allow_test_evidence=self._allow_test_evidence(),
                            execution_profile=route.execution_profile)
                    else:
                        validate_snapshot(
                            policy, route.arrival_config, route.points,
                            tuple(mission.get('node_ids') or ()), config)
                except OrdinaryStopError as error:
                    return self._reject_mission(
                        mission_id, error.message, error.code)
        except (KeyError, TypeError, ValueError) as error:
            return self._reject_mission(
                mission_id, f'任务快照无效: {error}',
                'MISSION_SNAPSHOT_INVALID')

        dock_snapshot = None
        self._dock_legs = []
        if sequence:
            try:
                if (mission.get('kind') != 'NAV_DOCK'
                        or (route_data.get('plc_handoff') and not route_data.get('plc_sensor_cycle'))):
                    raise DockMissionError('逐站精停的任务类型或 PLC 设置无效')
                self._dock_legs = self._load_dock_legs(
                    snapshot, mission, graph, route, config)
            except (DockMissionError, OrdinaryStopError, KeyError, TypeError, ValueError) as error:
                return self._reject_mission(
                    mission_id, f'逐站精停快照无效: {error}', 'DOCK_SNAPSHOT_INVALID')
        elif mission.get('kind') == 'NAV_DOCK':
            dock_snapshot = mission.get('dock_snapshot')
            goal = str(mission.get('goal_node') or '')
            goal_node = next((item for item in graph.nodes
                              if item.id == goal), None)
            if goal_node is None or goal_node.kind != 'dock':
                return self._reject_mission(
                    mission_id, f'NAV_DOCK 的终点 {goal} 不是码头节点',
                    'DOCK_GOAL_REQUIRED')
            try:
                validate_dock_snapshot(dock_snapshot, node_id=goal)
                if str(dock_snapshot.get('snapshot_hash') or '') != \
                        dock_snapshot_hash(dock_snapshot):
                    raise DockMissionError('码头快照 hash 不一致')
                if (str(dock_snapshot.get('map_id')) != active['id']
                        or int(dock_snapshot.get('map_revision'))
                        != int(active['revision'])
                        or int(dock_snapshot.get('graph_revision'))
                        != int(mission['graph_revision'])):
                    raise DockMissionError('码头快照与任务的地图/图版本不一致')
            except (DockMissionError, TypeError, ValueError) as error:
                return self._reject_mission(
                    mission_id, f'码头任务快照无效: {error}',
                    'DOCK_SNAPSHOT_INVALID')

        try:
            self._external_plc = bool(entry and entry.get('external_plc') is True and mission.get('kind') == 'NAV_DOCK')
            self._dock_uses_plc = self._external_plc or (mission.get('kind') == 'NAV_DOCK'
                                   and route_data.get('plc_handoff') is True)
            self._plc_sensor_cycle = (self._dock_uses_plc
                                      and route_data.get('plc_sensor_cycle') is True)
            conveyor_snapshot = (self.conveyor_store.load()
                                 if mission.get('kind') == 'NAV_DOCK' and not self._dock_uses_plc
                                 else {'schema': 's100.conveyor-task/1',
                                       'steps': []})
        except (OSError, ValueError, TypeError) as error:
            return self._reject_mission(
                mission_id, f'传送带任务配置无效: {error}',
                'DOCK_SNAPSHOT_INVALID')
        self._dock_conveyor_task = conveyor_snapshot

        if self._dock_legs:
            leg_route, leg, dock = self._dock_legs.pop(0)
            return self._queue_dock_leg(mission, leg_route, leg, dock)
        options = dict(mission_id=str(mission_id),
            mission_kind=mission.get('kind'),
            node_ids=tuple(mission.get('node_ids') or ()),
            route_hash=mission.get('route_hash'),
            request_id=mission.get('request_id'),
            mission_generation=mission.get('generation'),
            session_id=mission.get('session_id'),
            edge_ids=tuple(route_data.get('edge_ids') or ()),
            dock_snapshot=dock_snapshot)
        if entry is None:
            return self._queue_start('mission', route, **options)
        handoff = {'next': None if only_entry else route, 'options': options, 'mode': entry['mode'],
                   'goal': mission['goal_node'],
                   'revision': (graph.map_id, graph.map_revision, graph.graph_revision)}
        return self._queue_start('mission', access_route, **{**options, 'node_ids': (),
                                 'edge_ids': ()}, entry=handoff)

    def _load_dock_legs(self, snapshot, mission, graph, route, config):
        legs = snapshot['legs']
        if (route.arrival_policy != POLICY_INCOMING_HEADING_V2 or len(legs) < 2
                or snapshot['snapshot_hash'] != dock_sequence_hash(legs)):
            raise DockMissionError('逐站路线 hash 或执行配置不一致')
        nodes, edges, stops, prepared = [], [], [], []
        dock_ids = {node.id for node in graph.nodes if node.kind == 'dock'}
        for index, leg in enumerate(legs):
            payload, dock = leg['route'], leg['dock']
            points = payload['node_ids']
            if (len(points) < 2 or (index and nodes[-1] != points[0])
                    or hash_route_payload(payload) != payload['route_hash']
                    or payload['arrival_policy'] != route.arrival_policy
                    or payload['execution_profile'] != route.execution_profile
                    or (dock is None and index != len(legs) - 1)):
                raise DockMissionError('分段路线不连续或快照无效')
            nodes.extend(points[1:] if index else points)
            edges.extend(payload['edge_ids'])
            if dock is not None:
                if (points[-1] not in dock_ids
                        or dock['snapshot_hash'] != dock_snapshot_hash(dock)
                        or any(dock[key] != mission[key] for key in
                               ('map_id', 'map_revision', 'graph_revision'))):
                    raise DockMissionError('分段码头快照和任务绑定不一致')
                validate_dock_snapshot(dock, node_id=points[-1])
                stops.append(len(nodes) - 1)
            leg_route = route_data_from_payload(
                payload, name=str(mission['id']), station=points[-1])
            validate_line_snapshot(
                leg_route.arrival_config, leg_route.points, tuple(points), config,
                implementation_id=runtime_identity.implementation_id(),
                allow_test_evidence=self._allow_test_evidence(),
                execution_profile=leg_route.execution_profile)
            prepared.append((leg_route, payload, dock))
        if (not stops or snapshot['stop_indices'] != stops
                or nodes != list(mission['node_ids'])
                or edges != mission['route']['edge_ids']):
            raise DockMissionError('分段节点、边或精停位置不一致')
        return prepared

    def _queue_dock_leg(self, mission, route, payload, dock):
        return self._queue_start(
            'mission', route, mission_id=mission['id'],
            mission_kind='NAV_DOCK' if dock else 'NAV_ONLY',
            node_ids=tuple(payload['node_ids']), edge_ids=tuple(payload['edge_ids']),
            route_hash=payload['route_hash'], dock_snapshot=dock,
            request_id=mission.get('request_id'), mission_generation=mission.get('generation'),
            session_id=mission.get('session_id'))

    def _pilot_v3_enabled(self):
        """Board-level interlock for the driving navigation_v3 controller."""

        return _env_flag(PILOT_V3_ENABLE_ENV, False)

    def _allow_test_evidence(self):
        """Is this process the isolated acceptance instance (plan 50 §6.2)?

        ``test_only`` evidence must never make a *production* site ready, so this
        is off by default.  The isolated browser instance sets
        ``STATION_LINE_STOP_V2_TEST_EVIDENCE=1`` and the capability block keeps
        reporting ``test_only_evidence=true``, so a test-only instance can never
        be mistaken for an approved site.
        """

        return _env_flag('STATION_LINE_STOP_V2_TEST_EVIDENCE', False)

    # ------------------------------------------------------------------
    # Report 44: ordinary-node arrival policy
    # ------------------------------------------------------------------
    def _load_ordinary_config(self, force=False):
        """Read/cache the on-site permission file (1 s TTL, forced on start).

        A mission start must never be released by a cached "enabled" verdict,
        so every start path passes ``force=True``.

        Plan 52 R3: the running safety gate additionally needs to notice a
        *revocation* quickly.  The file signature (mtime+size) is checked on
        every call, so a changed, deleted or replaced file is re-read within one
        control cycle; nothing here blocks: a signature check is one ``stat`` and
        a parse only happens when the bytes changed.
        """

        now = time.monotonic()
        signature = _config_file_signature()
        previous = getattr(self, '_ordinary_cfg_signature', None)
        if (not force and self._ordinary_cfg_at > 0.0
                and signature == previous
                and now - self._ordinary_cfg_at < 1.0):
            return self._ordinary_cfg, self._ordinary_cfg_error
        try:
            config = load_config()
            error = None
        except OrdinaryStopError as exc:
            config = None
            error = exc
        self._ordinary_cfg = config
        self._ordinary_cfg_error = error
        self._ordinary_cfg_at = now
        self._ordinary_cfg_signature = signature
        return config, error

    def _line_stop_live_problem(self):
        """Plan 52 R3: the *current* site permission, not the frozen snapshot.

        The frozen snapshot explains what the mission was approved to do; this
        check can only take rights away.  It is consulted from the production
        dispatch (``_spin_route``) on every cycle, so revoking a node's spin
        clearance, disabling the file, or replacing it with different numbers
        stops the relevant non-zero output immediately instead of waiting for
        the mission to end.

        Returns ``(message, code)`` or ``None``.  Reads are non-blocking (see
        ``_load_ordinary_config``).
        """

        if self.arrival_policy != POLICY_INCOMING_HEADING_V2:
            return None
        config, error = self._load_ordinary_config()
        if error is not None:
            return (f'现场许可配置失效，停止路线: {error.message}', error.code)
        if config is None:
            return ('现场许可配置文件已被移除或路径失效，停止路线',
                    FAIL_POLICY_UNSUPPORTED)
        if not config.enabled:
            return ('现场许可已停用（enabled=false），停止路线',
                    FAIL_POLICY_UNSUPPORTED)
        phase = getattr(self.pilot, 'phase', '') or ''
        index = int(getattr(self.pilot, 'index', 0) or 0)
        points = getattr(self.route, 'points', ()) if self.route else ()
        # DEPARTURE_ALIGN rotates at ``points[index - 1]`` (the node just left),
        # the terminal correction/verify/hold work at ``points[index]``.
        if phase == 'DEPARTURE_ALIGN':
            start = getattr(self.pilot, 'segment_start_index', index - 1)
            node = points[start] if 0 <= start < len(points) else None
        elif phase in ('YAW_CORRECT', 'VERIFY_STOP', 'NODE_HOLD'):
            node = points[index] if 0 <= index < len(points) else None
        else:
            node = None
        node_id = getattr(node, 'node_id', None) if node is not None else None
        # A revoked *permission* is named as such before the generic "config
        # changed" verdict: both stop the route, but only this one tells the
        # operator which node lost its clearance.
        if node_id is not None:
            if phase in ('DEPARTURE_ALIGN', 'YAW_CORRECT'):
                if not config.allows_spin_node(node_id):
                    return (f'节点 {node_id} 的原地转动许可已被撤销，'
                            '立即停止旋转', FAIL_TURN_NOT_ALLOWED)
            elif phase in ('VERIFY_STOP', 'NODE_HOLD'):
                if (not config.allows_ordinary_node(node_id)
                        or not config.allows_spin_node(node_id)):
                    return (f'节点 {node_id} 的停车许可已被撤销，'
                            '撤销本轮到站资格', FAIL_TURN_NOT_ALLOWED)
        frozen = (getattr(self, 'arrival_config', None) or {}).get('config_hash')
        snapshot = getattr(self, 'arrival_config', None) or {}
        if (snapshot.get('evidence') or {}).get('runtime_binding'):
            config = bind_line_stop_config(
                config, snapshot.get('map_id'), snapshot.get('map_revision'),
                snapshot.get('graph_revision'),
                runtime_identity.implementation_id(),
                allow_test_evidence=self._allow_test_evidence())
        if frozen and config.config_hash() != frozen:
            return ('现场许可配置在任务执行期间发生变化，停止路线并需重新预览',
                    FAIL_CONFIG_STALE)
        return None

    def _live_spin_nodes(self):
        config = self._ordinary_cfg
        if config is None:
            return ()
        return tuple(getattr(config, 'spin_node_ids', ()) or ())

    def ordinary_readiness(self):
        """What the page may show about the new policy (never raises)."""

        config, error = self._load_ordinary_config()
        if error is not None:
            data = unconfigured_readiness(error.message)
            data['reason_code'] = error.code
            return data
        if config is None:
            return unconfigured_readiness(
                '未配置普通节点停车许可（'
                f'{ORDINARY_STOP_CONFIG_ENV} 未设置或文件缺失）')
        return config.readiness(
            allow_test_evidence=self._allow_test_evidence())

    def _arrival_start_refusal(self, route, mode, node_ids):
        """Why an arrival-policy route may not start, or ``None`` when it may."""

        if mode != PILOT_V3:
            return (
                '普通节点按驶入方向停车只能由 navigation_v3 真驱动执行'
                f'（当前 pilot_version='
                f'{getattr(route, "pilot_version", None)!r}），任务未启动',
                FAIL_POLICY_UNSUPPORTED)
        # Plan 52 R2: the original board-level driving interlock runs *first* for
        # every navigation_v3 branch, including the new V2 policy.  The V2
        # branch used to return before this check, so a snapshot with the
        # activation flag set started the new pilot while the V3 drive switch was
        # still off.  Both switches must be on; neither may imply the other.
        if not self._pilot_v3_enabled():
            return start_refusal(PILOT_V3, False)
        if node_ids is None:
            return ('普通节点停车策略需要拓扑任务快照中的节点顺序，'
                    '不能由独立路线文件启动', FAIL_POLICY_UNSUPPORTED)
        policy = normalize_arrival_policy(getattr(route, 'arrival_policy', None))
        if policy == POLICY_INCOMING_HEADING_V2:
            return self._line_stop_start_refusal(route, node_ids)
        config, error = self._load_ordinary_config(force=True)
        if error is not None:
            return error.message, error.code
        try:
            validate_snapshot(route.arrival_policy, route.arrival_config,
                              route.points, tuple(node_ids), config)
        except OrdinaryStopError as exc:
            return exc.message, exc.code
        return None

    def _line_stop_start_refusal(self, route, node_ids):
        """Plan 50 gate at execution time: contract, software, switch, config.

        The service refuses a bad *creation*; this refuses a bad *snapshot*.
        Both must exist: a row written by an older build, or by a build whose
        sources changed afterwards, has to fail before any motion (plan 3.2).
        """

        snapshot = route.arrival_config or {}
        current_impl = runtime_identity.implementation_id()
        try:
            normalize_contract_version(
                snapshot.get('contract_version'), required=True)
        except OrdinaryStopError as error:
            return error.message, error.code
        if snapshot.get('guidance_policy') != GUIDANCE_POLICY_LINE_CAPTURE_V1:
            return ('任务快照的 guidance_policy 不是 line_capture_v1，'
                    '任务未启动', FAIL_PROFILE_UNSUPPORTED)
        frozen_impl = snapshot.get('implementation_id')
        if frozen_impl and frozen_impl != current_impl:
            return ('任务快照的实现版本'
                    f' {frozen_impl} 与当前运行软件 {current_impl} 不一致，'
                    '请重新预览创建', FAIL_IMPLEMENTATION_MISMATCH)
        if not _env_flag('STATION_LINE_STOP_V2_ACTIVATE', False):
            return ('板端未通过维护步骤激活新版'
                    '（STATION_LINE_STOP_V2_ACTIVATE=1），任务未启动',
                    FAIL_PROFILE_UNSUPPORTED)
        config, error = self._load_ordinary_config(force=True)
        if error is not None:
            return error.message, error.code
        try:
            validate_line_snapshot(
                snapshot, route.points, tuple(node_ids), config,
                implementation_id=current_impl,
                allow_test_evidence=self._allow_test_evidence(),
                execution_profile=route.execution_profile)
        except OrdinaryStopError as exc:
            return exc.message, exc.code
        return None

    def _motion_sample(self):
        """Actual chassis feedback with both clocks (never the command)."""

        return MotionSample(
            vx=self._odom_vx, vy=self._odom_vy, wz=self._odom_wz,
            source_stamp=self.odom_stamp, received_mono=self._odom_mono)

    def _record_route_trace(self, now_mono, pose, output):
        """Plan 52 R8: ~10 Hz per-cycle evidence from the production dispatch.

        The sparse node events could not answer the only three questions that
        matter when the vehicle drifts left: was a positive ``w`` commanded,
        did the body keep rotating after ``w`` reached zero, and did the map
        heading agree with the body?  This row carries the frozen identity, the
        axis errors, both commands, the measured twist with its stamps and the
        pairing gap, so those questions are answerable from the file.

        Ordering rules from plan section 7: the command is already published
        before this runs, the writer is bounded and asynchronous, and any
        recorder fault is swallowed (``_trace_event`` handles that).  A phase
        change is recorded immediately, not sampled at 10 Hz.
        """

        writer = self._trace
        if writer is None:
            return
        try:
            detail = {}
            reader = getattr(self.pilot, 'snapshot', None)
            if callable(reader):
                detail = reader()
        except Exception as error:  # noqa: BLE001 - evidence only
            self._trace_failures += 1
            self._trace_last_error = f'{type(error).__name__}: {error}'
            return
        previous_phase = getattr(self, '_trace_phase', None)
        phase = detail.get('arrival_phase')
        switch = phase != previous_phase
        self._trace_phase = phase
        recovery_event = output.event in ('capture_recovery_ready', 'capture_recovery_discarded',
                                          'capture_recovery_recheck', 'drive_pair_wait',
                                          'drive_pair_recovered')
        if not switch and not recovery_event and now_mono < getattr(self, '_trace_sample_at', 0.0):
            return
        self._trace_sample_at = now_mono + getattr(
            self, '_trace_sample_seconds', 0.1)
        config = self.arrival_config or {}
        motion = self._motion_sample()
        measured = detail.get('measured') or {}
        stamps = detail.get('stamps') or {}
        pose_stamp = stamps.get('pose')
        odom_stamp = stamps.get('odom')
        pairing_gap = None
        if pose_stamp is not None and odom_stamp is not None:
            pairing_gap = round(float(pose_stamp) - float(odom_stamp), 6)
        # Plan 54 G3: pair the map pose stamp with the odometry pose received at
        # the same instant, and derive map->odom from that pair.  The newest
        # sample is never substituted for a same-time one.
        paired = self._paired_odom_pose(pose_stamp)
        map_to_odom = self._map_to_odom(pose, paired, pose_stamp)
        point_index = detail.get('point_index')
        incoming_edge_id, incoming_edge_status = self._incoming_edge(
            point_index)
        map_pose = {'x': _rounded(getattr(pose, 'x', None), 6),
                    'y': _rounded(getattr(pose, 'y', None), 6),
                    'yaw': _rounded(getattr(pose, 'yaw', None), 6)}
        odom_pose = None
        if paired.get('valid'):
            odom_pose = {
                'x': _rounded(paired.get('x'), 6),
                'y': _rounded(paired.get('y'), 6),
                'yaw': _rounded(paired.get('yaw'), 6),
                'frame_id': paired.get('frame_id'),
                'child_frame_id': paired.get('child_frame_id'),
                'source_stamp': paired.get('source_stamp'),
                'received_mono': paired.get('received_mono'),
            }
        counters = {}
        reader = getattr(writer, 'counters', None)
        if callable(reader):
            try:
                counters = dict(reader())
            except Exception:  # noqa: BLE001 - evidence only
                counters = {}
        self._trace_event(
            'route_tick',
            mission_id=self.mission_id,
            request_id=self.mission_request_id,
            request_id_status=(
                'value' if self.mission_request_id
                else 'not_provided' if self.mission_id else 'not_mission'),
            generation=self.mission_generation,
            generation_status=(
                'value' if self.mission_generation is not None
                else 'not_provided' if self.mission_id else 'not_mission'),
            session_id=self.mission_session_id,
            route_hash=self.route_hash,
            config_hash=config.get('config_hash'),
            implementation_id=config.get('implementation_id'),
            requested_profile=self.requested_profile,
            active_profile=self.active_profile,
            policies={
                'guidance_policy': detail.get('guidance_policy'),
                'arrival_policy': detail.get('arrival_policy'),
                'contract_version': detail.get('contract_version'),
            },
            map_id=config.get('map_id'),
            map_revision=config.get('map_revision'),
            graph_revision=config.get('graph_revision'),
            node_id=detail.get('node_id'),
            point_index=point_index,
            incoming_edge_id=incoming_edge_id,
            incoming_edge_status=incoming_edge_status,
            phase=phase,
            arrival_phase=phase,
            reference_point_id=(config.get('site_measurements') or {}).get(
                'reference_point_id'),
            reference_point_offset_m=detail.get('reference_point_offset_m'),
            map_pose=map_pose,
            # Plan 54 G3: name the two coordinate definitions explicitly.  The
            # map pose is the raw map->base_footprint pose the loop used; the
            # control pose is that pose transformed to the configured
            # measurement reference point, which is what the errors use.
            map_base_pose=map_pose,
            control_reference_pose=detail.get('control_pose'),
            odom_pose=odom_pose,
            odom_pose_status=('paired' if paired.get('valid')
                              else paired.get('reason')),
            paired_odom_pose=paired,
            paired_stamp_delta_s=paired.get('stamp_delta_s'),
            map_to_odom_at_stamp=map_to_odom,
            map_to_odom_status=('valid' if map_to_odom.get('valid')
                                else map_to_odom.get('reason')),
            theta=detail.get('theta'),
            psi_ref=detail.get('psi_ref'),
            psi_ref_status=detail.get('psi_ref_status'),
            e_cross=detail.get('e_cross'),
            e_psi=detail.get('e_psi'),
            e_long=detail.get('e_long'),
            e_lat=detail.get('e_lat'),
            e_yaw=detail.get('e_yaw'),
            s=detail.get('s'),
            r=detail.get('r'),
            v_raw=output.linear,
            w_raw=detail.get('w_cmd'),
            v_cmd=output.linear,
            w_cmd=output.angular,
            measured_vx=measured.get('vx'),
            measured_vy=measured.get('vy'),
            measured_wz=measured.get('wz'),
            saturation=(detail.get('limiter') or {}).get('status'),
            limiter=(detail.get('limiter') or {}).get('angular'),
            pose_stamp=pose_stamp,
            odom_stamp=odom_stamp,
            ros_now=_rounded(self._ros_now(), 6),
            monotonic_now=round(now_mono, 6),
            odom_age_s=(None if self._odom_mono <= 0.0 else
                        round(now_mono - self._odom_mono, 6)),
            pairing_gap_s=pairing_gap,
            clock_session=self.localization_session,
            capture_checks=detail.get('capture'),
            d_bound=(detail.get('brake') or {}).get('d_bound0'),
            v_eff=(detail.get('brake') or {}).get('v_eff0'),
            tau_bound_s=(detail.get('effective_control') or {}).get(
                'tau_bound_s'),
            a_brake_min=(detail.get('effective_control') or {}).get(
                'a_brake_min_m_s2'),
            spin_permission=detail.get('spin_allowed'),
            quiet=detail.get('quiet'),
            stable=detail.get('stable'),
            correction_entries=detail.get('correction_entries'),
            correction_seconds=detail.get('correction_seconds'),
            budgets=detail.get('budgets'),
            departure_guard=detail.get('departure_guard'),
            departure_static_updates=detail.get('departure_static_updates'),
            departure_workflow=detail.get('departure_workflow'),
            turn_response_recovery=detail.get('turn_response_recovery'),
            yaw_response=detail.get('yaw_response'),
            departure_update_request=detail.get('departure_update_request'),
            approach_axis=detail.get('approach_axis'),
            capture_recovery=detail.get('capture_recovery'),
            drive_localization_correction=detail.get('drive_localization_correction'),
            approach_entry_m=detail.get('approach_entry_m'),
            confirmed=(detail.get('last_node_stop') or {}).get('confirmed'),
            revoked=(detail.get('last_node_stop') or {}).get('revoked'),
            reason_code=output.reason,
            trigger_code=(getattr(self, '_last_permission_problem', None)
                          or {}).get('code'),
            phase_switch=bool(switch),
            trace_schema_version=2,
            odom_pose_failures=self._odom_pose_failures,
            odom_pose_last_error=self._odom_pose_last_error,
            dropped_records=counters.get('dropped'),
            event=output.event or None,
        )

    def _record_node_stop(self, output):
        """Structured evidence for the report 44 node-stop phases.

        Best effort only: a recorder fault must never touch the zero command
        or the failure path (the 2026-11-02 lesson).
        """

        pilot = self.pilot
        if pilot is None or self.arrival_policy is None:
            return
        detail = {}
        try:
            detail = pilot.snapshot()
        except Exception:  # noqa: BLE001 - evidence only
            detail = {}
        self._last_node_stop = detail.get('last_node_stop')
        config = self.arrival_config or {}
        node_stop_edge, node_stop_edge_status = self._incoming_edge(
            output.point_index)
        payload = {
            'mission_id': self.mission_id,
            'request_id': self.mission_request_id,
            'generation': self.mission_generation,
            'session_id': self.mission_session_id,
            'incoming_edge_id': node_stop_edge,
            'incoming_edge_status': node_stop_edge_status,
            'route_hash': self.route_hash,
            'config_hash': config.get('config_hash'),
            'pilot_version': self.pilot_mode,
            'arrival_policy': self.arrival_policy,
            'map_id': config.get('map_id'),
            'map_revision': config.get('map_revision'),
            'graph_revision': config.get('graph_revision'),
            'node_id': detail.get('node_id'),
            'point_index': output.point_index,
            'arrival_phase': detail.get('arrival_phase'),
            'target_yaw': detail.get('target_yaw'),
            'yaw_source': detail.get('yaw_source'),
            'e_yaw': detail.get('e_yaw'),
            'e_long': detail.get('e_long'),
            'e_lat': detail.get('e_lat'),
            'e_xy': detail.get('e_xy'),
            'correction_entries': detail.get('correction_entries'),
            'correction_seconds': detail.get('correction_seconds'),
            'spin_allowed': detail.get('spin_allowed'),
            'confirmed': (detail.get('last_node_stop') or {}).get('confirmed'),
            'revoked': (detail.get('last_node_stop') or {}).get('revoked'),
            'reason_code': output.reason,
            # Plan 50 evidence: the V2 fields are harmless ``None`` entries for
            # the V1 policy and let one export schema cover both.
            'execution_profile': self.requested_profile,
            'active_profile': self.active_profile,
            'guidance_policy': detail.get('guidance_policy'),
            'theta': detail.get('theta'),
            'e_cross': detail.get('e_cross'),
            'e_psi': detail.get('e_psi'),
            'target_yaw_deg': detail.get('target_yaw_deg'),
            'e_yaw_deg': detail.get('e_yaw_deg'),
            'capture': detail.get('capture'),
            'brake': detail.get('brake'),
            'budgets': detail.get('budgets'),
        }
        self._trace_event(output.event, **payload)
        store = self.site_store
        if store is None:
            return
        try:
            store.add_event(
                'warning' if output.event == 'node_stop_failed' else 'info',
                output.event, actor='station_controller',
                operation_id=self.mission_id, payload=payload)
        except Exception as error:  # noqa: BLE001 - evidence only
            self._warn(f'节点停车事件写入失败（不影响停车）: {error}')

    def _start_route_data(self, route, source_label='路径点导航',
                          mission_id=None, mission_kind=None, node_ids=None,
                          route_hash=None, request_id=None,
                          mission_generation=None, session_id=None,
                          edge_ids=None, dock_snapshot=None, access_goal=None):
        self._last_start_refusal = None
        requested = getattr(route, 'pilot_version', None)
        mode = normalize_pilot_mode(requested)
        if not pilot_mode_known(requested):
            self._warn(
                f'任务快照的 pilot_version={requested!r} 无法识别，按旧控制器执行')
        policy = getattr(route, 'arrival_policy', None)
        # Plan 72 P2: a NAV_DOCK mission may carry the V2 coarse-arrival policy
        # only when its destination is a dock AND the frozen dock snapshot is
        # present.  A normal node with the same policy stays refused.
        dock_goal = (mission_kind == 'NAV_DOCK' and dock_snapshot is not None
                     and str(dock_snapshot.get('node_id') or '')
                     == str(getattr(route, 'station', '') or ''))
        if policy:
            if mission_kind not in (None, 'NAV_ONLY') and not dock_goal:
                refusal = (
                    '普通节点按驶入方向停车只支持仅导航任务（NAV_ONLY）'
                    '或终点为码头的 NAV_DOCK，'
                    f'本次任务类型为 {mission_kind}，任务未启动',
                    FAIL_POLICY_UNSUPPORTED)
            else:
                refusal = self._arrival_start_refusal(route, mode, node_ids)
        else:
            refusal = start_refusal(mode, self._pilot_v3_enabled())
        if refusal is not None:
            self._last_start_refusal = refusal
            self._error(refusal[0])
            return False

        if mission_kind == 'NAV_DOCK':
            try:
                validate_dock_snapshot(
                    dock_snapshot, node_id=access_goal or getattr(route, 'station', None))
                if str(dock_snapshot.get('snapshot_hash') or '') != \
                        dock_snapshot_hash(dock_snapshot):
                    raise DockMissionError('码头快照 hash 不一致')
            except (DockMissionError, TypeError, ValueError) as error:
                refusal = (f'码头任务快照无效: {error}', 'DOCK_SNAPSHOT_INVALID')
                self._last_start_refusal = refusal
                self._error(refusal[0])
                return False

        self._reset_fine_tracking()
        self.goal_generations.invalidate()
        self.mission_id = mission_id
        self.mission_kind = mission_kind
        self.dock_snapshot = (dict(dock_snapshot)
                              if mission_kind == 'NAV_DOCK' else None)
        self.dock_mission = None
        self.mission_request_id = request_id
        self.mission_generation = mission_generation
        self.mission_session_id = session_id
        self.mission_edge_ids = tuple(edge_ids or ())
        self.route = route
        self.arrival_policy = policy
        self.arrival_config = (dict(route.arrival_config) if policy else None)
        self.requested_profile = getattr(route, 'execution_profile', None)
        is_v2 = policy == POLICY_INCOMING_HEADING_V2
        if is_v2:
            # Plan 50: the *active* profile is what this process will really
            # run.  Comparing it with the requested one is the check that the
            # 2026-11-04 tasks never had (journal said V2, snapshot said
            # nothing, so nobody could tell which law drove).
            self.active_profile = self.requested_profile or EXECUTION_PROFILE_NAV_LINE_STOP_V2
            if self.active_profile not in LINE_STOP_PROFILES:
                refusal = (
                    f'任务请求的执行配置 {self.requested_profile!r} 与本机实际'
                    f'可执行的 {LINE_STOP_PROFILES!r} 不一致，任务未启动',
                    FAIL_PROFILE_MISMATCH)
                self._last_start_refusal = refusal
                self._error(refusal[0])
                return False
            self.pilot = LineCapturePilot(
                route.points, arrival_config=self.arrival_config,
                require_local_pose=True, require_localization_settle=True,
                smooth=self.active_profile == EXECUTION_PROFILE_NAV_LINE_STOP_V25)
        elif policy:
            self.active_profile = self.requested_profile
            self.pilot = OrdinaryArrivalPilot(
                route.points, arrival_config=self.arrival_config)
        else:
            self.active_profile = self.requested_profile
            if mode == PILOT_V3:
                self.pilot = NavigationPilotV3(route.points)
            else:
                self.pilot = WaypointPilot(route.points)
        self.pilot_mode = mode
        self.requested_pilot = mode
        self.route_hash = route_hash
        self._last_node_stop = None
        self.shadow = None
        self._last_shadow_summary = None
        if mode == PILOT_V3_SHADOW:
            # The V2 pilot keeps the velocity exit; the v3 controller only
            # computes and records.  Shadow faults are contained below.
            self.shadow = ShadowRun(route.points)
            self._shadow_last_tick = 0.0
        self.route_name = route.name
        self.route_phase = PilotState.ALIGN.value
        self.route_index = 0
        self.route_point_count = len(route.points)
        self.last_valid_pose_mono = time.monotonic()
        self.route_blocked = False
        self.target_station = route.station or route.name
        station = self._route_station()
        self.dock_distance = self.effective_dock_distance(station)
        self.state = 'COARSE'
        detail = {
            PILOT_LEGACY: '逐段原地对准后直行（V2）',
            PILOT_V3: '连续纠偏（V3 低速首版）',
            PILOT_V3_SHADOW: 'V2 执行 + V3 影子记录（不接速度出口）',
        }.get(mode, mode)
        if policy:
            detail = ('V3 + 逐点按驶入方向停车（incoming_heading_v1）'
                      if not is_v2 else
                      'V3 + 路径轴线引导与正向停车 V2（line_capture_v1）')
        self._info(
            f'{source_label} -> {route.name}，{len(route.points)} 点，'
            f'控制器={detail}，到站模式={self.effective_dock_mode(station)}')
        if is_v2:
            config = self.arrival_config or {}
            self._trace_event(
                'line_stop_v2_start',
                execution_profile=self.requested_profile,
                active_profile=self.active_profile,
                guidance_policy=GUIDANCE_POLICY_LINE_CAPTURE_V1,
                arrival_policy=POLICY_INCOMING_HEADING_V2,
                contract_version=config.get('contract_version'),
                config_hash=config.get('config_hash'),
                implementation_id=config.get('implementation_id'),
                node_ids=list(node_ids or ()),
                route_hash=route_hash)
        return True

    def _end_route_control(self):
        """Release the pilot/shadow of the coarse segment, keep mission fields.

        Used by the NAV_DOCK handover: the coarse route is over, the vehicle is
        stopped, but the same mission and activity slot must continue into the
        dock/return phases (plan 70 §6.2).  Never clears ``mission_id``.
        """
        self._cancel_departure_update()

        # A shadow run that ends through cancel/localization-loss/estop must
        # still produce its summary; the alternative is silently losing the
        # comparison that decides whether v3 may ever drive.
        self._finish_shadow()
        if self.pilot is not None:
            try:
                self.pilot.cancel()
            except Exception as error:  # noqa: BLE001 - teardown only
                self._warn(f'清理路线控制器失败: {error}')
        self.route = None
        self.pilot = None
        self.pilot_mode = PILOT_LEGACY
        self.shadow = None
        self._shadow_last_tick = 0.0
        self.route_name = None
        self.route_phase = None
        self.route_index = 0
        self.route_point_count = 0
        self.last_valid_pose_mono = 0.0
        self.route_blocked = False
        self.arrival_policy = None
        self.arrival_config = None
        self.requested_profile = None
        self.active_profile = None

    def _clear_route(self):
        self._end_route_control()
        self._external_plc = False
        self._topology_entry = None
        self._dock_legs = []
        self._close_plc_sensors()
        if getattr(self, 'docking', None) is not None:
            try:
                self.docking.clear_mission_context()
                self.docking.clear_retreat()
            except Exception as error:  # noqa: BLE001 - teardown only
                self._warn(f'清理精停任务上下文失败: {error}')
        self.mission_id = None
        self.mission_kind = None
        self.dock_snapshot = None
        self.dock_mission = None
        self.mission_kind = None
        self._dock_pose = None
        self.mission_request_id = None
        self.mission_generation = None
        self.mission_session_id = None
        self.mission_edge_ids = ()
        self._trace_phase = None
        self._last_permission_problem = None

    def _finish_mission(self, state, message=None, reason_code='',
                        phase='', failure_phase='', trigger_code='',
                        stop_confirmed=None):
        """Write a terminal state for the current mission and free the slot."""

        mission_id = self.mission_id
        self.mission_id = None
        if mission_id is None:
            return
        self._write_mission_state(
            mission_id, state, message or '',
            reason_code=reason_code, phase=phase or state,
            failure_phase=failure_phase, trigger_code=trigger_code,
            stop_confirmed=stop_confirmed)

    def _abort_route(self, message, reason_code='', failure_phase='',
                     trigger_code=''):
        """Stop first; the FAILED state is written after the stop is proven."""

        if self.pilot is not None and self.pilot.active:
            self.pilot.cancel()
        self._warn(message)
        mission_id = self.mission_id
        self.begin_stop(
            'mission' if mission_id else 'route',
            mission_id, 'FAILED', message,
            reason_code=reason_code, phase='ABORTED',
            failure_phase=failure_phase or 'NAVIGATING',
            trigger_code=trigger_code or reason_code)

    def _complete_coarse(self, station, mission_kind=None, stop_confirmed=True):
        """Finish the coarse phase according to the task kind.

        ``NAV_ONLY`` is complete on arrival + confirmed stop.  ``NAV_DOCK`` keeps
        the mission RUNNING (``mission_kind`` is *not* cleared) and hands over to
        the dock mission: yaw alignment, bounded marker wait and then the real
        ``DockingRun`` through ``DockingRuntime.start_for_mission``; the
        ``_enter_fine`` gate is still used by the runtime but never starts a
        run by itself (plan 72 §5.2 C).

        ``stop_confirmed`` is the caller's evidence that the shared stop state
        machine proved the stop.  It is true for the post-stop hook; the NAV2
        action result path ends navigation without that proof, so it passes
        false and a parked vehicle it produces is not allowed to learn (plan 63
        A: "promote DOCKED only when *this* stop was confirmed").
        """

        kind = mission_kind or self.mission_kind or ''
        mode = self.effective_dock_mode(station) if station else 'aruco'
        if not stop_confirmed:
            self.park_confirmed_at = 0.0
        if kind == 'NAV_DOCK':
            self._begin_dock_handover(station, stop_confirmed=stop_confirmed)
            return
        self.mission_kind = None
        self.state = 'DOCKED'
        if kind == 'NAV_ONLY':
            self._info('到达并停稳：导航任务完成（未做视觉精停）')
        elif mode == 'nav':
            self._info('粗导航完成：本站按 nav 模式直接到站')
        else:
            self._info('到达并停稳；自动视觉精停未启用，需要时请用精停调试页')

    # ------------------------------------------------------------------
    # Plan 72 P2: one NAV_DOCK mission -- dock then reverse back
    # ------------------------------------------------------------------
    def _dock_failure_code(self, code, default='DOCK_FAILED'):
        code = str(code or '')
        if code in DOCK_FAILURE_CODES:
            return code
        if code == 'WAIT_TIMEOUT':
            return 'WAIT_TIMEOUT'
        return default

    def _write_mission_phase(self, phase, message=''):
        """Advance the *phase* of the still-running mission, keep the slot."""

        if self.site_store is None or not self.mission_id:
            return
        try:
            self.site_store.update_mission_state(
                str(self.mission_id), 'RUNNING',
                actor='station_controller', message=message or None,
                phase=phase)
        except Exception as error:  # noqa: BLE001 - phase is evidence
            self._warn(f'任务阶段写回失败: {error}')

    def _dock_odom_pose(self):
        profile = (self.dock_snapshot or {}).get('profile') or {}
        if profile.get('forward_strategy') != LINE_STRATEGY:
            sample = self._paired_odom_pose(self._pose_stamp)
            return dict(sample, source='/odom')
        if self._map_tf_stamp is None or self._pose_stamp is None:
            return {'valid': False, 'reason': 'map_stamp_unavailable',
                    'source': 'tf:odom_combined'}
        # Braking and stop confirmation still depend on measured wheel twist.
        # A replayed message can have a fresh receipt and a frozen source stamp.
        speed_age = self._ros_now() - self.odom_stamp
        checked_mono = time.monotonic()
        wheel = {
            'source_stamp_ros': self.odom_stamp if self.odom_stamp and math.isfinite(self.odom_stamp) else None,
            'source_age_s': speed_age if self.odom_stamp and math.isfinite(speed_age) else None,
            'received_mono': self._odom_mono or None,
            'receipt_age_s': checked_mono - self._odom_mono if self._odom_mono else None,
        }
        rejection = None
        if not self._odom_fresh(checked_mono):
            rejection = 'wheel_receipt_stale'
        elif not -ODOM_PAIR_TOLERANCE_S <= speed_age <= ODOM_STALE_SECONDS:
            rejection = 'wheel_source_age_out_of_range'
        elif not all(map(math.isfinite, (self._odom_vx, self._odom_vy, self._odom_wz))):
            rejection = 'wheel_twist_nonfinite'
        if rejection:
            return {'valid': False, 'reason': 'wheel_twist_unavailable',
                    'rejection': rejection, 'wheel': wheel, 'source': 'tf:odom_combined'}
        sample = self.docking.line_pose_sample(at=self._map_tf_stamp)
        sample['wheel'] = wheel
        if sample['valid']:
            delta = sample['source_stamp'] - self._pose_stamp
            sample['stamp_delta_s'] = delta
            if abs(delta) > ODOM_PAIR_TOLERANCE_S:
                sample.update(valid=False, reason='fused_pose_stamp_mismatch')
        return sample

    def _dock_pose_checkpoint(self, mission, stage, pose, odom, health=None,
                              *, transfer=None, reason=None):
        """Read the same pair as the controller, never request another TF."""
        if mission is None:
            return
        try:
            if health is not None and not health.healthy:
                reason = health.code or 'localization_unavailable'
            marker = ({'reason': 'waiting_for_marker'} if stage == 'handover'
                      else dock_pose_evidence.marker_observation(
                          self.docking, mission.context, time.monotonic()))
            quality = dock_pose_evidence.recent_quality(
                getattr(self, 'localization_quality', None), self.mission_id, pose)
            point = dock_pose_evidence.checkpoint(
                stage, pose, odom, self._pose_stamp, reason, marker, quality)
            if transfer:
                point['transfer'] = transfer
            if not hasattr(mission, '_dock_checkpoints'):
                mission._dock_checkpoints = {}
            mission._dock_checkpoints[stage] = point
            self._trace_event('dock_pose_checkpoint', mission_id=self.mission_id,
                              node_id=mission.context.node_id, **point)
        except Exception as exc:
            self._warn(f'停靠位姿采样失败（{stage}）: {exc}')

    def _dock_entry_observation(self, mission, pose):
        # The detector starts only after freezing the handover. Keep the
        # original pose pair and the later image's own timestamp.
        try:
            handover = mission._dock_checkpoints['handover']
            marker = dock_pose_evidence.marker_observation(
                self.docking, mission.context, time.monotonic())
            marker['localization'] = dock_pose_evidence.recent_quality(
                getattr(self, 'localization_quality', None), self.mission_id, pose)
            handover['marker'] = marker
            self._trace_event('dock_pose_entry_marker', mission_id=self.mission_id,
                              node_id=mission.context.node_id,
                              docking_run_id=mission.docking_run_id, marker=marker)
        except Exception as exc:
            self._warn(f'停靠入口标签采样失败: {exc}')

    def _dock_check_at_stop(self, stop, confirmed):
        # A touchdown is an internal stop. Only flush once at leg end, cancel,
        # or failure, alongside the normal return timing summary.
        if stop['kind'] not in ('mission', 'dock_mission'):
            return None
        if confirmed and stop['kind'] == 'dock_mission' and stop.get('keep_mission'):
            return None
        try:
            mission = stop.get('dock_check_mission') or self.dock_mission
            check = dock_pose_evidence.dock_check(mission)
            if check:
                stop_code = stop.get('reason_code') if confirmed else 'STOP_NOT_CONFIRMED'
                check.update(stop_confirmed=confirmed, phase=stop.get('phase'),
                             stop_code=stop_code or None)
                self._trace_event('dock_pose_check', **check)
            return check
        except Exception as exc:
            self._warn(f'停靠位姿对比失败: {exc}')
            return None

    def _begin_dock_handover(self, station, stop_confirmed=True):
        """Coarse stop proven: capture the handover and start the dock phase."""

        snapshot = self.dock_snapshot
        if self.mission_kind != 'NAV_DOCK' or snapshot is None:
            self._fail_dock_mission(
                'DOCK_CONFIG_INVALID', 'NAV_DOCK 缺少冻结的码头快照',
                phase='DOCK_GATE_ALIGN')
            return
        if getattr(self, 'docking', None) is None:
            self._fail_dock_mission(
                'DOCK_CONFIG_INVALID', '精停运行时未装配，任务不能精停',
                phase='DOCK_GATE_ALIGN')
            return
        # A site with the V2 profile has an explicit spin-clearance list; the
        # handover alignment may only rotate at a node on it (plan 70 §6.1).
        spin_ids = (self.arrival_config or {}).get('spin_node_ids')
        if spin_ids is not None and snapshot.get('node_id') not in spin_ids:
            self._fail_dock_mission(
                'DOCK_CONFIG_INVALID',
                f'码头 {snapshot.get("node_id")} 未列入原地转动净空清单，'
                '不能在交接点对齐朝向', phase='DOCK_GATE_ALIGN')
            return
        health, pose = self._localization_step()
        self._dock_pose = pose
        odom = self._dock_odom_pose()
        if (not stop_confirmed or not health.healthy or pose is None
                or not odom.get('valid')):
            self._fail_dock_mission(
                'RETURN_POSE_INVALID',
                '码头交接位姿不可用（定位或配对里程计缺失），未进入精停',
                phase='DOCK_GATE_ALIGN')
            return
        # The *actual* handover must be near the taught dock point; otherwise
        # the recorded return target is not trustworthy.  Refuse before the
        # docking motion instead of discovering it after docking.
        try:
            handover_error = math.hypot(
                pose.x - float(snapshot.get('node_x')),
                pose.y - float(snapshot.get('node_y')))
        except (TypeError, ValueError):
            handover_error = float('inf')
        if not math.isfinite(handover_error) \
                or handover_error > HANDOVER_TOLERANCE_M:
            self._fail_dock_mission(
                'RETURN_POSE_INVALID',
                f'交接位偏离示教码头 {handover_error:.3f} m（上限 '
                f'{HANDOVER_TOLERANCE_M:.2f} m），未进入精停',
                phase='DOCK_GATE_ALIGN')
            return
        try:
            mission = DockMission(snapshot, mission_id=self.mission_id)
            mission.begin_align(
                (pose.x, pose.y, pose.yaw),
                (odom['x'], odom['y'], odom['yaw']), time.monotonic())
        except (DockMissionError, TypeError, ValueError) as error:
            self._fail_dock_mission(
                'DOCK_CONFIG_INVALID', f'码头快照无法执行: {error}',
                phase='DOCK_GATE_ALIGN')
            return
        # Plan 70 §7.4 / plan 72 F2: the return must be provably executable
        # *before* the vehicle drives into the workbench.  Plan 79 changes the
        # admission for the experiment mode only: the corridor is cleared by the
        # field procedure, so a rear sweep is not a precondition -- but the
        # absence of rear observation is recorded as a fact, never as "clear".
        if mission.context.experimental_return:
            self._trace_event(
                'dock_visual_precheck', mission_id=self.mission_id,
                node_id=snapshot.get('node_id'),
                return_policy=dict(snapshot.get('return') or {}),
                rear_observation_available=False,
                rear_policy='lab_clear_corridor',
                rotation_policy=((snapshot.get('return') or {}).get(
                    'rotation_policy')),
                latching='front_camera_aruco_reverse')
            policy = dict(snapshot.get('return') or {})
            if policy.get('scene') != 'lab_clear_corridor':
                self._fail_dock_mission(
                    'DOCK_CONFIG_INVALID',
                    '视觉退出实验场景必须由现场保证退出通道空闲',
                    phase='DOCK_GATE_ALIGN')
                return
            if not self._odom_fresh(time.monotonic()):
                self._fail_dock_mission(
                    'RETURN_POSE_INVALID', '里程计数据过期，视觉退出不可执行',
                    phase='DOCK_GATE_ALIGN')
                return
            rear_status = self._rear_status()
            self._trace_event(
                'dock_visual_precheck_rear_fact',
                mission_id=self.mission_id,
                rear_ok=bool(rear_status.get('ok')),
                rear_measured=rear_status.get('measured'),
                rear_usable=rear_status.get('usable'),
                rear_covered=rear_status.get('covered'),
                note='记录事实，不作为本模式阻断条件')
        else:
            rear_ok, rear_code, rear_message, rear_evidence = \
                self._dock_return_precheck(mission.context)
            self._trace_event(
                'dock_return_precheck', mission_id=self.mission_id,
                node_id=snapshot.get('node_id'), ok=bool(rear_ok),
                code=rear_code or None, message=rear_message or None,
                **rear_evidence)
            if not rear_ok:
                self._fail_dock_mission(
                    rear_code or 'RETURN_OBSERVATION_INVALID', rear_message,
                    phase='DOCK_GATE_ALIGN')
                return
        self.dock_mission = mission
        try:
            # The marker wait already evaluates with the frozen task params and
            # task (not debug-page) detector ownership.
            self.docking.set_mission_context(self._dock_runtime_context(mission))
        except (ValueError, TypeError) as error:
            self._fail_dock_mission(
                'DOCK_CONFIG_INVALID', f'冻结的精停参数无效: {error}',
                phase='DOCK_GATE_ALIGN')
            return
        self.state = 'DOCK_ALIGN'
        self.target_station = mission.context.node_id
        self._dock_trace_at = 0.0
        self._dock_prepare_at = 0.0
        self._write_mission_phase('DOCK_GATE_ALIGN', '到达码头，对齐交接朝向')
        self._trace_event(
            'dock_context', mission_id=self.mission_id,
            node_id=mission.context.node_id,
            profile_id=mission.context.profile_id,
            profile_revision=mission.context.profile_revision,
            profile_source_revision=mission.context.profile_source_revision,
            profile_source_hash=mission.context.profile_source_hash,
            snapshot_hash=mission.context.snapshot_hash,
            odom_source=odom['source'],
            handover_yaw_deg=round(
                math.degrees(mission.context.handover_yaw), 3),
            handover_map=[round(pose.x, 4), round(pose.y, 4),
                          round(pose.yaw, 4)],
            handover_odom=[round(odom['x'], 4), round(odom['y'], 4),
                           round(odom['yaw'], 4)],
            wait_timeout_s=mission.context.wait_timeout_s,
            return_policy=dict(mission.context.return_policy))
        self._info(
            f'到达码头 {mission.context.node_id}：对齐交接朝向 '
            f'{math.degrees(mission.context.handover_yaw):.1f}° 后等待目标标签')

    def _prepare_mission_detector(self, force=False):
        """Throttled detector preparation for this dock mission.

        Start only after the navigation and alignment stop proofs, using the
        frozen task parameters. No detector warm-up competes with navigation.
        """

        mission = self.dock_mission
        if (getattr(self, 'docking', None) is None or mission is None
                or mission.phase != 'WAIT_MARKER'):
            return False
        now = time.monotonic()
        if not force and now - self._dock_prepare_at < 1.0:
            return self._dock_detector_state == 'READY'
        self._dock_prepare_at = now
        try:
            ready, reason = self.docking.prepare_for_mission()
        except Exception as error:  # noqa: BLE001 - preparation is best effort
            self._warn(f'标签识别准备失败: {error}')
            self._dock_detector_state = 'DETECTOR_START_FAILED'
            return False
        self._dock_detector_state = reason
        if ready:
            return True
        if reason == 'DETECTOR_STARTING':
            self._info('按码头冻结参数启动标签识别…')
        elif reason == 'DETECTOR_PARAMS':
            self._info('等待标签识别参数…')
        elif reason == 'CAMERA_NOT_READY':
            self._warn('相机内参未就绪：请先启动相机，任务会在等待窗口内继续尝试')
        elif reason == 'DETECTOR_MISMATCH':
            self._warn('运行中的标签识别参数与码头冻结参数不一致，请停止后重试')
        elif reason.startswith('DETECTOR_START_FAILED'):
            self._warn(reason)
        return False

    def _dock_step(self):
        """One control tick of the running dock mission (dock/return states)."""

        mission = self.dock_mission
        if mission is None:
            return
        health, pose = self._localization_step()
        self._dock_pose = pose
        if not health.healthy or pose is None:
            self._publish_zero()
            self._fail_dock_mission(
                'RETURN_POSE_INVALID',
                f'任务定位失效: {health.detail}', phase=mission.phase)
            return
        phase = mission.phase
        if phase == 'DOCK_GATE_ALIGN':
            self._dock_align_step(mission, pose)
        elif phase == 'WAIT_MARKER':
            self._dock_wait_step(mission, pose)
        elif phase == 'DOCKING':
            self._dock_docking_step(mission, pose)
        elif phase == 'RETURN_REVERSE':
            self._dock_return_step(mission, pose)
        elif phase == 'VISUAL_RETREAT':
            self._dock_retreat_step(mission, pose)
        elif phase == 'RETURN_TURN':
            self._dock_turn_step(mission, pose)
        else:
            self._publish_zero()
            self._fail_dock_mission(
                'DOCK_INTERNAL_ERROR', f'未知码头阶段: {phase}',
                phase=phase)

    def _dock_align_step(self, mission, pose):
        now = time.monotonic()
        blocked, reason = self._route_scan_blocked()
        if blocked:
            # Plan 81 P2 (same failure mode as the turn): the alignment bound is
            # checked inside align_step, which a blocked branch never reaches, so
            # the wait itself has to carry the deadline.
            self._publish_zero()
            result = mission.align_wait(now, reason)
            if result.get('code'):
                self._fail_dock_mission(
                    result['code'], result.get('message') or result['code'],
                    phase='DOCK_GATE_ALIGN')
                return
            mission.message = f'等待转动净空: {reason}'
            return
        odom_yaw = None
        if mission.align_trim_error is not None:
            odom = self._dock_odom_pose()
            distance = math.hypot(pose.x - mission.context.node_x,
                                  pose.y - mission.context.node_y)
            if (not odom.get('valid') or not math.isfinite(distance)
                    or distance > HANDOVER_TOLERANCE_M):
                self._publish_zero()
                self._fail_dock_mission(
                    'RETURN_POSE_INVALID', '交接微调中配对位姿失效或超出交接区域',
                    phase='DOCK_GATE_ALIGN')
                return
            odom_yaw = odom['yaw']
        w, done, code = mission.align_step(
            now, pose.yaw, max_rate=DOCK_ALIGN_MAX_RATE,
            odom_yaw=odom_yaw, wheel_wz=self._odom_wz)
        if code:
            self._publish_zero()
            self._fail_dock_mission(
                code, f'交接朝向对齐失败: {code}', phase='DOCK_GATE_ALIGN')
            return
        if done:
            self._publish_zero()
            self.begin_stop(
                'dock_mission', self.mission_id, 'RUNNING',
                '交接对齐已停车，复核交接朝向', phase='DOCK_GATE_ALIGN',
                keep_mission=True, callback=self._begin_wait_marker)
            return
        twist = Twist()
        twist.linear.x = 0.0
        twist.angular.z = w
        self.publish_motion(twist)
        if now - self._dock_trace_at >= DOCK_PHASE_TRACE_SECONDS:
            self._dock_trace_at = now
            self._trace_event(
                'dock_align', mission_id=self.mission_id,
                yaw_deg=round(math.degrees(pose.yaw), 3),
                target_deg=round(
                    math.degrees(mission.context.handover_yaw), 3),
                w=round(w, 4))

    def _begin_wait_marker(self):
        """Post-align stop proven: freeze the real handover, then wait.

        Plan 72 F3: the pose captured by ``begin_align`` is the pre-rotation
        arrival.  The taught ``handover_yaw`` was reached by rotating in place,
        so the return reference must be re-frozen here, from the same-time
        map/odom pair that exists now.  Without this the straight-reverse heading
        and the final yaw check describe a heading the vehicle no longer has.
        """

        mission = self.dock_mission
        if mission is None:
            return
        now = time.monotonic()
        health, pose = self._localization_step()
        self._dock_pose = pose
        odom = self._dock_odom_pose()
        if (not health.healthy or pose is None or not odom.get('valid')
                or not self._odom_fresh(now)):
            self._dock_pose_checkpoint(mission, 'handover', pose, odom, health)
            self._fail_dock_mission(
                'RETURN_POSE_INVALID',
                '交接朝向对齐后位姿不可用（定位或配对里程计缺失），'
                '缺少可靠返航基准，未进入等标签阶段',
                phase='DOCK_GATE_ALIGN')
            return
        map_pose = pose.x, pose.y, pose.yaw
        odom_pose = odom['x'], odom['y'], odom['yaw']
        if mission.context.forward_strategy == LINE_STRATEGY:
            check = mission.check_stopped_alignment(map_pose, odom_pose, now)
            self._trace_event(
                'dock_align_recheck', mission_id=self.mission_id,
                node_id=mission.context.node_id, **check)
            if check['action'] == 'trim':
                self.state = 'DOCK_ALIGN'
                self.target_station = mission.context.node_id
                self._write_mission_phase('DOCK_GATE_ALIGN', '交接停稳复核，单次原地微调')
                return
        self._dock_pose_checkpoint(mission, 'handover', pose, odom, health)
        if mission.failure:
            self._fail_dock_mission(mission.failure['code'], mission.message,
                                    phase='DOCK_GATE_ALIGN')
            return
        ok, code, message = mission.refreeze_handover(map_pose, odom_pose, now)
        if not ok:
            self._fail_dock_mission(code, message, phase='DOCK_GATE_ALIGN')
            return
        self._trace_event(
            'dock_handover_frozen', mission_id=self.mission_id,
            node_id=mission.context.node_id,
            source=mission.handover_source,
            odom_source=odom['source'],
            taught_yaw_deg=round(math.degrees(mission.context.handover_yaw), 3),
            handover_map=[round(pose.x, 4), round(pose.y, 4),
                          round(pose.yaw, 4)],
            handover_odom=[round(odom['x'], 4), round(odom['y'], 4),
                           round(odom['yaw'], 4)],
            odom_stamp_delta_s=odom.get('stamp_delta_s'))
        mission.begin_wait(now)
        self.state = 'DOCK_WAIT'
        # Plan 79: the retreat reference is collected from fresh, distinct
        # frames observed *here*, after the alignment stop proved the handover.
        self._dock_ref_stamps = []
        self._write_mission_phase('WAIT_MARKER', '交接位停稳，启动识别并等待目标标签')
        self._prepare_mission_detector(force=True)
        self._info(
            f'交接位停稳（实际朝向 {math.degrees(pose.yaw):.1f}°），'
            f'等待目标标签（窗口 {mission.context.wait_timeout_s:.1f} s）')

    def _dock_wait_step(self, mission, pose):
        now = time.monotonic()
        self._publish_zero()
        self._prepare_mission_detector()
        reference_issue = self._freeze_handover_reference(mission, pose)
        if self.docking.wrong_marker_detected():
            self._fail_dock_mission(
                'WRONG_MARKER',
                '检测到非目标标签（ID 与码头冻结参数不一致），任务未启动',
                phase='WAIT_MARKER')
            return
        blocked, reason = self._route_scan_blocked()
        if blocked:
            mission.message = f'等待净空: {reason}'
        evaluation = self.docking.evaluate()
        if (mission.context.experimental_return
                and mission.visual_reference is None):
            # Plan 79 §3/§5.1: the retreat reference is recorded *before* the
            # approach, from the same stable handover observation.  Starting the
            # docking run without it would make the return segment impossible.
            cause, detail = reference_issue
            mission.message = f'等待交接视觉参考：[{cause}] {detail}'
            previous = getattr(self, '_dock_reference_wait_cause', None)
            if previous != cause or now - getattr(
                    self, '_dock_reference_wait_at', 0.) >= 1.0:
                self._dock_reference_wait_cause = cause
                self._dock_reference_wait_at = now
                self._trace_event(
                    'dock_visual_reference_wait', mission_id=self.mission_id,
                    code=cause, message=detail,
                    detector_state=self._dock_detector_state,
                    entry_blockers=evaluation.get('blockers') or [])
            if mission.wait_expired(now):
                self._fail_dock_mission(
                    'RETREAT_REFERENCE_MISSING',
                    f'在 {mission.context.wait_timeout_s:.1f} s 内未能冻结'
                    f'交接视觉参考：[{cause}] {detail}',
                    phase='WAIT_MARKER', root_cause=cause)
            return
        if evaluation.get('can_start'):
            context = self._dock_runtime_context(mission)
            started, evaluation = self.docking.start_for_mission(context)
            if started and self.docking.run is not None:
                mission.begin_docking(self.docking.run.run_id, now)
                self._dock_entry_observation(mission, pose)
                self.state = 'DOCKING'
                self._write_mission_phase('DOCKING', '视觉精停执行中')
                self._info(
                    f'目标标签满足入口条件，启动精停（dock run '
                    f'{self.docking.run.run_id}）')
                return
            code = 'DOCK_ENTRY_NOT_MET'
            message = '精停入口未满足，任务未启动'
            blockers = evaluation.get('blockers') or []
            if blockers:
                code = self._dock_failure_code(blockers[0].get('code'),
                                               'DOCK_ENTRY_NOT_MET')
                message = blockers[0].get('message') or message
            self._fail_dock_mission(code, message, phase='WAIT_MARKER')
            return
        if mission.wait_expired(now):
            blockers = evaluation.get('blockers') or []
            detail = ''
            if blockers:
                detail = ('：' + str(blockers[0].get('message') or
                                    blockers[0].get('code') or ''))
            self._fail_dock_mission(
                'WAIT_TIMEOUT',
                f'在 {mission.context.wait_timeout_s:.1f} s 内未看到满足入口'
                f'条件的目标标签{detail}', phase='WAIT_MARKER')

    def _freeze_handover_reference(self, mission, pose):
        """Freeze the visual retreat reference from the handover observation.

        Plan 79 §5.1: only after the alignment stop, from fresh distinct camera
        frames, with the *same-time* paired odom pose, and only while the map
        pose is still the frozen handover.  A refusal never fails the mission:
        the wait/docking continues and the reference is retried with a newer
        pair.  Once frozen it is never moved by a later frame.
        """

        if not mission.context.experimental_return \
                or mission.visual_reference is not None:
            return '', ''
        if not getattr(self, 'docking', None) or pose is None:
            return 'RETREAT_POSE_INVALID', '交接定位或精停运行时未就绪'
        # Missing camera data prevents detector launch. Report that primary
        # prerequisite instead of burying it under a missing retreat reference.
        # Plan 112 S4: the rule lives in one helper shared with the mission
        # departure check, so the two gates cannot drift apart.
        now = time.monotonic()
        camera_check = getattr(self.docking, 'camera_readiness', None)
        if camera_check is not None:
            camera_ok, camera_code, camera_detail = camera_check()
            if not camera_ok:
                return (camera_code,
                        f'{camera_detail}；请启动相机并等待内参更新')
        elif (now - self.docking.camera_time > 2.
                or not self.docking.camera.get('calibrated')):
            return ('CAMERA_NOT_READY',
                    '相机未启动、内参未就绪或已过期；请启动相机并等待内参更新')
        detector_state = getattr(self, '_dock_detector_state', '')
        if detector_state not in ('', 'READY'):
            return detector_state, '标签识别尚未就绪，请检查识别进程和冻结参数'
        sample = self.docking.observation()
        if not sample:
            return 'TARGET_NOT_SEEN', '相机就绪，但尚无目标标签的有效观测'
        config = mission.context.profile_params
        try:
            lost_timeout = float(config.get('lost_timeout', 0.30))
        except (TypeError, ValueError):
            lost_timeout = 0.30
        if float(sample.get('age', float('inf'))) > lost_timeout:
            return 'OBSERVATION_STALE', '标签观测已过期，等待新鲜目标标签'
        stamp = sample.get('stamp')
        stamps = list(getattr(self, '_dock_ref_stamps', ()) or ())
        if stamp is not None and (not stamps or stamps[-1] != stamp):
            stamps.append(stamp)
            stamps = stamps[-20:]
            self._dock_ref_stamps = stamps
        if len({item for item in stamps if item is not None}) \
                < DOCK_REFERENCE_FRAMES:
            return ('REFERENCE_FRAMES_PENDING',
                    f'交接标签有效帧不足，需至少 {DOCK_REFERENCE_FRAMES} 个不同时间戳')
        # The reference rotation must be paired to the optical observation,
        # not a different, possibly delayed map TF timestamp.
        marker_stamp = float(sample['stamp']) / 1e9
        odom = self._paired_odom_pose(marker_stamp)
        if not odom.get('valid') or not self._odom_fresh(now):
            return 'RETREAT_POSE_INVALID', '缺少新鲜且与交接标签时间配对的里程计'
        ok, code, message = mission.freeze_visual_reference(
            sample, (pose.x, pose.y, pose.yaw),
            (odom['x'], odom['y'], odom['yaw']),
            odom_stamp_delta_s=odom.get('stamp_delta_s'),
            map_stamp=self._pose_stamp, now=now)
        if not ok:
            mission.message = f'退出视觉参考尚未冻结: {message}'
            self._trace_event(
                'dock_visual_reference_refused', mission_id=self.mission_id,
                code=code, message=message)
            return code, message
        reference = mission.visual_reference
        self._trace_event(
            'dock_visual_reference_frozen', mission_id=self.mission_id,
            node_id=mission.context.node_id,
            stamp=reference.get('stamp_str'),
            distance_m=round(reference['distance'], 4),
            lateral_m=round(reference['lateral'], 4),
            yaw_deg=round(reference['yaw_deg'], 3),
            map_pose=[round(pose.x, 4), round(pose.y, 4),
                      round(pose.yaw, 4)],
            odom_pose=[round(odom['x'], 4), round(odom['y'], 4),
                       round(odom['yaw'], 4)],
            odom_stamp_delta_s=odom.get('stamp_delta_s'),
            map_stamp=self._pose_stamp)
        self._info(
            f'已冻结交接视觉参考：距离 {reference["distance"]:.3f} m，'
            f'横向 {reference["lateral"]:+.3f} m（同一标签帧与位姿配对）')
        return '', ''

    def _dock_runtime_context(self, mission):
        profile = mission.context
        calibration = {}
        if isinstance(self.dock_snapshot, dict):
            calibration = ((self.dock_snapshot.get('profile') or {})
                           .get('calibration') or {})
        return {
            'config': profile.profile_params,
            'entry_yaw_limit_deg': profile.entry_yaw_limit_deg,
            'forward_strategy': profile.forward_strategy,
            'revision': profile.profile_source_revision,
            'config_hash': profile.profile_source_hash,
            'target_z': profile.target_z,
            'calibration_valid': bool(
                isinstance(calibration, dict)
                and calibration.get('status') == 'valid'),
            'calibration': calibration,
            'mission_id': self.mission_id,
            'node_id': profile.node_id,
            'on_success': self._on_dock_run_success,
            'on_failure': self._on_dock_run_failure,
        }

    def _dock_docking_step(self, mission, pose):
        odom = self._dock_odom_pose()
        if odom.get('valid'):
            mission.note_inbound((odom['x'], odom['y'], odom['yaw']))
        if mission.context.forward_strategy == LINE_STRATEGY:
            finished = self.docking.tick(line_sample=odom)
        else:
            finished = self.docking.tick()
        if finished:
            # ``DockingRuntime._finish`` already started the shared stop; its
            # callback advances the mission to the return or fails it.
            return
        if self.docking.run is None and self.state == 'DOCKING':
            result = self.docking.result or {}
            self._fail_dock_mission(
                self._dock_failure_code(result.get('code')),
                result.get('message') or '精停运行已结束但未完成',
                phase='DOCKING',
                root_cause=result.get('reason') or result.get('code') or '')

    def _external_transfer_command(self, value):
        ident, _, action = str(value).rpartition(':')
        if not self._external_plc or not self._active_plc_handoff(ident):
            return
        feedback = self._plc_handoff['external']
        if action == 'return' and feedback['phase'] == 'SENSOR_STOPPED':
            self._finish_plc_handoff(ident)
        elif action in ('forward', 'backward') and feedback['phase'] == 'WAIT_DIRECTION':
            feedback.update(direction=action, phase='STARTING')
            self._plc_handoff['guard_wait_until'] = time.monotonic() + 2.0
            self._tick_external_transfer()

    def _tick_external_transfer(self):
        handoff = self._plc_handoff
        feedback = handoff['external']
        if feedback['phase'] not in ('STARTING', 'RUNNING'):
            return
        now = time.monotonic()
        try:
            blocked = self.conveyor_guard.blocked_reason()
            if blocked:
                # Dock stop proof (0.5 s) can precede belt dwell (0.8 s).
                # Only wait for dwell before energising, never during transfer.
                if (feedback['phase'] == 'STARTING'
                        and blocked == 'waiting for stationary dwell'
                        and now < handoff['guard_wait_until']):
                    return
                raise RuntimeError(blocked)
            # Only the destination sensor participates in this single-direction transfer.
            from simple_follower_ros2.io_control_tui import FRONT_SENSOR, REAR_SENSOR
            forward = feedback['direction'] == 'forward'
            sensor = FRONT_SENSOR if forward else REAR_SENSOR
            value, error = self._plc_read(sensor)
            if value not in ('0', '1'):
                raise RuntimeError(f'DI{sensor.channel} 读取失败：{error}')
            if value == '1':
                self.conveyor_outputs.conveyor_stop()
                if any(self.conveyor_outputs.states.get(ch) is not False for ch in (6, 7)):
                    raise RuntimeError('车载传送带停止输出未确认')
                self.conveyor_work_permit.revoke('目标红外已触发')
                feedback.update(phase='SENSOR_STOPPED', sensor_hit=True)
                self._write_mission_phase('PLC_SENSOR_STOPPED', f'DI{sensor.channel}=1，传送带已停止')
                handoff['deadline'] = now + 380.0
            elif feedback['phase'] == 'STARTING':
                if not self.conveyor_work_permit.grant_manual(self.mission_id, 35.0):
                    raise RuntimeError('车载带作业许可未就绪')
                if forward:
                    self.conveyor_outputs.conveyor_forward()
                else:
                    self.conveyor_outputs.conveyor_backward()
                handoff['deadline'] = now + 35.0
                feedback['phase'] = 'RUNNING'
        except (OSError, ValueError, RuntimeError) as error:
            self._fail_dock_mission('CONVEYOR_TASK_FAILED', str(error),
                                    phase='PLC_HANDOFF', root_cause=str(error))

    def _active_plc_handoff(self, mission_id):
        return bool(self._plc_handoff and self.state == 'CONVEYOR_TASK'
                    and mission_id and mission_id == self.mission_id)

    def _plc_handoff_belt(self, value, operation_id):
        try:
            request = json.loads(value)
            mission_id = request['mission_id']
            pulse = request['pulse']
            if not isinstance(mission_id, str) or not mission_id:
                raise ValueError('PLC 交接任务编号无效')
        except (KeyError, TypeError, ValueError) as error:
            self.conveyor_operations.note(operation_id, 'backward', 'rejected', str(error))
            return
        if self._plc_sensor_cycle:
            if (self._active_plc_handoff(mission_id) and self._plc_sequence is not None
                    and self._plc_sequence.phase == 'WAITING_STATION_RUNNING'
                    and not self._plc_handoff['operation']):
                self._plc_handoff['operation'] = operation_id
            return
        self._manual_conveyor(pulse, operation_id, handoff_id=mission_id)

    def _open_plc_sensors(self, external=False):
        from pathlib import Path
        from simple_follower_ros2.io_control_tui import FRONT_SENSOR, REAR_SENSOR, open_input_reader
        from simple_follower_ros2.plc_conveyor_sequence import PlcConveyorSequence

        reader = open_input_reader(Path('/sys/class/gpio'), (FRONT_SENSOR, REAR_SENSOR))
        self._plc_read = reader.__enter__()
        self._plc_sensor_reader = reader
        if not external:
            self._plc_sequence = PlcConveyorSequence(self.conveyor_outputs)

    def _read_plc_sensors(self):
        from simple_follower_ros2.io_control_tui import FRONT_SENSOR, REAR_SENSOR

        levels = []
        for channel in (FRONT_SENSOR, REAR_SENSOR):
            value, error = self._plc_read(channel)
            if value not in ('0', '1'):
                raise RuntimeError(f'DI{channel.channel} 读取失败：{error}')
            levels.append(int(value))
        return levels

    def _close_plc_sensors(self):
        reader = self._plc_sensor_reader
        self._plc_sensor_reader = self._plc_sequence = self._plc_read = None
        self._plc_sensor_cycle = False
        self._plc_sensor_ready = False
        if reader is not None:
            reader.__exit__(None, None, None)

    def _tick_plc_sequence(self):
        sequence, handoff = self._plc_sequence, self._plc_handoff
        if sequence is None or sequence.phase == 'UNLOADED':
            return
        second = bool(handoff and handoff['second'])
        now = time.monotonic()
        phase = sequence.phase
        try:
            front, rear = self._read_plc_sensors()
            self._plc_sensor_ready = phase == 'WAITING_STATION_RUNNING' and rear == 0
            if phase == 'LOADED' and not rear:
                raise RuntimeError('带载期间 DI6 信号丢失')
            if not handoff or (phase == 'WAITING_STATION_RUNNING' and not handoff['operation']):
                return
            blocked = self.conveyor_guard.blocked_reason()
            if blocked:
                raise RuntimeError(f'传送带安全互锁未通过：{blocked}')
            if phase == 'WAITING_STATION_RUNNING' or (phase == 'LOADED' and second):
                if not self.conveyor_work_permit.grant_manual(self.mission_id, 35.):
                    raise RuntimeError('车载带作业许可未就绪')
            new_phase = sequence.tick(now, front, rear, permitted=True,
                                      station_running=bool(handoff['operation']),
                                      second_station_parked=second,
                                      second_pick_acked=handoff.get('pick_acked', False))
            if second:
                handoff['pick_ready'] = (new_phase == 'WAITING_SECOND_STATION_WORK'
                                         and front == 1 and now - handoff['parked_at'] >= 1.0)
        except (OSError, RuntimeError, ValueError) as error:
            self._fail_dock_mission('CONVEYOR_TASK_FAILED', f'PLC 传送带流程停止：{error}',
                                    phase='PLC_UNLOAD' if second else 'PLC_HANDOFF',
                                    root_cause=str(error))
            return
        if new_phase != phase:
            self._trace_event('plc_sensor_phase', mission_id=self.mission_id,
                              phase=new_phase, di5=front, di6=rear, station=2 if second else 1)
            if new_phase in ('LOADED', 'WAITING_SECOND_STATION_WORK'):
                self.conveyor_work_permit.revoke('PLC 传送带已停')
            if new_phase == 'UNLOADED':
                self._finish_plc_handoff(self.mission_id)

    def _manual_conveyor(self, payload, operation_id='', handoff_id=None):
        """Run one bounded manual pulse, or file the refusal by operation id.

        The bus value is already validated, but the control thread re-validates
        because it is the last place that can still refuse: a malformed value
        must produce a recorded rejection, never a raw output write.  The HTTP
        layer only learned that the command was *queued*; every real verdict
        goes into ``conveyor_operations`` under the same operation id.
        """

        action = 'manual'
        try:
            action, seconds = parse_manual_payload(payload)
        except ValueError as error:
            self.conveyor_operations.note(
                operation_id, action, 'rejected', str(error))
            self._warn(f'传送带手动命令被拒绝：{error}')
            return False
        if self.conveyor_outputs is None:
            message = (self.conveyor_unavailable_reason
                       or '传送带 GPIO 不可用或正被另一个 IO 控制器占用')
            self.conveyor_operations.note(
                operation_id, action, 'rejected', message)
            self._warn(message)
            return False
        linked = self._active_plc_handoff(handoff_id)
        if (self.estop_active
                or (handoff_id is not None and (
                    not linked or action != 'backward' or self._plc_handoff['operation']))
                or (handoff_id is None and self.state not in ('IDLE', 'DOCKED'))
                or (self.conveyor_runner and self.conveyor_runner.active)):
            message = '车辆忙碌或急停锁定，拒绝手动传送带动作'
            self.conveyor_operations.note(
                operation_id, action, 'rejected', message)
            self._warn(message)
            return False
        blocked = self.conveyor_guard.blocked_reason()
        if blocked:
            message = f'传送带互锁未通过：{blocked}'
            self.conveyor_operations.note(
                operation_id, action, 'rejected', message)
            self._warn(message)
            return False
        if not self._stop_manual_conveyor('切换方向'):
            message = '传送带旧输出关闭失败，拒绝启动'
            self.conveyor_operations.note(operation_id, action, 'failed', message)
            self._warn(message)
            return False
        # A monotonic sequence, not ``monotonic_ns``: the simulated clock used
        # by the offline harness only implements the documented time surface.
        self._conveyor_manual_seq += 1
        permit_id = f'manual-{self._conveyor_manual_seq}'
        if not self.conveyor_work_permit.grant_manual(permit_id, seconds):
            message = '无法获得短时手动传送带许可'
            self.conveyor_operations.note(
                operation_id, action, 'rejected', message)
            self._warn(message)
            return False
        try:
            if action == 'forward':
                self.conveyor_outputs.conveyor_forward()
            else:
                self.conveyor_outputs.conveyor_backward()
        except Exception as error:
            self._stop_manual_conveyor('启动失败', failed=True)
            message = f'传送带手动动作失败：{error}'
            self.conveyor_operations.note(
                operation_id, action, 'failed', message)
            self._warn(message)
            return False
        self._conveyor_manual_deadline = time.monotonic() + seconds
        self._conveyor_manual_operation = operation_id or None
        if linked:
            self._plc_handoff['operation'] = operation_id
        direction = '正转' if action == 'forward' else '反转'
        self.conveyor_operations.note(
            operation_id, action, 'running',
            f'{direction}运行中，最多 {seconds:g} 秒', seconds=seconds)
        self._info(f'传送带手动动作已启动（{direction} {seconds:g} 秒）')
        return True

    def _stop_manual_conveyor(self, reason='', failed=False):
        """Stop the manual pulse and file its outcome under the operation id."""

        operation_id = self._conveyor_manual_operation
        self._conveyor_manual_operation = None
        self._conveyor_manual_deadline = None
        error = None
        try:
            if self.conveyor_outputs is not None:
                self.conveyor_outputs.conveyor_stop()
        except Exception as exc:
            error = exc
            self._error(f'传送带停止输出失败：{error}')
        finally:
            self.conveyor_work_permit.revoke(reason or '手动动作结束')
        if operation_id:
            if failed or error is not None:
                message = (f'停止输出失败：{error}' if error is not None
                           else (reason or '手动动作失败'))
                self.conveyor_operations.note(
                    operation_id, 'manual', 'failed', message)
            else:
                self.conveyor_operations.note(
                    operation_id, 'manual', 'done', reason or '手动动作结束')
        return error is None

    def _stop_conveyor_command(self, operation_id='',
                               reason='操作员停止传送带'):
        """High-priority stop: preempt the belt and forbid the automatic return.

        A stop pressed while the automatic conveyor flow owns the mission must
        abort that flow *and* the mission: merely dropping the outputs would let
        the next tick resume the step list, and finishing the steps would start
        the reverse return the operator just interrupted.
        """

        runner = self.conveyor_runner
        mission = self.dock_mission
        flow_active = bool(runner is not None and runner.active)
        flow_pending = bool(
            mission is not None
            and mission.phase in ('DOCK_STOP_CONFIRM', 'CONVEYOR_TASK'))
        if flow_active or flow_pending:
            self._conveyor_return_context = None
            self._conveyor_guard_wait_until = None
            if flow_active:
                runner.cancel(reason)
            self._fail_dock_mission(
                'CONVEYOR_TASK_FAILED',
                f'{reason}，已终止传送带流程并禁止自动倒车',
                phase='CONVEYOR_TASK', root_cause='OPERATOR_STOP')
            self.conveyor_operations.note(
                operation_id, 'stop', 'done',
                '已终止传送带流程并禁止自动倒车')
            return
        was_running = self._conveyor_manual_deadline is not None
        self._stop_manual_conveyor(reason)
        message = ('已停止手动动作' if was_running
                   else '当前没有运行中的传送带动作，输出保持关闭')
        self.conveyor_operations.note(operation_id, 'stop', 'done', message)
        self._info(message)

    def _tick_conveyor(self):
        if self._active_plc_handoff(self.mission_id) and (
                self._plc_handoff['deadline'] is not None
                and time.monotonic() >= self._plc_handoff['deadline']):
            self._stop_conveyor_command(reason='等待 PLC 交接超时')
            return
        if self._external_plc and self._active_plc_handoff(self.mission_id):
            self._tick_external_transfer()
        if self._plc_sequence is not None:
            self._tick_plc_sequence()
        if self._conveyor_manual_deadline is not None:
            blocked = self.conveyor_guard.blocked_reason()
            if blocked:
                self._stop_manual_conveyor(
                    f'安全互锁失效：{blocked}', failed=True)
                self._warn(f'传送带手动动作已因互锁停止：{blocked}')
            elif time.monotonic() >= self._conveyor_manual_deadline:
                if (self._stop_manual_conveyor('手动动作到时')
                        and self._active_plc_handoff(self.mission_id)):
                    self._plc_handoff['deadline'] = None
        runner = self.conveyor_runner
        if runner is None or not runner.active:
            return
        blocked = self.conveyor_guard.blocked_reason()
        if blocked:
            if (self._conveyor_guard_wait_until is not None
                    and time.monotonic() < self._conveyor_guard_wait_until):
                return
            context = self._conveyor_return_context
            self._conveyor_guard_wait_until = None
            runner.cancel(f'传送带安全互锁未就绪：{blocked}')
            if context:
                self._conveyor_return_context = None
                self._fail_dock_mission(
                    'CONVEYOR_TASK_FAILED',
                    f'传送带安全互锁未就绪，已停止且禁止倒车：{blocked}',
                    phase='CONVEYOR_TASK', root_cause=blocked)
            return
        self._conveyor_guard_wait_until = None
        result = runner.tick()
        if result == 'failed':
            context = self._conveyor_return_context
            self._conveyor_return_context = None
            if context:
                self._fail_dock_mission(
                    'CONVEYOR_TASK_FAILED',
                    f'传送带任务失败，已停止且禁止倒车：{runner.error}',
                    phase='CONVEYOR_TASK', root_cause=runner.error)
            return
        if result == 'done':
            context = self._conveyor_return_context
            self._conveyor_return_context = None
            if context:
                mission = context[0]
                if mission.context.forward_strategy == LINE_STRATEGY:
                    health, pose = self._localization_step()
                    odom = self._dock_odom_pose()
                    self._dock_pose_checkpoint(
                        mission, 'before_reverse', pose, odom, health, transfer='conveyor')
                    if not health.healthy or pose is None or not odom['valid']:
                        self._fail_dock_mission(
                            'RETURN_POSE_INVALID', '传送带任务完成后返航起点位姿不可用',
                            phase='CONVEYOR_TASK')
                        return
                    context = (mission, pose, odom)
                else:
                    # Legacy strategy forwards the old touchdown sample.
                    self._dock_pose_checkpoint(
                        mission, 'before_reverse', None, {}, transfer='conveyor',
                        reason='no_new_pose_after_transfer')
                self._resume_dock_after_conveyor(*context)

    def _resume_dock_after_conveyor(self, mission, pose, odom):
        if mission.context.experimental_return:
            self._start_visual_retreat(mission, pose, odom)
            return
        ok, code, message = mission.begin_return(
            time.monotonic(), (pose.x, pose.y, pose.yaw),
            (odom['x'], odom['y'], odom['yaw']))
        if not ok:
            self._fail_dock_mission(code, message, phase='CONVEYOR_TASK')
            return
        self.state = 'RETURN'
        self._write_mission_phase('RETURN_REVERSE', '传送带任务完成，开始仅倒车返航')
        self._dock_trace_at = 0.0
        length = mission.return_path.length if mission.return_path else 0.0
        self._trace_event(
            'dock_return_begin', mission_id=self.mission_id,
            docking_run_id=mission.docking_run_id,
            return_run_id=mission.return_run_id,
            path_length_m=round(length, 4), mode=mission.return_mode,
            odom_source=odom['source'], odom_stamp_delta_s=odom.get('stamp_delta_s'),
            final_map=[round(pose.x, 4), round(pose.y, 4),
                       round(pose.yaw, 4)],
            final_odom=[round(odom['x'], 4), round(odom['y'], 4),
                        round(odom['yaw'], 4)])
        self._info('传送带任务完成，开始仅倒车返航')

    def _finish_plc_handoff(self, mission_id):
        if not self._active_plc_handoff(mission_id):
            return
        operation = self._plc_handoff['operation']
        completed = any(
            item['operation_id'] == operation and item['state'] == 'done'
            and item['message'] == '手动动作到时'
            for item in self.conveyor_operations.snapshot())
        if self._external_plc:
            completed = self._plc_handoff['external']['phase'] == 'SENSOR_STOPPED'
        if self._plc_sensor_cycle:
            expected = 'UNLOADED' if self._plc_handoff['second'] else 'LOADED'
            completed = self._plc_sequence is not None and self._plc_sequence.phase == expected
        outputs = self.conveyor_outputs.states if self.conveyor_outputs else {}
        if (not completed or self.conveyor_guard.blocked_reason()
                or self._conveyor_manual_deadline is not None
                or any(outputs.get(channel) is not False for channel in (6, 7))):
            self._stop_conveyor_command(reason='PLC 交接结束时未确认车载传送带停止')
            return
        mission = self.dock_mission
        health, pose = self._localization_step()
        odom = self._dock_odom_pose()
        self._dock_pose_checkpoint(mission, 'before_reverse', pose, odom, health,
                                   transfer='plc')
        if mission is None or not health.healthy or pose is None or not odom.get('valid'):
            self._fail_dock_mission('RETURN_POSE_INVALID', 'PLC 交接后返航起点位姿不可用',
                                    phase='PLC_HANDOFF')
            return
        ok, code, message, evidence = self._dock_return_precheck(mission.context)
        self._trace_event('plc_return_precheck', mission_id=mission_id, ok=ok, **evidence)
        if not ok:
            self._fail_dock_mission(code, message, phase='PLC_HANDOFF')
            return
        self._plc_handoff = None
        self._conveyor_return_context = None
        self._resume_dock_after_conveyor(mission, pose, odom)

    def _on_dock_run_success(self, result):
        """Called after the touchdown stop is confirmed (runtime callback)."""

        mission = self.dock_mission
        if mission is None:
            return
        if (str(result.get('run_id')) != mission.docking_run_id
                or not result.get('stop_confirmed')):
            self._fail_dock_mission(
                'DOCK_INTERNAL_ERROR', '精停结果与本次运行不匹配',
                phase='DOCK_STOP_CONFIRM')
            return
        health, pose = self._localization_step()
        self._dock_pose = pose
        odom = self._dock_odom_pose()
        self._dock_pose_checkpoint(mission, 'docked', pose, odom, health)
        if not health.healthy or pose is None or not odom.get('valid'):
            self._fail_dock_mission(
                'RETURN_POSE_INVALID', '精停完成但返航起点位姿不可用，禁止倒车',
                phase='DOCK_STOP_CONFIRM')
            return
        mission.dock_stop_confirming()
        self._write_mission_phase('DOCK_STOP_CONFIRM', '精停达标，停车确认完成')
        if self._dock_uses_plc:
            if self.conveyor_outputs is None:
                self._fail_dock_mission('CONVEYOR_TASK_FAILED', '车载传送带不可用',
                                        phase='PLC_HANDOFF')
                return
            now = time.monotonic()
            mission._set_phase('CONVEYOR_TASK', now)
            self._conveyor_return_context = (mission, pose, odom)
            second = self._plc_sensor_cycle and self._plc_sequence is not None
            if self._external_plc or (self._plc_sensor_cycle and not second):
                try:
                    if self._external_plc:
                        self._open_plc_sensors(external=True)
                    else:
                        self._open_plc_sensors()
                except (OSError, RuntimeError) as error:
                    self._fail_dock_mission('CONVEYOR_TASK_FAILED', f'传送带输入无法初始化：{error}',
                                            phase='PLC_HANDOFF')
                    return
            self._plc_handoff = {'deadline': now + 380.0, 'operation': None, 'second': second,
                                 'parked_at': now, 'pick_ready': False, 'pick_acked': False}
            if self._external_plc:
                self._plc_handoff['external'] = {'phase': 'WAIT_DIRECTION', 'mission_id': self.mission_id,
                                                 'direction': None, 'sensor_hit': False}
            self.state = 'CONVEYOR_TASK'
            self._write_mission_phase('PLC_UNLOAD' if second else 'PLC_HANDOFF',
                                      '二站精停已停稳，开始卸料' if second else '精停已停稳，等待站台 PLC 交接')
            return
        task = self._dock_conveyor_task
        if task['steps']:
            if self.conveyor_runner is None:
                self._fail_dock_mission(
                    'CONVEYOR_TASK_FAILED', '传送带 GPIO 不可用，禁止继续倒车',
                    phase='DOCK_STOP_CONFIRM', root_cause='GPIO_UNAVAILABLE')
                return
            try:
                mission._set_phase('CONVEYOR_TASK', time.monotonic())
                self.conveyor_runner.start(task, self.mission_id or '')
            except Exception as error:
                self._fail_dock_mission(
                    'CONVEYOR_TASK_FAILED', f'传送带任务未能启动：{error}',
                    phase='CONVEYOR_TASK', root_cause=str(error))
                return
            self._conveyor_return_context = (mission, pose, odom)
            self._conveyor_guard_wait_until = time.monotonic() + 2.0
            self.state = 'CONVEYOR_TASK'
            self._write_mission_phase('CONVEYOR_TASK', '精停完成，执行已应用传送带任务')
            self._info('精停完成，传送带任务运行中；任务完成后才会倒车')
            return
        self._dock_pose_checkpoint(mission, 'before_reverse', pose, odom, health,
                                   transfer='skipped')
        self._resume_dock_after_conveyor(mission, pose, odom)

    def _on_dock_run_failure(self, result):
        mission = self.dock_mission
        if mission is None:
            return
        self._fail_dock_mission(
            self._dock_failure_code(result.get('code')),
            result.get('message') or '精停未完成',
            phase=mission.phase,
            root_cause=result.get('reason') or result.get('code') or '')

    # -- plan 79: visual reverse experiment ----------------------------
    def _start_visual_retreat(self, mission, pose, odom):
        """Docking stop proven: hand the *same* mission to the retreat segment."""

        now = time.monotonic()
        self._retreat_pending_sample = None
        ok, code, message = mission.begin_visual_retreat(
            now, (pose.x, pose.y, pose.yaw),
            (odom['x'], odom['y'], odom['yaw']))
        if not ok:
            self._fail_dock_mission(code, message, phase='DOCK_STOP_CONFIRM')
            return
        context = self._dock_runtime_context(mission)
        context['reference'] = dict(mission.visual_reference)
        context['return_policy'] = dict(mission.context.return_policy)
        started, why = self.docking.start_retreat_for_mission(context)
        if not started:
            self._fail_dock_mission(
                'RETREAT_REFERENCE_MISSING', why, phase='DOCK_STOP_CONFIRM')
            return
        self.state = 'RETREAT_VISUAL'
        self._write_mission_phase(
            'VISUAL_RETREAT', '精停完成，视觉倒退回 n2 交接区')
        self._dock_trace_at = 0.0
        reference = mission.visual_reference
        policy = dict(mission.context.return_policy)
        self._trace_event(
            'dock_retreat_begin', mission_id=self.mission_id,
            node_id=mission.context.node_id,
            docking_run_id=mission.docking_run_id,
            return_run_id=mission.return_run_id,
            mode=mission.return_mode,
            reference={
                'stamp': reference.get('stamp_str'),
                'distance_m': round(reference['distance'], 4),
                'lateral_m': round(reference['lateral'], 4),
                'yaw_deg': round(reference['yaw_deg'], 3),
            },
            retreat_config=mission.context.retreat_config(),
            return_policy=policy,
            final_map=[round(pose.x, 4), round(pose.y, 4), round(pose.yaw, 4)],
            final_odom=[round(odom['x'], 4), round(odom['y'], 4),
                        round(odom['yaw'], 4)])
        self._info(
            f'精停达标并停稳（dock run {mission.docking_run_id}）：'
            f'开始视觉倒退退出，目标为交接参考 '
            f'{reference["distance"]:.3f} m（retreat run '
            f'{mission.return_run_id}）')

    def _dock_retreat_step(self, mission, pose):
        now = time.monotonic()
        if self._web_teleop_claimed():
            self._publish_zero()
            self._fail_dock_mission(
                'RETREAT_ABORTED', '手动驾驶占用控制权，视觉退出已停止',
                phase='VISUAL_RETREAT')
            return
        healthy, guard_code, guard_message = self.docking.retreat_health()
        if not healthy:
            self._publish_zero()
            self._trace_event(
                'dock_retreat_guard', mission_id=self.mission_id,
                ok=False, guard_code=guard_code, message=guard_message)
            self._fail_dock_mission(
                'RETREAT_ABORTED',
                f'视觉退出停止：{guard_message}（{guard_code}）',
                phase='VISUAL_RETREAT')
            return
        sample = self.docking.retreat_sample()
        # Hold one fresh optical frame while its same-time odom catches up;
        # continually chasing the newest image can starve pairing forever.
        pending = getattr(self, '_retreat_pending_sample', None)
        if pending:
            age = now - pending['received']
            if 0.0 <= age <= mission.context.retreat_config()['lost_timeout']:
                sample = dict(pending, age=age)
            else:
                self._retreat_pending_sample = None
        pair_stamp = (float(sample['stamp']) / 1e9
                      if sample and sample.get('age', float('inf'))
                      <= mission.context.retreat_config()['lost_timeout']
                      else self._pose_stamp)
        odom = self._paired_odom_pose(pair_stamp)
        fresh = bool(odom.get('valid') and self._odom_fresh(now))
        if not fresh:
            reason = odom.get('reason') or 'odom_receive_stale'
            recoverable = reason in (
                'no_odom_sample_within_tolerance', 'odom_pose_stale',
                'no_odom_pose_samples', 'odom_receive_stale')
            self._publish_zero()
            if recoverable:
                if mission.retreat_pose_wait_since is None:
                    self._info('视觉退出时间配对暂不可用，零速等待恢复（最多1s）')
                if sample and sample.get('received') is not None:
                    self._retreat_pending_sample = dict(sample)
                wait = mission.retreat_pose_wait(now, reason)
                if now - self._dock_trace_at >= DOCK_PHASE_TRACE_SECONDS or wait['code']:
                    self._dock_trace_at = now
                    latest = self._odom_pose_last or {}
                    self._trace_event(
                        'dock_retreat_pose_wait', mission_id=self.mission_id,
                        requested_stamp=pair_stamp, odom_pose=odom,
                        latest_odom_stamp=latest.get('source_stamp'),
                        sample_age_s=(sample or {}).get('age'), **wait)
                if not wait['code']:
                    return
                self._fail_dock_mission(wait['code'], wait['message'],
                                        phase='VISUAL_RETREAT')
                return
        was_waiting = mission.retreat_pose_wait_since is not None
        recovered = mission.retreat_pose_ready(now) if fresh else None
        if recovered:
            self._publish_zero()
            self._fail_dock_mission(recovered['code'], recovered['message'],
                                    phase='VISUAL_RETREAT')
            return
        if fresh and was_waiting:
            self._info('里程计时间配对已恢复，继续视觉退出')
            self._trace_event('dock_retreat_pose_recovered',
                mission_id=self.mission_id,
                wait_total_s=round(mission.retreat_pose_wait_total, 4),
                wait_count=mission.retreat_pose_wait_count,
                requested_stamp=pair_stamp, odom_pose=odom)
        self._retreat_pending_sample = None
        result = mission.retreat_step(
            now, (pose.x, pose.y, pose.yaw),
            ((odom['x'], odom['y'], odom['yaw'])
             if odom.get('valid') else None),
            odom_fresh=fresh,
            sample=sample, ready=True)
        if result.get('code'):
            self._publish_zero()
            self._trace_event(
                'dock_retreat_terminal', mission_id=self.mission_id,
                return_run_id=mission.return_run_id,
                code=result['code'], error=result.get('error'),
                observation_filter=mission.retreat_run.last.get('observation_filter'),
                progress=mission.retreat_run.last.get('progress'),
                retreat_distance_m=round(mission.retreat_distance, 4),
                map_pose=[pose.x, pose.y, pose.yaw],
                odom_pose=odom)
            self._fail_dock_mission(
                result['code'], result.get('message') or result['code'],
                phase='VISUAL_RETREAT')
            return
        if result.get('done'):
            self._publish_zero()
            mission_id = self.mission_id
            self.begin_stop(
                'dock_mission', self.mission_id, 'RUNNING',
                '视觉倒退到位，停车确认',
                phase='RETREAT_STOP_CONFIRM', keep_mission=True,
                callback=lambda: self._on_retreat_stopped(
                    mission, mission_id),
                # A proven stop is not a proven place: the handover position is
                # re-checked inside the hold window (plan 72 F4 / plan 79 §7.2).
                verify=lambda: self._dock_retreat_verify(mission))
            return
        v = min(0.0, float(result.get('v') or 0.0))
        w = float(result.get('w') or 0.0) if v < 0.0 else 0.0
        twist = Twist()
        twist.linear.x = v
        twist.angular.z = w
        self.publish_motion(twist)
        if now - self._dock_trace_at >= DOCK_PHASE_TRACE_SECONDS:
            self._dock_trace_at = now
            error = result.get('error') or {}
            self._trace_event(
                'dock_retreat', mission_id=self.mission_id,
                return_run_id=mission.return_run_id,
                mode=mission.return_mode,
                remaining_m=result.get('remaining'),
                distance_m=result.get('distance'),
                visual_distance_m=error.get('distance_m'),
                visual_lateral_m=error.get('lateral_m'),
                visual_yaw_deg=error.get('yaw_deg'),
                observation_filter=mission.retreat_run.last.get('observation_filter'),
                progress=mission.retreat_run.last.get('progress'),
                target_forward_m=error.get('target_forward_m'),
                target_left_m=error.get('target_left_m'),
                v=round(v, 4), w=round(w, 4),
                map_pose=[round(pose.x, 4), round(pose.y, 4),
                          round(pose.yaw, 4)])

    def _dock_retreat_verify(self, mission):
        """Post-stop proof for the visual retreat."""

        now = time.monotonic()
        health, pose = self._localization_step()
        self._dock_pose = pose
        odom = self._paired_odom_pose(self._pose_stamp)
        self._dock_pose_checkpoint(mission, 'returned', pose, odom, health)
        sample = self.docking.retreat_sample() or {}
        observation = {
            'stamp': sample.get('stamp_str'),
            'distance_m': (None if sample.get('distance') is None
                           else round(float(sample['distance']), 4)),
            'lateral_m': (None if sample.get('lateral') is None
                          else round(float(sample['lateral']), 4)),
            'yaw_deg': (None if sample.get('yaw_deg') is None
                        else round(float(sample['yaw_deg']), 3)),
            'age_s': (None if sample.get('age') is None
                      else round(float(sample['age']), 3)),
        }
        if (not health.healthy or pose is None or not odom.get('valid')
                or not self._odom_fresh(now)):
            code = 'RETREAT_POSE_INVALID'
            message = ('视觉退出停车后位姿不可用（定位或配对里程计缺失），'
                       '不能确认回到交接点')
            self._trace_event(
                'dock_retreat_verify', mission_id=self.mission_id, ok=False,
                code=code, health_code=getattr(health, 'code', None),
                odom_reason=odom.get('reason'), pose_stamp=self._pose_stamp,
                final_observation=observation)
            return False, code, message
        ok, code, message = mission.verify_retreat_pose(
            (pose.x, pose.y, pose.yaw), (odom['x'], odom['y'], odom['yaw']))
        map_error = None
        map_yaw_error = None
        if mission.handover_map is not None:
            map_error = math.hypot(
                pose.x - mission.handover_map[0],
                pose.y - mission.handover_map[1])
            map_yaw_error = math.atan2(
                math.sin(pose.yaw - mission.handover_map[2]),
                math.cos(pose.yaw - mission.handover_map[2]))
        self._trace_event(
            'dock_retreat_verify', mission_id=self.mission_id, ok=bool(ok),
            code=code or None,
            map_error_m=None if map_error is None else round(map_error, 4),
            map_yaw_error_deg=(None if map_yaw_error is None
                               else round(math.degrees(map_yaw_error), 3)),
            odom_stamp_delta_s=odom.get('stamp_delta_s'),
            retreat_distance_m=round(mission.retreat_distance, 4),
            final_observation=observation,
            turn_configured=mission.context.turn_yaw is not None)
        if not ok:
            self._warn(f'视觉退出停车后核实未通过: {message}')
            return False, code, f'视觉退出停车后核实未通过: {message}'
        return True, '', ''

    def _on_retreat_stopped(self, mission, mission_id=None):
        """Retreat stop proven: complete the task or start the configured turn."""

        if mission is None or self.dock_mission is not mission:
            return
        now = time.monotonic()
        health, pose = self._localization_step()
        self._dock_pose = pose
        odom = self._paired_odom_pose(self._pose_stamp)
        if (not health.healthy or pose is None or not odom.get('valid')
                or not self._odom_fresh(now)):
            self._fail_dock_mission(
                'RETREAT_POSE_INVALID',
                '视觉退出停稳后位姿不可用，不能继续或确认终态',
                phase='RETREAT_STOP_CONFIRM')
            return
        if mission.context.turn_yaw is not None:
            ok, code, message = mission.begin_turn(now, pose.yaw)
            if not ok:
                self._fail_dock_mission(
                    code, message, phase='RETREAT_STOP_CONFIRM')
                return
            self.state = 'RETURN_TURN'
            self._write_mission_phase('RETURN_TURN', '交接区原地转向')
            self._dock_trace_at = 0.0
            self._trace_event(
                'dock_turn_begin', mission_id=self.mission_id,
                target_yaw_deg=round(
                    math.degrees(mission.turn_target), 3),
                actual_yaw_deg=round(math.degrees(pose.yaw), 3),
                rate_rad_s=mission.context.return_policy['turn_rate_rad_s'],
                rotation_policy=mission.context.return_policy[
                    'rotation_policy'],
                rear_observation_available=False)
            self._info(
                f'视觉退出停稳：在交接区原地转向 '
                f'{math.degrees(mission.turn_target):.1f}°')
            return
        # No turn configured: the verified retreat stop is the task's success.
        mission.complete(now)
        self._complete_dock_return(mission, '视觉倒退返回码头交接点并停稳')

    def _dock_turn_step(self, mission, pose):
        now = time.monotonic()
        if self._web_teleop_claimed():
            self._publish_zero()
            self._fail_dock_mission(
                'RETURN_TURN_FAILED', '手动驾驶占用控制权，交接区转向已停止',
                phase='RETURN_TURN')
            return
        blocked, reason = self._route_scan_blocked()
        if blocked:
            # Plan 79 §7.2: real, visible near obstacles still stop the turn.
            # A rear blind sector is *not* claimed clear; it is covered by the
            # experiment's field guarantee, recorded in the policy.
            # Plan 81 P2: waiting is not an exemption from the turn's bound.  A
            # scan block (or a dead lidar) returns before turn_step, so the wait
            # itself has to carry the deadline or the task would wait forever.
            self._publish_zero()
            result = mission.turn_wait(now, reason)
            if result.get('code'):
                self._fail_dock_mission(
                    result['code'], result.get('message') or result['code'],
                    phase='RETURN_TURN')
                return
            mission.message = f'等待转动净空: {reason}'
            if now - self._dock_trace_at >= DOCK_PHASE_TRACE_SECONDS:
                self._dock_trace_at = now
                self._trace_event(
                    'dock_turn_blocked', mission_id=self.mission_id,
                    reason=reason, waiting_s=result.get('waiting_s'),
                    deadline_in_s=mission.turn_remaining_s(now),
                    rotation_policy=mission.context
                    .return_policy['rotation_policy'])
            return
        result = mission.turn_step(now, pose.yaw)
        if result.get('code'):
            self._publish_zero()
            self._fail_dock_mission(
                result['code'], result.get('message') or result['code'],
                phase='RETURN_TURN')
            return
        if result.get('done'):
            self._publish_zero()
            self._complete_dock_return(
                mission, '交接区转向完成并停稳',
                verify=lambda: self._dock_turn_verify(mission))
            return
        twist = Twist()
        twist.linear.x = 0.0
        twist.angular.z = float(result.get('w') or 0.0)
        self.publish_motion(twist)
        if now - self._dock_trace_at >= DOCK_PHASE_TRACE_SECONDS:
            self._dock_trace_at = now
            self._trace_event(
                'dock_turn', mission_id=self.mission_id,
                target_yaw_deg=result.get('target_deg'),
                error_deg=result.get('error_deg'),
                w=round(twist.angular.z, 4),
                yaw_deg=round(math.degrees(pose.yaw), 3))

    def _dock_turn_verify(self, mission):
        """Post-stop proof after the handover-area turn."""

        now = time.monotonic()
        health, pose = self._localization_step()
        self._dock_pose = pose
        odom = self._paired_odom_pose(self._pose_stamp)
        if (not health.healthy or pose is None or not odom.get('valid')
                or not self._odom_fresh(now)):
            code = 'RETURN_POSE_INVALID'
            message = '转向后位姿不可用（定位或配对里程计缺失），不能确认终态'
            self._trace_event(
                'dock_turn_verify', mission_id=self.mission_id, ok=False,
                code=code, health_code=getattr(health, 'code', None),
                odom_reason=odom.get('reason'))
            return False, code, message
        ok, code, message = mission.verify_turn_pose(
            (pose.x, pose.y, pose.yaw), (odom['x'], odom['y'], odom['yaw']))
        self._trace_event(
            'dock_turn_verify', mission_id=self.mission_id, ok=bool(ok),
            code=code or None,
            target_yaw_deg=(None if mission.turn_target is None
                            else round(math.degrees(mission.turn_target), 3)),
            actual_yaw_deg=round(math.degrees(pose.yaw), 3),
            yaw_error_deg=(None if mission.turn_target is None else round(
                math.degrees(math.atan2(
                    math.sin(pose.yaw - mission.turn_target),
                    math.cos(pose.yaw - mission.turn_target))), 3)),
            odom_stamp_delta_s=odom.get('stamp_delta_s'))
        if not ok:
            self._warn(f'交接区转向停车后核实未通过: {message}')
            return False, code, f'交接区转向停车后核实未通过: {message}'
        return True, '', ''

    def _rear_invalid_status(self, reason, **extra):
        """A refused rear verdict that still carries the freshness evidence."""

        status = {
            'ok': False, 'blocked': False,
            'code': 'RETURN_OBSERVATION_INVALID', 'reason': reason,
            'nearest': None, 'samples': 0, 'usable': 0, 'measured': 0,
            'invalid': 0, 'usable_ratio': 0.0,
            'covered': False, 'coverage_gap_deg': None,
            'coverage_gaps_deg': [], 'blind_gap_deg': None,
            'key_blind_gap_deg': None,
            'half_angle_deg': round(math.degrees(REAR_HALF_ANGLE_RAD), 3),
            'key_half_angle_deg': round(
                math.degrees(REAR_KEY_HALF_ANGLE_RAD), 3),
            'max_blind_gap_deg': round(
                math.degrees(REAR_MAX_BLIND_GAP_RAD), 3),
            'key_max_blind_gap_deg': round(
                math.degrees(REAR_KEY_MAX_BLIND_GAP_RAD), 3),
            'distance_m': REAR_STOP_DISTANCE_M,
        }
        status.update(extra)
        return status

    def _rear_status(self, distance=REAR_STOP_DISTANCE_M):
        """Rear-sweep verdict for the reverse return (plan 72 F2, plan-76 R1/R2).

        Plan-76 recheck R2: a fresh *receive* time is not a fresh *scan*.  This
        uses the same joint freshness rule as every other consumer
        (:meth:`_scan_fresh`): the receive silence and the source-stamp age must
        both be inside ``SCAN_STALE_SECONDS``, and a missing source stamp is
        unverifiable and refused instead of being treated as fresh.

        Plan-76 recheck R1: coverage is judged by :func:`rear_scan_status` from
        the angular distribution of usable beams, not from the aggregate ratio.
        The handover precheck and the running return both call this method, so
        they cannot drift apart.
        """

        now = time.monotonic()
        fresh, silence, source_age = self._scan_fresh(now)
        ages = {
            'scan_silence_s': (None if not math.isfinite(silence)
                               else round(silence, 3)),
            'scan_source_age_s': (None if source_age is None
                                  else round(source_age, 3)),
            'scan_stale_s': SCAN_STALE_SECONDS,
        }
        if self.last_scan is None:
            return self._rear_invalid_status(
                '雷达数据不可用，后方观测无效', **ages)
        if source_age is None:
            return self._rear_invalid_status(
                '雷达数据缺少源时间戳，无法确认后方观测新鲜度', **ages)
        if not fresh:
            if source_age > SCAN_STALE_SECONDS:
                reason = (f'雷达源时间已过期（{source_age:.2f} s > '
                          f'{SCAN_STALE_SECONDS:.2f} s），后方观测无效')
            else:
                reason = (f'雷达数据接收中断（{silence:.2f} s > '
                          f'{SCAN_STALE_SECONDS:.2f} s），后方观测无效')
            return self._rear_invalid_status(reason, **ages)
        scan = self.last_scan
        try:
            status = rear_scan_status(
                scan.ranges, scan.angle_min, scan.angle_increment,
                scan.range_min, scan.range_max,
                distance=distance,
                half_angle=REAR_HALF_ANGLE_RAD)
        except (AttributeError, TypeError, ValueError) as error:
            return self._rear_invalid_status(
                f'雷达数据格式无效: {error}', **ages)
        status.update(ages)
        return status

    def _rear_clear(self, distance=REAR_STOP_DISTANCE_M):
        """``(ok, code, reason)`` for the reverse sweep, with the cause kept."""

        status = self._rear_status(distance)
        if not status['ok']:
            return (False, status['code'] or 'RETURN_OBSERVATION_INVALID',
                    status['reason'] or '后方观测无效，倒车已停止')
        if status['blocked']:
            return (False, 'RETURN_BLOCKED',
                    status['reason'] or '后方有障碍物，倒车已停止')
        return True, '', ''

    @staticmethod
    def _rear_return_distance(context):
        if context and context.forward_strategy == 'line_v2':
            return REAR_STOP_DISTANCE_M + context.line_return_braking_distance
        return REAR_STOP_DISTANCE_M

    def _dock_return_precheck(self, context=None):
        """Plan 70 §7.4: prove the return before driving into the workbench.

        The rear sweep is what makes a reverse legal, so its coverage and
        validity are checked *at the handover*, not after the vehicle is already
        blocked in at the conveyor.  Odometry and pose freshness are part of the
        same admission because a return without them cannot be verified either.
        Returns ``(ok, code, message, evidence)``.
        """

        evidence = {}
        now = time.monotonic()
        if not self._odom_fresh(now):
            return (False, 'RETURN_POSE_INVALID',
                    '里程计数据过期，返航不可执行', evidence)
        status = self._rear_status(self._rear_return_distance(context))
        evidence.update({
            'rear_ok': bool(status['ok']),
            'rear_blocked': bool(status['blocked']),
            'rear_covered': status.get('covered'),
            'rear_coverage_gap_deg': status.get('coverage_gap_deg'),
            'rear_coverage_gaps_deg': status.get('coverage_gaps_deg'),
            'rear_blind_gap_deg': status.get('blind_gap_deg'),
            'rear_key_blind_gap_deg': status.get('key_blind_gap_deg'),
            'rear_key_half_angle_deg': status.get('key_half_angle_deg'),
            'rear_max_blind_gap_deg': status.get('max_blind_gap_deg'),
            'rear_samples': status.get('samples'),
            'rear_usable': status.get('usable'),
            'rear_measured': status.get('measured'),
            'rear_invalid': status.get('invalid'),
            'rear_usable_ratio': status.get('usable_ratio'),
            'rear_nearest_m': status.get('nearest'),
            'sector_deg': status.get('half_angle_deg'),
            'stop_distance_m': status.get('distance_m'),
            'scan_silence_s': status.get('scan_silence_s'),
            'scan_source_age_s': status.get('scan_source_age_s'),
        })
        if not status['ok']:
            return (False, status['code'] or 'RETURN_OBSERVATION_INVALID',
                    '返航条件预检未通过：'
                    f'{status["reason"] or "后方观测无效"}', evidence)
        if status['blocked']:
            return (False, 'RETURN_BLOCKED',
                    '返航条件预检未通过：'
                    f'{status["reason"] or "后方有障碍物"}', evidence)
        policy = {}
        snapshot = self.dock_snapshot
        if isinstance(snapshot, dict):
            policy = dict(snapshot.get('return') or {})
        evidence.update({
            'return_mode': ('line_v2' if context and context.forward_strategy == 'line_v2'
                            else policy.get('mode')),
            'return_speed_m_s': (context.line_return_speed
                                 if context and context.forward_strategy == 'line_v2'
                                 else policy.get('speed_m_s')),
            'return_max_distance_m': policy.get('max_distance_m'),
            'return_tolerance_m': policy.get('tolerance_m'),
            'return_timeout_s': policy.get('timeout_s'),
            'return_max_lateral_error_m': policy.get('max_lateral_error_m'),
        })
        return True, '', '', evidence

    def _record_return_pose(self, mission, odom, code=None, done=False, phase='RETURN_REVERSE'):
        """Retain the actual decision and worst fused-age tick for each reverse leg."""
        if odom.get('source') != 'tf:odom_combined':
            return None
        try:
            summary = getattr(mission, '_return_pose_summary', None)
            if summary is None or summary['return_run_id'] != mission.return_run_id:
                summary = {
                    'mission_id': self.mission_id, 'node_id': mission.context.node_id,
                    'return_run_id': mission.return_run_id, 'ticks': 0,
                    'max_fused_age_s': None, 'max_tick_interval_ms': None,
                    'tf_no_progress_limit_s': RETURN_TF_WAIT_SECONDS,
                    'recovery_budget_s': RETURN_RECOVERY_SECONDS,
                    'max_recoveries_per_leg': RETURN_MAX_RECOVERIES,
                }
                mission._return_pose_summary = summary
            summary['ticks'] += 1
            recovery = getattr(mission, 'return_pose_recovery', None)
            if recovery and recovery.attempts:
                elapsed = (0. if recovery.started is None
                           else time.monotonic() - recovery.started)
                summary['pose_wait_count'] = recovery.attempts
                summary['pose_recovered_count'] = recovery.recovered
                summary['pose_wait_total_s'] = round(recovery.total_s + elapsed, 4)
            interval = getattr(self, '_return_tick_interval_ms', None)
            if interval is not None:
                previous = summary['max_tick_interval_ms']
                if previous is None or interval > previous:
                    summary['max_tick_interval_ms'] = interval
            age = odom.get('age_s')
            timing = getattr(self, 'return_timing', None)
            if timing:
                timing.trigger(summary, age, interval, code)
            peak = age is not None and math.isfinite(age) and (
                summary['max_fused_age_s'] is None or age > summary['max_fused_age_s'])
            if peak or code:
                mono = time.monotonic()
                ros = self._ros_now()
                edges = {}
                for edge in self.loc_tracker.edges.values():
                    edges[edge.key()] = {
                        'source_stamp_ros': edge.stamp, 'callback_mono': edge.recv_mono,
                        'last_progress_mono': edge.last_new_mono, 'count': edge.count,
                        'callback_age_s': mono - edge.recv_mono if edge.recv_mono is not None else None,
                    }
                # A missing map stamp rejects before the wheel and TF queries.
                wheel = odom.get('wheel') or {
                    'source_stamp_ros': self.odom_stamp,
                    'source_age_s': ros - self.odom_stamp if self.odom_stamp else None,
                    'received_mono': self._odom_mono or None,
                    'receipt_age_s': mono - self._odom_mono if self._odom_mono else None,
                }
                observation = {
                    'observed_ros': ros, 'observed_mono': mono,
                    'map_requested_stamp_ros': self._pose_stamp,
                    'map_age_s': ros - self._pose_stamp if self._pose_stamp is not None else None,
                    'fused_source_stamp_ros': odom.get('source_stamp'), 'fused_age_s': age,
                    'fused_age_limit_s': odom.get('age_limit_s'),
                    'pair_delta_s': odom.get('stamp_delta_s'), 'pair_limit_s': ODOM_PAIR_TOLERANCE_S,
                    'wheel': wheel, 'wheel_age_limit_s': ODOM_STALE_SECONDS,
                    'wheel_vx_m_s': self._odom_vx if math.isfinite(self._odom_vx) else None,
                    'tf_edges': edges, 'tick_interval_ms': interval,
                }
                if peak:
                    summary['max_fused_age_s'] = age
                    summary['peak_sample'] = observation
                if code:
                    summary['failure_sample'] = observation
                    summary['failure_phase'] = phase
                    summary['rejection'] = odom.get('rejection') or odom.get('reason')
                    if code == 'RETURN_POSE_INVALID' and not summary['rejection']:
                        summary['rejection'] = 'return_pose_or_wheel_freshness_check'
            if code or done:
                summary['step_code'] = code
                self._trace_event('dock_return_pose_summary', **summary)
                return summary
        except Exception as exc:  # Diagnostics must never interrupt braking.
            self._warn(f'返航位姿取证失败: {exc}')
        return None

    def _hold_return_pose(self, mission, odom, now):
        """Only a positive, time-paired fused TF overrun can start a hold."""
        recovery = mission.return_pose_recovery
        stale = odom.get('reason') == 'fused_pose_stale'
        if not stale and recovery.started is None:
            return False
        stamp = odom.get('source_stamp')
        if stale:
            age = odom.get('age_s')
            limit = odom.get('age_limit_s')
            if (odom.get('source') != 'tf:odom_combined'
                    or not all(isinstance(v, (int, float)) and math.isfinite(v)
                               for v in (age, limit, stamp, self._pose_stamp))
                    or limit <= 0. or age <= limit or stamp <= 0.
                    or abs(stamp - self._pose_stamp) > ODOM_PAIR_TOLERANCE_S):
                return False
            if recovery.started is None:
                if recovery.attempts >= RETURN_MAX_RECOVERIES:
                    odom['rejection'] = 'fused_pose_retry_limit'
                    return False
                recovery.started = now
                recovery.attempts += 1
                recovery.last_progress_mono = now
                recovery.last_progress_stamp = 0.
            recovery.first_fresh_stamp = None
            recovery.quiet_since = None
            recovery.quiet_after_stamp = self._ros_now()
        elif not odom.get('valid'):
            return False

        elapsed = now - recovery.started
        if elapsed >= RETURN_RECOVERY_SECONDS:
            odom.update(valid=False, rejection='fused_pose_recovery_timeout')
            return False
        # One stop can span several short TF gaps. Only a newer post-zero
        # sample renews the TF deadline. The stop deadline never moves.
        if now - recovery.last_progress_mono >= RETURN_TF_WAIT_SECONDS:
            odom.update(valid=False, rejection='fused_pose_wait_timeout')
            return False
        if stale or stamp <= recovery.zero_stamp or stamp < recovery.last_progress_stamp:
            return True
        if stamp > recovery.last_progress_stamp:
            recovery.last_progress_mono = now
            recovery.last_progress_stamp = stamp
            if recovery.first_fresh_stamp is None:
                recovery.first_fresh_stamp = stamp
        if recovery.first_fresh_stamp is None:
            return True

        # Only post-zero wheel messages can prove quiet. A repeated TF or
        # multiple control ticks reading one wheel message cannot release it.
        if (self.odom_stamp <= max(recovery.zero_stamp, recovery.quiet_after_stamp)
                or self._odom_mono <= recovery.started
                or not self._odom_quiet()):
            recovery.quiet_since = None
            return True
        if recovery.quiet_since is None or self.last_motion_at > recovery.quiet_since:
            recovery.quiet_since = self._odom_mono
            recovery.quiet_stamp = self.odom_stamp
        if (self._odom_mono - recovery.quiet_since < STOP_HOLD_SECONDS
                or self.odom_stamp - recovery.quiet_stamp < STOP_HOLD_SECONDS
                or stamp <= recovery.first_fresh_stamp):
            return True
        recovery.total_s += elapsed
        recovery.recovered += 1
        recovery.started = None
        recovery.zero_stamp = 0.
        recovery.first_fresh_stamp = None
        recovery.quiet_since = None
        return False

    def _dock_return_step(self, mission, pose):
        if self._web_teleop_claimed():
            self._publish_zero()
            self._fail_dock_mission(
                'RETURN_ABORTED', '手动驾驶占用控制权，倒车返航已停止',
                phase='RETURN_REVERSE')
            return
        rear_clear, rear_code, rear_reason = self._rear_clear(
            self._rear_return_distance(mission.context))
        odom = self._dock_odom_pose()
        now = time.monotonic()
        wheel_fresh = self._odom_fresh(now)
        hold = (mission.return_mode == LINE_STRATEGY and rear_clear and wheel_fresh
                and self._hold_return_pose(mission, odom, now))
        result = mission.return_step(
            now, (pose.x, pose.y, pose.yaw),
            ((odom['x'], odom['y'], odom['yaw'])
             if odom.get('valid') else None),
            odom_fresh=bool(odom.get('valid') and wheel_fresh),
            hold_for_pose=hold,
            rear_clear=rear_clear, rear_reason=rear_reason,
            rear_code=rear_code, measured_vx=self._odom_vx)
        if result.get('code'):
            self._publish_zero()
            summary = self._record_return_pose(mission, odom, code=result['code'])
            message = result.get('message') or result['code']
            if result['code'] == 'RETURN_POSE_INVALID':
                rejection = odom.get('rejection')
                if rejection == 'fused_pose_wait_timeout':
                    message = (
                        f'连续 {RETURN_TF_WAIT_SECONDS * 1000:.0f} ms '
                        '未收到时间戳推进的新鲜融合位姿，已停止返航')
                else:
                    message = RETURN_WAIT_ERRORS.get(rejection, message)
            self._fail_dock_mission(
                result['code'], message,
                phase='RETURN_REVERSE', root_cause=(summary or {}).get('rejection') or '')
            if summary and self._stop and self._stop.get('ident') == summary['mission_id']:
                self._stop['return_pose_summary'] = summary
            return
        done = result.get('done')
        # The return law itself guarantees v <= 0 and no rotation at v == 0.
        twist = Twist()
        twist.linear.x = min(0.0, float(result.get('v') or 0.0))
        twist.angular.z = float(result.get('w') or 0.0)
        if done or hold:
            self._publish_zero()
            if hold and not mission.return_pose_recovery.zero_stamp:
                mission.return_pose_recovery.zero_stamp = self._ros_now()
        else:
            self.publish_motion(twist)
        summary = self._record_return_pose(mission, odom, done=done)
        if done or now - self._dock_trace_at >= DOCK_PHASE_TRACE_SECONDS:
            self._dock_trace_at = now
            self._trace_event(
                'dock_return', mission_id=self.mission_id,
                return_run_id=mission.return_run_id,
                odom_source=odom['source'], odom_stamp_delta_s=odom.get('stamp_delta_s'),
                mode=mission.return_mode,
                s_remaining_m=result.get('remaining'),
                lateral_m=result.get('lateral'),
                distance_m=result.get('distance'),
                arrival_refinement=result.get('arrival_refinement'),
                return_stage=result.get('return_stage'),
                measured_vx=result.get('measured_vx'),
                speed_limit_m_s=result.get('speed_limit_m_s'),
                terminal_stop_distance_m=result.get('terminal_stop_distance_m'),
                stop_distance_m=result.get('stop_distance_m'),
                v=round(twist.linear.x, 4), w=round(twist.angular.z, 4),
                map_pose=[round(pose.x, 4), round(pose.y, 4),
                          round(pose.yaw, 4)])
        if done:
            # A confirmed stop still needs a fresh position and heading check.
            self._complete_dock_return(
                mission, '精停完成，已仅倒车返回码头交接点并停稳',
                verify=lambda: self._dock_return_verify(mission))
            if summary and self._stop and self._stop.get('ident') == summary['mission_id']:
                self._stop['return_pose_summary'] = summary

    def _dock_return_verify(self, mission):
        """Plan 72 F4: re-check position and heading before writing success.

        Called from the shared stop state machine once the vehicle has been
        quiet for the hold window.  It asks for a *fresh* map pose and its
        same-time odom partner, so a stale pose, a lost localisation or a
        displacement during the stop cannot be released as ``AT_DOCK``.
        """

        now = time.monotonic()
        health, pose = self._localization_step()
        self._dock_pose = pose
        odom = self._dock_odom_pose()
        self._dock_pose_checkpoint(mission, 'returned', pose, odom, health)
        if (not health.healthy or pose is None or not odom.get('valid')
                or not self._odom_fresh(now)):
            code = 'RETURN_POSE_INVALID'
            message = ('返航停车后位姿不可用（定位或配对里程计缺失），'
                       '不能确认回到交接点')
            if not health.healthy or pose is None:
                odom = {**odom, 'rejection': getattr(health, 'code', None) or 'map_pose_unavailable'}
            summary = self._record_return_pose(mission, odom, code=code, phase='RETURN_VERIFY')
            if summary and self._stop and self._stop.get('ident') == summary['mission_id']:
                self._stop['return_pose_summary'] = summary
                self._stop['root_cause'] = summary.get('rejection') or ''
            self._trace_event(
                'dock_return_verify',
                mission_id=self.mission_id, ok=False, code=code,
                health_code=getattr(health, 'code', None),
                odom_reason=odom.get('reason'), odom_source=odom['source'],
                pose_stamp=self._pose_stamp)
            return False, code, message
        ok, code, message = mission.verify_return_pose(
            (pose.x, pose.y, pose.yaw), (odom['x'], odom['y'], odom['yaw']))
        map_error = None
        odom_error = None
        map_yaw_error = None
        if mission.handover_map is not None:
            map_error = math.hypot(
                pose.x - mission.handover_map[0],
                pose.y - mission.handover_map[1])
            map_yaw_error = math.atan2(
                math.sin(pose.yaw - mission.handover_map[2]),
                math.cos(pose.yaw - mission.handover_map[2]))
        if mission.handover_odom is not None:
            odom_error = math.hypot(
                odom['x'] - mission.handover_odom[0],
                odom['y'] - mission.handover_odom[1])
        self._trace_event(
            'dock_return_verify', mission_id=self.mission_id, ok=bool(ok),
            odom_source=odom['source'], odom_pose=[odom['x'], odom['y'], odom['yaw']],
            map_pose=[pose.x, pose.y, pose.yaw],
            code=code or None,
            map_error_m=None if map_error is None else round(map_error, 4),
            odom_error_m=None if odom_error is None else round(odom_error, 4),
            map_yaw_error_deg=(None if map_yaw_error is None
                               else round(math.degrees(map_yaw_error), 3)),
            odom_stamp_delta_s=odom.get('stamp_delta_s'),
            return_distance_m=round(mission.return_distance, 4),
            handover_source=mission.handover_source)
        if not ok:
            self._warn(f'倒车返航停车后核实未通过: {message}')
            return False, code, f'倒车返航停车后核实未通过: {message}'
        return True, '', ''

    def _complete_dock_return(self, mission, message, verify=None):
        mission_id = self.mission_id
        more = bool(self._dock_legs)
        self.begin_stop(
            'mission', mission_id, 'RUNNING' if more else 'SUCCEEDED', message,
            phase='DOCK_LEG_COMPLETE' if more else 'AT_DOCK',
            callback=lambda: self._finish_dock_success(mission, mission_id),
            keep_mission=more, verify=verify)

    def _finish_dock_success(self, mission, mission_id=None):
        """AT_DOCK reached and the final stop is confirmed."""

        self.dock_mission = None
        self.mission_kind = None
        if not self._dock_legs:
            self._dock_conveyor_task = {'schema': 's100.conveyor-task/1', 'steps': []}
        if getattr(self, 'docking', None) is not None:
            self.docking.clear_mission_context()
            self.docking.clear_retreat()
        self.state = 'ESTOP' if self.estop_active else 'DOCKED'
        self._publish_zero()
        if self._dock_legs:
            self._info(f'码头 {mission.context.node_id} 已完成精停及返航停稳，准备下一段')
        elif mission.return_mode == 'visual_reverse':
            self._info('任务成功：视觉倒退返回码头交接点，'
                       + ('交接区转向完成并停稳（AT_DOCK）'
                          if mission.turn_target is not None
                          else '停稳（AT_DOCK）'))
        else:
            self._info('任务成功：已倒车返回码头交接点并停稳（AT_DOCK）')
        self._trace_event(
            'dock_mission_success',
            mission_id=(mission_id or self.mission_id),
            node_id=mission.context.node_id,
            docking_run_id=mission.docking_run_id,
            return_run_id=mission.return_run_id,
            return_distance_m=round(
                mission.retreat_distance if mission.return_mode ==
                'visual_reverse' else mission.return_distance, 4),
            path_length_m=(None if mission.return_path is None
                           else round(mission.return_path.length, 4)),
            mode=mission.return_mode,
            retreat_distance_m=round(mission.retreat_distance, 4),
            turn_target_deg=(None if mission.turn_target is None
                             else round(math.degrees(mission.turn_target), 3)),
            turn_actual_deg=(None if mission.turn_actual is None
                             else round(math.degrees(mission.turn_actual), 3)),
            rear_observation_available=(
                False if mission.return_mode == 'visual_reverse' else None),
            return_policy=(dict(mission.context.return_policy)
                           if mission.return_mode == 'visual_reverse' else None),
            phase='AT_DOCK')
        if self._dock_legs:
            route, payload, dock = self._dock_legs.pop(0)
            self._write_mission_phase('DOCK_LEG_COMPLETE',
                                      f'码头 {mission.context.node_id} 完成，准备下一段')
            self._queue_dock_leg({
                'id': mission_id, 'request_id': self.mission_request_id,
                'generation': self.mission_generation, 'session_id': self.mission_session_id,
            }, route, payload, dock)

    def _fail_dock_mission(self, code, message, phase='', root_cause=''):
        """Stop and write FAILED for the running dock mission (single path).

        ``root_cause`` keeps the actionable nested reason (plan 112 S1) next to
        the outer task-level code; it is written to the mission row, the trace
        event and the run record instead of living only inside the message text.
        """

        code = self._dock_failure_code(code, 'DOCK_INTERNAL_ERROR')
        self._dock_conveyor_task = {'schema': 's100.conveyor-task/1', 'steps': []}
        if self.conveyor_runner is not None:
            self.conveyor_runner.cancel('精停任务失败')
        self._plc_handoff = None
        self._conveyor_return_context = None
        self._stop_manual_conveyor('精停任务失败')
        self._all_conveyor_off()
        root_cause = str(root_cause or '')
        mission = self.dock_mission
        if mission is not None and mission.phase == 'WAIT_MARKER':
            self._dock_entry_observation(mission, self._dock_pose)
        if mission is not None and mission.failure is None:
            mission.fail(code, message, root_cause=root_cause or None)
        self._trace_event(
            'dock_mission_failed', mission_id=self.mission_id,
            node_id=(None if mission is None else mission.context.node_id),
            phase=phase or (None if mission is None else mission.phase),
            code=code, message=message, root_cause=root_cause or None,
            return_distance_m=(None if mission is None
                               else round(mission.retreat_distance
                                          if mission.return_mode == 'visual_reverse'
                                          else mission.return_distance, 4)))
        self.dock_mission = None
        self.mission_kind = None
        if getattr(self, 'docking', None) is not None:
            self.docking.clear_mission_context()
            self.docking.clear_retreat()
            if self.docking.run is not None:
                self.docking.cancel()
        self._publish_zero()
        if not self.mission_id:
            self.state = 'ESTOP' if self.estop_active else 'IDLE'
            self.target_station = None
            return
        self.begin_stop(
            'mission', self.mission_id, 'FAILED', message,
            reason_code=code, phase=phase or 'DOCK_FAILED',
            failure_phase=phase or 'DOCK_MISSION', trigger_code=code,
            root_cause=root_cause)
        if self._stop and self._stop.get('ident') == self.mission_id:
            self._stop['dock_check_mission'] = mission

    def _all_conveyor_off(self):
        try:
            if self.conveyor_outputs is not None:
                self.conveyor_outputs.conveyor_stop()
        except Exception as error:
            self._error(f'传送带输出未能全部关闭：{error}')


    def _cancel_departure_update(self):
        job = getattr(self, '_departure_update_job', None)
        self._departure_update_job = None
        if job and job.get('future') is not None and not job['future'].done():
            job['future'].cancel()

    def _poll_departure_update(self):
        """Nonblocking service ACK + distinct AMCL pose, both time bounded."""
        pilot = self.pilot
        token = getattr(pilot, 'departure_update_request', None)
        job = getattr(self, '_departure_update_job', None)
        now = time.monotonic()
        if job and (job['pilot'] is not pilot or job['token'] != token):
            self._cancel_departure_update()
            job = None
        if token is None or pilot is None or not pilot.active:
            return
        # No static-update proof can span actual motion or an obstruction.
        motion = self._motion_sample()
        if (abs(motion.vx) > pilot.stop.motion_linear_m_s
                or abs(motion.vy) > pilot.stop.motion_linear_m_s
                or abs(motion.wz) > pilot.stop.motion_angular_rad_s):
            self._cancel_departure_update()
            pilot._invalidate_departure_updates()
            return
        if job is None:
            job = {'pilot': pilot, 'token': token, 'started': now,
                   'amcl_stamp': self.last_amcl_source_stamp,
                   'future': None, 'ack': False}
            self._departure_update_job = job
        if now - job['started'] >= 1.5:
            pilot.departure_update_result(token, ok=False,
                detail='1.5s内未收到服务响应和新的AMCL位姿')
            self._trace_event('departure_static_update_failed',
                              mission_id=self.mission_id, token=token)
            self._cancel_departure_update()
            return
        try:
            if job['future'] is None:
                if self.nomotion_client.service_is_ready():
                    # Only a pose received after the actual request counts;
                    # discovery may have consumed part of the timeout budget.
                    job['amcl_stamp'] = self.last_amcl_source_stamp
                    job['requested'] = now
                    job['future'] = self.nomotion_client.call_async(Empty.Request())
                return
            if not job['future'].done():
                return
            if not job['ack']:
                job['future'].result()  # Only after done(); never spin/wait here.
                job['ack'] = True
            if (self.last_amcl_source_stamp > job['amcl_stamp']
                    and self.last_amcl_mono > job['requested']):
                # Pin the direct map edge covering this AMCL source update.
                # Its future stamp must later be crossed by the exact control
                # TF query before the pilot starts its spatial stable window.
                edge = self.loc_tracker.edges.get(('map', 'odom_combined'))
                required = (self.last_amcl_source_stamp
                            + self.loc_tracker.thresholds.amcl_future_tolerance)
                if (edge is None or edge.stamp is None
                        or edge.stamp + 1e-9 < required
                        or edge.recv_mono < job['requested']):
                    return
                pilot.departure_update_result(token, tf_stamp=edge.stamp,
                                              amcl_pose=self.last_amcl_pose)
                self._trace_event('departure_static_update_confirmed',
                    mission_id=self.mission_id, token=token,
                    amcl_stamp=self.last_amcl_source_stamp,
                    map_tf_barrier_stamp=edge.stamp,
                    elapsed_s=round(now - job['started'], 4))
                self._departure_update_job = None
        except Exception as error:  # noqa: BLE001 - fail through the stop path
            pilot.departure_update_result(token, ok=False, detail=str(error))
            self._cancel_departure_update()

    def _spin_route(self):
        if self.pilot is None or not self.pilot.active or self.state != 'COARSE':
            return
        now_mono = time.monotonic()
        health = self.imu_health.snapshot(now_mono)
        if not health.task_healthy:
            self._publish_zero()
            self._abort_route(
                '路线停止，IMU 去偏数据失效: '
                f'{self.imu_health.describe(now_mono)}',
                reason_code='IMU_DATA_STALE', failure_phase='NAVIGATING',
                trigger_code='IMU_DATA_STALE')
            return
        # V2.1: the first unhealthy sample ends the task.  The historical
        # behaviour waited up to 0.5 s and then resumed by itself, which is a
        # second, contradictory recovery policy next to obstacle/estop/cancel.
        health, pose = self._localization_step()
        if not health.healthy or pose is None:
            self._publish_zero()
            self.route_phase = 'LOCALIZATION_LOST'
            self._abort_route(
                f'路线停止，定位失效: {health.detail}',
                reason_code=health.code, failure_phase='NAVIGATING',
                trigger_code=health.code)
            return

        if getattr(self, '_topology_entry', None) is not None and not self._odom_fresh(now_mono):
            self._publish_zero()
            self._abort_route('接入拓扑期间轮速过期', reason_code='MOTION_FEEDBACK_STALE',
                              failure_phase='TOPOLOGY_ENTRY')
            return
        if self.arrival_policy == POLICY_INCOMING_HEADING_V2:
            motion = self._motion_sample()
            values = (motion.vx, motion.vy, motion.wz,
                      motion.source_stamp, motion.received_mono)
            age = self._ros_now() - motion.source_stamp
            if (not all(math.isfinite(value) for value in values)
                    or not -0.25 <= age <= self.pilot.stop.source_stale_s
                    or not 0.0 <= now_mono - motion.received_mono
                    <= self.pilot.stop.source_stale_s):
                self._publish_zero()
                self._abort_route(
                    '粗导航运动反馈无效或源时间/接收时间过期',
                    reason_code='MOTION_FEEDBACK_STALE', failure_phase='NAVIGATING',
                    trigger_code='MOTION_FEEDBACK_STALE')
                return
        blocked, reason = self._route_scan_blocked()
        if blocked:
            self._publish_zero()
            self.route_phase = 'BLOCKED'
            # Report 44: inside the node stop loop a pause is not evidence
            # that can be resumed.  The stop is failed *now*, so a stability
            # window from before the pause can never confirm the node.
            interrupted = None
            interrupt = getattr(self.pilot, 'interrupt', None)
            if callable(interrupt) and self.arrival_policy:
                try:
                    interrupted = interrupt(
                        f'节点停车阶段被障碍阻断（{reason}），本轮失败停车')
                except Exception as error:  # noqa: BLE001 - evidence only
                    self._warn(f'停车中断记录失败（不影响零速）: {error}')
            if interrupted is not None:
                if not self.route_blocked:
                    self._warn(f'节点停车失败: {reason}')
                self.route_blocked = True
                self._finish_route_output(interrupted)
                return
            if not self.route_blocked:
                self._warn(f'路线暂停: {reason}')
            self.route_blocked = True
            pause = getattr(self.pilot, 'pause', None)
            if callable(pause):
                paused = pause(now_mono, self._pose_stamp,
                               motion=self._motion_sample())
                self._record_route_trace(now_mono, pose, paused)
                self._finish_route_output(paused)
            return
        if self.route_blocked:
            self._info('障碍物保护解除，继续路径点任务')
        self.route_blocked = False
        # Plan 52 R3: the frozen snapshot cannot see a revocation, so the
        # production dispatch asks the live site file every cycle.  A lost
        # permission stops the route *before* this cycle's non-zero output,
        # instead of finishing the rotation the snapshot still allows.
        if self.arrival_policy == POLICY_INCOMING_HEADING_V2:
            problem = self._line_stop_live_problem()
            if problem is not None:
                message, code = problem
                self._publish_zero()
                self._last_permission_problem = {
                    'code': code, 'message': message,
                    'at': time.monotonic(),
                }
                self._abort_route(
                    message, reason_code=code,
                    failure_phase='NAVIGATING', trigger_code=code)
                return
            self._last_permission_problem = None
        # S2: the pose stamp this cycle drove with; the V2 pilot ignores it and
        # the v3 arrival window needs five distinct ones.  The report 44 branch
        # additionally needs the measured chassis twist: a zero command is not
        # a stop, and a missing sample must never be read as "stopped".
        if self.arrival_policy == POLICY_INCOMING_HEADING_V2:
            self._poll_departure_update()
            output = self.pilot.update(
                pose, now_mono, self._pose_stamp,
                motion=self._motion_sample(),
                local_pose=self._paired_odom_pose(self._pose_stamp))
        elif self.arrival_policy:
            output = self.pilot.update(
                pose, now_mono, self._pose_stamp,
                motion=self._motion_sample())
        else:
            output = self.pilot.update(pose, now_mono, self._pose_stamp)
        self._step_shadow(pose, now_mono, output)
        self.route_phase = output.state.value
        self.route_index = output.point_index
        twist = Twist()
        twist.linear.x = output.linear
        twist.angular.z = output.angular
        self.publish_motion(twist)
        # Plan 52 R8: continuous evidence of what was commanded and what the
        # chassis answered.  Output first, recording second, 10 Hz, bounded
        # writer: a recorder fault can never touch the command below or above.
        self._record_route_trace(now_mono, pose, output)
        self._log_pilot_output(output, now_mono)
        if output.event in ('node_stop_begin', 'node_yaw_correction_begin',
                            'node_yaw_correction_end', 'node_stop_confirmed',
                            'node_stop_failed'):
            self._record_node_stop(output)
        self._finish_route_output(output)

    def _log_pilot_output(self, output, now):
        if output.event in ('departure_static_update_wait', 'departure_tf_barrier_wait',
                            'departure_static_stable_wait', 'departure_still_wait'):
            key = (self.mission_id, self.mission_generation, output.point_index,
                   output.event, output.message)
            if key == getattr(self, '_departure_log_key', None) and now < self._departure_log_due:
                return
            self._departure_log_key, self._departure_log_due = key, now + 2.0
        else:
            self._departure_log_key = None
        if output.event and output.message:
            self._info(output.message)

    def _verify_topology_entry(self, entry, anchor):
        active = self.site_store.active_map()
        if active:
            graph = self.site_store.get_graph(active['id'], active['revision'])
            unchanged = entry['revision'] == (graph.map_id, graph.map_revision, graph.graph_revision)
            health, pose = self._localization_step()
            if unchanged and health.healthy and pose:
                error = math.hypot(pose.x - anchor.x, pose.y - anchor.y)
                if error <= ENTRY_STOP_TOLERANCE:
                    return True, '', ''
                return False, 'ENTRY_POSE_INVALID', f'接入节点停车位置偏差 {error*100:.1f} cm，超过 5 cm'
        return False, 'ENTRY_POSE_INVALID', '接入节点停车复核时定位无效或地图修订已变更'

    def _finish_route_output(self, output):
        """Terminal pilot output -> stop/terminal state (shared by both paths)."""

        if output.state == PilotState.SUCCEEDED:
            self._finish_shadow(output)
            station = self._route_station()
            mission_id = self.mission_id
            kind = self.mission_kind
            entry = getattr(self, '_topology_entry', None)
            if entry is not None:
                self._topology_entry = None
                anchor = self.route.points[-1]
                onward = entry['next']
                keep = onward is not None or kind == 'NAV_DOCK'
                if onward is not None:
                    callback = lambda: self._queue_start('mission', onward, **entry['options'])
                elif kind == 'NAV_DOCK':
                    callback = lambda: self._complete_coarse(station, kind)
                else:
                    callback = None
                self.begin_stop('mission', mission_id, 'RUNNING' if keep else 'SUCCEEDED',
                                '已到达接入节点，转入拓扑导航' if onward else '已到达目标节点',
                                phase='TOPOLOGY_ENTRY', keep_mission=keep,
                                verify=lambda: self._verify_topology_entry(entry, anchor),
                                callback=callback)
                return
            if kind == 'NAV_DOCK':
                final_state = 'RUNNING'
                message = '到达码头，停车确认后进入交接朝向对齐'
                phase = 'DOCK_GATE_ALIGN'
            elif mission_id:
                final_state = 'SUCCEEDED'
                message = '到达目标点并停车确认，导航任务完成'
                phase = 'ARRIVED'
            else:
                final_state = 'SUCCEEDED'
                message = '到达目标点，停车确认后进入到站流程'
                phase = 'ARRIVED'
            self.begin_stop(
                'mission' if mission_id else 'route', mission_id,
                final_state, message,
                phase=phase,
                callback=lambda: self._complete_coarse(station, kind),
                keep_mission=(kind == 'NAV_DOCK'))
        elif output.state in (PilotState.FAILED, PilotState.CANCELED):
            self._finish_shadow(output)
            message = output.message or '路线已取消'
            terminal = ('CANCELED' if output.state == PilotState.CANCELED
                        else 'FAILED')
            # The v3 controller names *why* it stopped; the V2 pilot keeps the
            # historical ROUTE_FAILED code, so old behaviour is unchanged.
            # Report 44 codes (ARRIVAL_*, NODE_*) are already stable API values
            # and must not be re-prefixed.
            if self.arrival_policy and output.reason:
                reason_code = output.reason
            else:
                reason_code = route_failure_reason_code(output)
            self._trace_failure_snapshot(output)
            self.begin_stop(
                'mission' if self.mission_id else 'route', self.mission_id,
                terminal, message,
                reason_code=reason_code, phase='NAVIGATING',
                failure_phase='NAVIGATING', trigger_code=reason_code)
            self._warn(message)

    def _trace_failure_snapshot(self, output):
        """Evidence only: never let a recorder fault touch the stop path."""

        if not output.reason:
            return
        try:
            fields = {}
            reader = getattr(self.pilot, 'snapshot', None)
            if callable(reader):
                fields = dict(reader())
            # A keyword collision here would raise *at the call site* and this
            # runs before begin_stop() -- exactly the 2026-11-02 crash shape.
            for key in ('reason', 'message', 'route_phase'):
                fields.pop(key, None)
            fields.update(reason=output.reason, message=output.message,
                          route_phase=self.route_phase, mission_id=self.mission_id,
                          request_id=self.mission_request_id, generation=self.mission_generation,
                          session_id=self.mission_session_id)
            self._trace_event('nav3_failure', **fields)
        except Exception as error:  # noqa: BLE001 - evidence only
            self._warn(f'失败快照写入失败（不影响停车）: {error}')

    def _step_shadow(self, pose, now_mono, legacy_output):
        """Step the shadow controller and record a throttled comparison row."""

        shadow = self.shadow
        if shadow is None:
            return None
        try:
            output = shadow.step(pose, now_mono, self._pose_stamp,
                                 legacy_output)
        except Exception as error:  # noqa: BLE001 - evidence only
            self._warn(f'影子控制器异常，已停止记录（控制不受影响）: {error}')
            self._trace_event(
                'nav3_shadow_error', error=f'{type(error).__name__}: {error}')
            self.shadow = None
            return None
        if now_mono - self._shadow_last_tick < SHADOW_TRACE_PERIOD_SECONDS:
            return output
        self._shadow_last_tick = now_mono
        geometry = shadow.pilot.planned_errors(pose)
        self._trace_event(
            'nav3_shadow',
            state=output.state.value,
            index=output.point_index,
            linear=round(output.linear, 4),
            angular=round(output.angular, 4),
            along=_rounded(geometry.get('along')),
            cross=_rounded(geometry.get('cross')),
            remaining=_rounded(geometry.get('remaining')),
            heading=_rounded(geometry.get('heading')),
            curvature=_rounded(geometry.get('curvature')),
            legacy_state=legacy_output.state.value,
            legacy_linear=round(legacy_output.linear, 4),
            legacy_angular=round(legacy_output.angular, 4))
        return output

    def _finish_shadow(self, output=None):
        """Close a shadow run with the numbers report 36 section 7.3 asks for."""

        shadow = self.shadow
        if shadow is None:
            return
        try:
            summary = shadow.summary()
        except Exception as error:  # noqa: BLE001
            self._warn(f'影子对比汇总失败: {error}')
            self.shadow = None
            return
        summary['final_state'] = (output.state.value if output is not None
                                  else 'ROUTE_CLEARED')
        summary['final_reason'] = output.reason if output is not None else ''
        self._last_shadow_summary = summary
        self.shadow = None
        self._trace_event('nav3_shadow_summary', **summary)
        self._info(
            '影子对比：横向 p95 {p95} m / 最大 {peak} m，V3 失败 {failed} 次，'
            'V2 重对 {realigns} 次，样本 {samples}'.format(
                p95=summary.get('cross_p95_m'),
                peak=summary.get('cross_max_m'),
                failed=summary.get('v3_failures'),
                realigns=summary.get('legacy_realigns'),
                samples=summary.get('samples')))

    def _goal_cb(self, future, generation):
        if not self.goal_generations.is_current(generation):
            try:
                stale_handle = future.result()
            except Exception:
                return
            if stale_handle and stale_handle.accepted:
                try:
                    stale_handle.cancel_goal_async()
                except Exception:
                    pass
            return
        try:
            goal_handle = future.result()
        except Exception as error:
            self._error(f'发送 NAV2 目标失败: {error}')
            self.state = 'ESTOP' if self.estop_active else 'IDLE'
            return

        if not goal_handle or not goal_handle.accepted:
            self._error('NAV2 拒绝目标')
            self.state = 'ESTOP' if self.estop_active else 'IDLE'
            return

        self.goal_handle = goal_handle

        def on_result(result_future, token=generation):
            self._result_cb(result_future, token)

        goal_handle.get_result_async().add_done_callback(on_result)

        if self.estop_active or self.state == 'CANCELING':
            self._request_goal_cancel()
            return

        self._info('粗导航行驶中')

    def _result_cb(self, future, generation):
        if not self.goal_generations.is_current(generation):
            return
        try:
            status = future.result().status
        except Exception as error:
            self._error(f'读取 NAV2 结果失败: {error}')
            status = 0

        self.goal_handle = None
        self.goal_request_future = None
        self.cancel_future = None
        status_name = STATUS_MAP.get(status, str(status))

        if self.estop_active:
            self.state = 'ESTOP'
            self._warn(f'粗导航结束: {status_name}，急停保持锁定')
        elif status == 4:
            station = self.stations.get(self.target_station or '')
            # NAV2 reports the goal finished, not that *our* stop machine proved
            # the stop; plan 63 A keeps residual learning off this path.
            self._complete_coarse(station, stop_confirmed=False)
        else:
            self.state = 'IDLE'
            self.target_station = None
            self._warn(f'粗导航结束: {status_name}')

    def _request_goal_cancel(self):
        if self.goal_handle is None:
            return
        if self.cancel_future is not None and not self.cancel_future.done():
            return
        self.cancel_future = self.goal_handle.cancel_goal_async()

    def cancel_current_task(self, mission_id=None):
        """Cancel the identified task only (P2).

        ``mission_id`` comes from the HTTP layer.  A request for a different
        mission is ignored instead of silently aborting the running one.
        """

        if self._stop_fault:
            self._publish_zero()
            return False
        requested = str(mission_id) if mission_id else ''
        pending = self.pending_start
        if requested and pending is not None:
            owned = pending.get('mission_id')
            if owned and str(owned) != requested:
                self._warn('取消请求与等待中的任务不匹配，已忽略')
                return False
        elif requested and pending is None:
            current = self.mission_id
            if current is None or str(current) != requested:
                self._warn('取消请求与当前任务不匹配，已忽略')
                return False
        docking_active = bool(getattr(self, 'docking', None)
                              and self.docking.run is not None)
        dock_phase = None if self.dock_mission is None \
            else self.dock_mission.phase
        self._reset_fine_tracking()
        if pending is not None:
            self.pending_start = None
            self._set_pending_mission_state(
                pending, 'CANCELED', '等待启动期间被取消',
                reason_code='OPERATOR_CANCEL', phase='PRECHECK')
            self.state = 'IDLE'
            self.target_station = None
            self._info('已取消等待中的启动请求')
            return True
        if self.estop_active:
            self._request_goal_cancel()
            self.state = 'ESTOP'
            self._warn('任务已取消，急停保持锁定')
            return True
        if docking_active and self.dock_mission is None:
            # The debug run also stops through the shared stop state machine:
            # publishing one zero and going IDLE is not a confirmed stop.
            self.begin_stop(
                'docking', None, 'CANCELED', '调试已取消',
                reason_code='OPERATOR_CANCEL', phase='STOPPING',
                callback=self.docking.confirm_canceled)
            return True
        route_active = self.pilot is not None
        if route_active or self.mission_id:
            if route_active:
                self.pilot.cancel()
            phase = dock_phase or 'STOPPING'
            self.begin_stop(
                'mission' if self.mission_id else 'route',
                self.mission_id, 'CANCELED',
                '码头任务已取消' if dock_phase else '任务已取消',
                reason_code='OPERATOR_CANCEL', phase=phase)
            return True
        if self.state == 'COARSE':
            self.state = 'CANCELING'
            self._request_goal_cancel()
            self._info('正在取消导航任务')
            return True
        self.state = 'IDLE'
        self.target_station = None
        self._publish_zero()
        self._info('当前任务已取消')
        return True

    def emergency_stop(self):
        if self.conveyor_runner is not None:
            self.conveyor_runner.cancel('急停触发')
        self._conveyor_return_context = None
        self._stop_manual_conveyor('急停触发')
        self._plc_handoff = None
        self._all_conveyor_off()
        self.goal_generations.invalidate()
        if self.web_teleop_manager is not None:
            self.web_teleop_manager.revoke('estop_active')
        self.imu_bridge.cancel_calibration()
        self.imu_bridge.revoke_residual()
        if self.pending_start is not None:
            pending = self.pending_start
            self.pending_start = None
            self._set_pending_mission_state(
                pending, 'FAILED', '急停触发',
                reason_code='ESTOP', phase='PRECHECK')
        if self.pilot is not None:
            self.pilot.cancel()
        if self.mission_id:
            self._finish_mission(
                'FAILED', '急停触发', reason_code='ESTOP', phase='ESTOP')
            self._clear_route()
        self.estop_active = True
        self.state = 'ESTOP'
        self._stop = None
        # Plan 63 A: an emergency stop is not a park proof, and the learning it
        # revokes must not come back on the next policy tick.
        self.park_confirmed_at = 0.0
        self._park_learning_blockers = ()
        self._publish_zero()
        self._request_goal_cancel()
        self._reset_fine_tracking()
        self._warn('急停已触发，车辆保持停止')

    def reset_emergency_stop(self):
        if not self.estop_active:
            self._info('急停未锁定')
            return
        self.goal_generations.invalidate()
        self.estop_active = False
        self.state = 'FAULT' if self._stop_fault else 'IDLE'
        self.target_station = None
        self._publish_zero()
        self._info('急停已复位，请复核停车' if self._stop_fault else '急停已复位，可以接收新任务')

    def _reset_fine_tracking(self):
        if getattr(self, 'docking', None):
            self.docking.cancel()
        self.marker_distance = 0.0
        self.marker_y = 0.0
        self.marker_visible = False
        self.fine_marker_seen = False
        self.dock_stable_count = 0
        self.last_marker_time = self.get_clock().now()

    def _enter_fine(self, mission=False):
        """Gate only: health/estop/teleop/vision.  Never starts a controller.

        Plan 72 P2/P3: ``DockingRuntime`` calls this as its entry gate before
        ``start_for_mission``/``_start``; the run itself is still created by the
        runtime.  In mission mode a blocked gate must not overwrite the mission
        state to IDLE (the debug behaviour); the caller fails the mission with a
        specific dock code instead.
        """

        if self.estop_active:
            return False
        if self._web_teleop_claimed():
            self._warn('手动驾驶占用控制权，不能进入精停')
            return False
        camera_available, aruco_available = self._vision_readiness()
        if not camera_available:
            if not mission:
                self.state = 'IDLE'
                self.target_station = None
                self._publish_zero()
            self._error(
                f'视觉精停未启动：相机图像话题 {CAMERA_IMAGE_TOPIC} 未就绪')
            return False
        if not aruco_available:
            if not mission:
                self.state = 'IDLE'
                self.target_station = None
                self._publish_zero()
            self._error(
                f'视觉精停未启动：ArUco 话题 {ARUCO_MARKER_TOPIC} 未就绪')
            return False
        self._reset_fine_tracking()
        self.state = 'FINE'
        self._info('视觉精停中')
        return True

    def _vision_readiness(self):
        try:
            camera_available = self.count_publishers(CAMERA_IMAGE_TOPIC) > 0
            aruco_available = self.count_publishers(ARUCO_MARKER_TOPIC) > 0
        except Exception:
            return False, False
        return camera_available, aruco_available

    def aruco_cb(self, message):
        # P3: only the docking runtime may command motion from a marker.  The
        # legacy in-callback servo is gone so every approach goes through the
        # same guards (preconditions, envelope, stability, stop).
        if getattr(self, 'docking', None):
            self.docking.observe(message)
            return
        if self.state != 'FINE' or self.estop_active:
            return
        self.marker_y = message.pose.position.x
        self.marker_distance = message.pose.position.z
        self.last_marker_time = self.get_clock().now()
        self.marker_visible = True
        self.fine_marker_seen = True

    def _slam_pose(self):
        """map -> base_footprint for the mapping page.

        MAPPING mode runs slam_toolbox, not AMCL, so /amcl_pose is empty and the
        browser has no other way to know where the car is on the growing map.
        Values are quantized so a moving robot does not bump the status
        revision 10 times per second.
        """
        try:
            if not self.tf_buffer.can_transform('map', 'base_footprint', Time()):
                return None
            transform = self.tf_buffer.lookup_transform(
                'map', 'base_footprint', Time())
        except Exception:
            return None
        translation = transform.transform.translation
        rotation = transform.transform.rotation
        yaw = math.atan2(
            2.0 * (rotation.w * rotation.z + rotation.x * rotation.y),
            1.0 - 2.0 * (rotation.y ** 2 + rotation.z ** 2))
        return {
            'x': round(translation.x / 0.05) * 0.05,
            'y': round(translation.y / 0.05) * 0.05,
            'yaw': round(yaw / 0.1) * 0.1,
        }

    def _pilot_status(self):
        """Controller identity for the page: which law, and what it saw."""

        pilot = self.pilot
        detail = None
        if pilot is not None:
            reader = getattr(pilot, 'snapshot', None)
            if callable(reader):
                try:
                    detail = reader()
                except Exception:  # noqa: BLE001 - status must never fail
                    detail = None
            else:
                detail = {
                    'pilot': 'v2',
                    'state': pilot.state.value,
                    'index': pilot.index,
                    'point_count': len(pilot.points),
                }
        arrival_phase = None
        node_id = None
        if detail:
            arrival_phase = detail.get('arrival_phase')
            node_id = detail.get('node_id')
        return {
            'mode': self.pilot_mode,
            'requested_pilot': self.requested_pilot,
            'active_pilot': self.pilot_mode if pilot is not None else None,
            'v3_enabled': self._pilot_v3_enabled(),
            'active': bool(pilot is not None and pilot.active),
            'detail': detail,
            'shadow': self._last_shadow_summary,
            'last_refusal': self._last_start_refusal,
            # Report 44: after a mission is cleared ``mode`` falls back to
            # legacy, so the frozen policy and the last confirmed node stop are
            # reported separately instead of being inferred from ``mode``.
            'arrival_policy': self.arrival_policy,
            'arrival_phase': arrival_phase,
            'node_id': node_id,
            'last_node_stop': self._last_node_stop,
            'route_hash': self.route_hash,
            'config_hash': (self.arrival_config or {}).get('config_hash'),
            'ordinary_stop': self.ordinary_readiness(),
            # Plan 50: requested vs active, never inferred from ``mode``.
            'execution_profile': self.requested_profile,
            'requested_profile': self.requested_profile,
            'active_profile': self.active_profile,
            'guidance_policy': detail.get('guidance_policy')
            if isinstance(detail, dict) else None,
            'implementation_id': (self.arrival_config or {}).get(
                'implementation_id'),
            'contract_version': (self.arrival_config or {}).get(
                'contract_version'),
        }

    def lamp_test_available(self):
        return (self.conveyor_outputs is not None
                and self.state in ('IDLE', 'DOCKED')
                and self.task_indicator() == 'off')

    def output_indicator(self):
        test = self._lamp_test
        if test is not None:
            color, deadline = test
            if self.lamp_test_available() and time.monotonic() < deadline:
                return color
            self._lamp_test = None
        return self.task_indicator()

    def task_indicator(self):
        """Green during a topology task, red on fault or after task failure."""
        stop = self._stop or {}
        stopping_mission = stop.get('kind') == 'mission' and stop.get('ident')
        if (self.estop_active or self.state == 'FAULT'
                or (stopping_mission and stop.get('final_state') == 'FAILED')):
            return 'red'
        if (self.mission_id or stopping_mission
                or (self.pending_start or {}).get('mission_id')):
            return 'green'
        return 'red' if self._task_failed else 'off'

    def status_snapshot(self):
        marker_age = (self.get_clock().now() - self.last_marker_time).nanoseconds / 1e9
        camera_available, aruco_available = self._vision_readiness()
        snapshot_started = time.perf_counter()
        now_mono = time.monotonic()
        facts = self._graph_facts(now_mono)
        base_available = facts['base_available']
        lidar_available = facts['lidar_available']
        map_available = facts['map_available']
        amcl_available = facts['amcl_available']
        cmd_vel_publishers = facts['cmd_vel_publishers']
        nav_available = facts['nav_available']
        imu_health = self.imu_health.snapshot()
        localization = self.loc_tracker.snapshot()
        scan_fresh, scan_silence, scan_age = self._scan_fresh(now_mono)
        base_fresh = self._odom_fresh(now_mono)
        # Plan 63 A: recompute here instead of reusing the last policy tick so
        # the page never reports a stale permission.
        parked_ready = self._park_learning_ready(now_mono)

        snapshot = {
            'state': self.state,
            'conveyor': {
                'external_plc': dict(self._plc_handoff['external']) if self._plc_handoff and 'external' in self._plc_handoff else None,
                'plc_handoff': (self.mission_id if self._active_plc_handoff(self.mission_id)
                                else None),
                'plc_sensor_phase': (None if self._plc_sequence is None else self._plc_sequence.phase),
                'plc_sensor_ready': self._plc_sensor_ready,
                'plc_second_pick_ready': bool(self._plc_handoff
                                              and self._plc_handoff.get('pick_ready')
                                              and not self._plc_handoff.get('pick_acked')),
                'available': self.conveyor_outputs is not None,
                'reason': ('' if self.conveyor_outputs is not None else
                           (self.conveyor_unavailable_reason
                            or 'GPIO 未初始化或被其他 IO 控制器占用')),
                'outputs': (None if self.conveyor_outputs is None else
                            dict(self.conveyor_outputs.states)),
                'interlock': self.conveyor_guard.blocked_reason(now_mono),
                'lamp_test_available': self.lamp_test_available(),
                'task': (None if self.conveyor_runner is None else
                         self.conveyor_runner.snapshot()),
                'manual_active': self._conveyor_manual_deadline is not None,
                # Plan 123 C07: the 202 only means "queued".  These are the
                # control thread's actual verdicts, keyed by operation id.
                'operation': self.conveyor_operations.latest(),
                'operations': self.conveyor_operations.snapshot(),
            },
            'docking': self.docking.snapshot() if getattr(self, 'docking', None) else None,
            'dock_mission': (None if self.dock_mission is None
                             else self.dock_mission.snapshot()),
            'target_station': self.target_station,
            'marker_distance': round(self.marker_distance, 3),
            'marker_offset': round(self.marker_y, 3),
            'marker_visible': self.marker_visible and marker_age <= self.marker_timeout_sec,
            'fine_marker_seen': self.fine_marker_seen,
            'dock_stable_count': self.dock_stable_count,
            'estop_active': self.estop_active,
            'nav_available': nav_available,
            'base_available': base_available,
            'lidar_available': lidar_available,
            'map_available': map_available,
            'amcl_available': amcl_available,
            # V2.1: availability is not freshness.  These are the values the
            # readiness card and the mission gate actually use.
            'tf': localization,
            'tf_fresh': bool(localization.get('healthy')),
            'tf_code': localization.get('code'),
            'tf_age': localization.get('combined_age_s'),
            'tf_detail': localization.get('detail'),
            'tf_edges': localization.get('edges'),
            'localization_session': localization.get('session'),
            'scan_fresh': scan_fresh,
            'scan_age': (None if scan_silence == float('inf')
                         else round(scan_silence, 4)),
            'scan_source_age': (None if scan_age is None
                                else round(scan_age, 4)),
            'base_fresh': base_fresh,
            'base_age': (None if self._odom_mono <= 0.0
                         else round(now_mono - self._odom_mono, 4)),
            'failure': self._last_failure,
            'stop_rechecked_mission': self._stop_rechecked_mission,
            'trace': self.trace_health(),
            'status_mono': now_mono,
            'cb_counts': dict(self._cb_counts),
            'spin': {
                'calls': self._spin_calls,
                'empty': self._spin_empty,
                'callbacks': self._cb_total,
                'tick_calls': self._tick_calls,
            },
            'cmd_vel_publishers': cmd_vel_publishers,
            'camera_available': camera_available,
            'aruco_available': aruco_available,
            'imu_bias_ready': imu_health.ready,
            'imu_bias_fresh': imu_health.heartbeat_fresh,
            'imu_data_fresh': imu_health.imu_fresh,
            'imu_freeze_ok': (
                self.imu_bridge.freeze_status() == 'CONFIRMED'),
            'imu_bias_state': (
                None if self.imu_bridge.last_ack is None
                else self.imu_bridge.last_ack.state),
            'imu_bias_epoch': (
                None if self.imu_bridge.last_ack is None
                else self.imu_bridge.last_ack.bias_epoch),
            'imu_policy': self.imu_bridge.snapshot(),
            # Plan 63 A: why a parked DOCKED is (not) allowed to learn, so the
            # operator sees the same evidence the policy carries.
            'parked_learning': {
                'stop_confirmed_at': (round(self.park_confirmed_at, 3)
                                      if self.park_confirmed_at > 0.0 else None),
                'ready': bool(parked_ready),
                'blockers': list(self._park_learning_blockers),
            },
            'teleop_output_enabled': bool(
                self.web_teleop_manager
                and self.web_teleop_manager.output_enabled),
            'teleop_claimed': self._web_teleop_claimed(),
            'route_name': self.route_name,
            'route_phase': self.route_phase,
            'route_index': self.route_index,
            'route_point_count': self.route_point_count,
            'route_active': self.pilot is not None and self.pilot.active,
            'pilot': self._pilot_status(),
            'route_blocked': self.route_blocked,
            'mission_id': self.mission_id,
            # P3: the six-step dock progress needs the mission kind even before
            # the handover exists (``dock_mission`` is created at the stop).
            'mission_kind': self.mission_kind,
            'map_save_state': self.map_save_state,
            'map_save_name': self.map_save_name,
            'map_save_message': self.map_save_message,
            'map_saved_map_id': self.map_save_map_id,
            'map_saved_map_revision': self.map_save_map_revision,
            'map_saved_at': self.map_saved_at,
            'slam_pose': self._slam_pose(),
            'amcl_fresh': (
                self.last_amcl_mono > 0.0
                and time.monotonic() - self.last_amcl_mono
                <= AMCL_FRESH_SECONDS),
            'initial_pose_sent_at': self.initial_pose_sent_at,
            'last_message': self.last_message,
        }
        self._snapshot_costs.append(time.perf_counter() - snapshot_started)
        snapshot['loop'] = self._cached_loop_stats(now_mono)
        return snapshot

    def spin_some(self, timeout_sec=0.05):
        """One executor step; the control tick runs as a timer callback."""

        executor = getattr(self, '_executor', None)
        if executor is None:
            if monitor.directory:
                from simple_follower_ros2.return_executor import TimedExecutor
                executor = TimedExecutor(self.return_timing)
            else:
                executor = SingleThreadedExecutor()
            executor.add_node(self)
            self._executor = executor
        if monitor.pending is not None:
            enabled, future = monitor.pending
            monitor.pending = None
            if future.set_running_or_notify_cancel():
                try:
                    if (self.state not in ('IDLE', 'DOCKED') or self.mission_id
                            or self.estop_active or self._web_teleop_claimed()
                            or getattr(self.docking, 'run', None) is not None):
                        raise RuntimeError('车辆控制中，请在空闲时切换监控')
                    timing = self.return_timing
                    if not enabled and timing and timing.requests.unfinished_tasks:
                        raise RuntimeError('返航证据仍在写入，请稍后切换')
                    if enabled and timing is None:
                        from simple_follower_ros2.return_timing import ReturnTiming
                        self.return_timing = ReturnTiming(monitor.directory)
                    elif not enabled and timing:
                        timing.stop.set()
                        self.return_timing = None
                    executor.set_timing(self.return_timing)
                    monitor.station_enabled = self.return_timing is not None
                    future.set_result(timing.thread if timing and not enabled else None)
                except Exception as error:
                    future.set_exception(error)
        before = self._cb_total
        ticks_before = self._tick_calls
        self._spin_calls += 1
        executor.spin_once(timeout_sec=timeout_sec)
        if (self._cb_total == before
                and getattr(self, '_tick_calls', 0) == ticks_before):
            self._spin_empty += 1

    def spin_once(self):
        """Compatibility entry used by the terminal client's main loop."""

        self.spin_some(0.05)

    def _control_tick(self):
        started = time.perf_counter()
        previous = getattr(self, '_return_previous_tick_start', None)
        self._return_tick_interval_ms = (started - previous) * 1000 if previous is not None else None
        self._return_previous_tick_start = started
        try:
            self._control_body()
        finally:
            self._note_tick(started)

    def _control_body(self):
        """One control step plus the 5 Hz status snapshot.

        Report 57 F1: the snapshot used to be published at the end of the step,
        so the two early returns below (estop latched, stop-confirmation hold)
        skipped it.  While an estop was latched /api/v1/status therefore kept
        returning the pre-estop snapshot: the page showed IDLE and its reset
        button (``disabled = !estop``) could never be pressed again.  Publish on
        every exit path instead, so a latched estop is visible to the operator.
        """

        try:
            self._control_step()
        finally:
            self._publish_status_snapshot()

    def _publish_status_snapshot(self):
        now_mono = time.monotonic()
        if self.status_hook is None or now_mono < self._next_status_mono:
            return
        self._next_status_mono = now_mono + self.status_period
        try:
            self.status_hook()
        except Exception as error:  # noqa: BLE001 - never break control
            self._warn(f'状态快照失败: {error}')

    def _control_step(self):
        if getattr(self, 'docking', None):
            self.docking.poll()
        self._process_commands()
        self._process_commands(normal_limit=0)
        self._process_web_teleop()

        if self.estop_active:
            self.pending_start = None
            self._publish_zero()
            return

        if self.state == 'STOPPING':
            self._tick_stop()
            return

        if self._stop_fault:
            self._publish_zero()
            return

        self._tick_conveyor()
        if self.state == 'CONVEYOR_TASK':
            if self._active_plc_handoff(self.mission_id):
                self._publish_zero()
                now = time.monotonic()
                if now - self._last_idle_eval >= 0.2:
                    self._last_idle_eval = now
                    self._localization_step()
            return

        self._poll_pending_start()
        self._spin_route()
        now_mono = time.monotonic()
        if (self.dock_mission is not None
                and self.state in ('DOCK_ALIGN', 'DOCK_WAIT', 'DOCKING',
                                   'RETURN', 'RETREAT_VISUAL',
                                   'RETURN_TURN')):
            self._dock_step()
            return
        if (self.state not in ACTIVE_MOTION_STATES
                and self.pending_start is None
                and now_mono - self._last_idle_eval >= 0.2):
            # Keep the shared health model warm so the readiness card and a
            # future start request see the same verdict, without querying at
            # control frequency while the robot is idle.
            self._last_idle_eval = now_mono
            self._localization_step()
        if self.state != 'FINE':
            return

        # Manual docking debug only.  A NAV_DOCK mission is driven by
        # ``_dock_step`` above and its touchdown is reported by the runtime
        # callback, never inferred from a global DOCKED state.
        if getattr(self, 'docking', None) and self.docking.tick():
            return

        marker_age = (self.get_clock().now() - self.last_marker_time).nanoseconds / 1e9
        if marker_age > self.fine_timeout_sec:
            reason = 'ArUco 标记连续丢失' if self.fine_marker_seen else '未检测到 ArUco 标记'
            self._publish_zero()
            self.state = 'IDLE'
            self.target_station = None
            self._reset_fine_tracking()
            self._warn(f'{reason}超过 {self.fine_timeout_sec:.1f}s，任务结束')
        elif self.marker_visible and marker_age > self.marker_timeout_sec:
            self.marker_visible = False
            self._publish_zero()
            self._warn('ArUco 标记丢失，已停止精停速度输出')

    def _shutdown_terminal(self, fatal):
        """Terminal mission state for shutdown, without faking a clean stop.

        ``stop_confirmed`` is always False here: this path publishes zero and
        exits, it does not run the stop hold long enough to prove the robot
        quiet.  A crash is reported as FAILED/CONTROLLER_FAULT with its
        original phase, never as an ordinary operator cancel.
        """

        stop = self._stop
        if fatal is not None:
            return {
                'state': 'FAILED',
                'message': f'控制器异常退出: {type(fatal).__name__}: {fatal}',
                'reason_code': 'CONTROLLER_FAULT',
                'phase': 'SHUTDOWN',
                'failure_phase': ((stop or {}).get('failure_phase')
                                  or (stop or {}).get('phase')
                                  or self.state),
                'trigger_code': ((stop or {}).get('trigger_code')
                                 or 'CONTROLLER_FAULT'),
                'stop_confirmed': False,
            }
        if stop is not None:
            # A stop was requested but not confirmed; keep its original cause
            # instead of replacing it with a generic "user closed the page".
            return {
                'state': ('FAILED' if stop['final_state'] == 'FAILED'
                          else 'CANCELED'),
                'message': (f'控制器关闭，停车未确认'
                            + (f': {stop["message"]}' if stop.get('message')
                               else '')),
                'reason_code': (stop.get('reason_code')
                                or 'CONTROLLER_SHUTDOWN'),
                'phase': 'SHUTDOWN',
                'failure_phase': (stop.get('failure_phase')
                                  or stop.get('phase') or 'STOPPING'),
                'trigger_code': (stop.get('trigger_code')
                                 or stop.get('reason_code')
                                 or 'CONTROLLER_SHUTDOWN'),
                'stop_confirmed': False,
            }
        return {
            'state': 'CANCELED',
            'message': '控制器关闭',
            'reason_code': 'CONTROLLER_SHUTDOWN',
            'phase': 'SHUTDOWN',
            'failure_phase': '',
            'trigger_code': '',
            'stop_confirmed': False,
        }

    def shutdown(self, reason='controller_shutdown', error=None):
        """Stop output and close evidence; idempotent.

        ``error`` is the exception that ended the run (if any).  Writing
        CANCELED/"控制器关闭" for a crash hid the real cause of the 14:34 and
        14:40 missions, so a fault is now persisted as FAILED/CONTROLLER_FAULT
        together with the phase it happened in and ``stop_confirmed=False``.
        """

        if self._shutdown_done:
            return
        self._shutdown_done = True
        if getattr(self, 'return_timing', None):
            self.return_timing.stop.set()
        fatal = error if error is not None else self._fatal_error
        terminal = self._shutdown_terminal(fatal)
        self.running = False
        self.goal_generations.invalidate()
        if self.web_teleop_manager is not None:
            self.web_teleop_manager.revoke('controller_shutdown')
        if self.pilot is not None:
            self.pilot.cancel()
        if self.mission_id is not None:
            self._finish_mission(
                terminal['state'], terminal['message'],
                reason_code=terminal['reason_code'],
                phase=terminal['phase'],
                failure_phase=terminal['failure_phase'],
                trigger_code=terminal['trigger_code'],
                stop_confirmed=terminal['stop_confirmed'])
        self._clear_route()
        if fatal is not None:
            self._last_failure = {
                'mission_id': None,
                'reason_code': terminal['reason_code'],
                'failure_phase': terminal['failure_phase'],
                'trigger_code': terminal['trigger_code'],
                'stop_confirmed': False,
                'at': time.time(),
            }
            self._error(terminal['message'])
        self._stop = None
        self._shutdown_info = {
            'reason': reason,
            'fatal': (None if fatal is None
                      else f'{type(fatal).__name__}: {fatal}'),
            'mission_state': terminal['state'],
            'stop_confirmed': False,
            'phase': terminal['failure_phase'],
        }
        self._publish_zero()
        self._request_goal_cancel()
        self._stop_trace()
        self._shutdown_executor()

    def _shutdown_executor(self):
        executor = getattr(self, '_executor', None)
        if executor is None:
            return
        try:
            executor.remove_node(self)
        except Exception:  # noqa: BLE001 - already gone
            pass
        try:
            executor.shutdown()
        except Exception:  # noqa: BLE001
            pass
        self._executor = None

    def _stop_trace(self):
        """Close the evidence run with the loop budget, never blocking motion."""

        writer = self._trace
        self._trace = None
        if writer is None:
            return
        try:
            scan_silence = self._scan_fresh(time.monotonic())[1]
            summary = {
                'state': self.state,
                'loop': self.loop_stats(),
                'localization': self.loc_tracker.snapshot(),
                # ``inf`` is not valid JSON; a missing scan is ``null`` here.
                'scan_age_s': (None if not math.isfinite(scan_silence)
                               else round(scan_silence, 4)),
                'odom_age_s': (None if self._odom_mono <= 0.0
                               else round(time.monotonic() - self._odom_mono, 4)),
                # P0: how the process ended and whether the recorder itself
                # had faults, instead of only "shutdown".
                'shutdown': dict(self._shutdown_info),
                'trace_failures': self._trace_failures,
                'trace_last_error': self._trace_last_error,
            }
            writer.record('shutdown', **summary)
            writer.stop(summary)
            self._info(f'取证结束: {writer.summary()["directory"]}')
        except Exception as error:  # noqa: BLE001 - shutdown must not raise
            self._warn(f'取证收尾失败: {error}')


def main():
    rclpy.init()
    node = StationController(enable_keyboard=True)
    signal.signal(signal.SIGINT, lambda _signal, _frame: node.shutdown())
    fatal = None
    try:
        while node.running:
            node.spin_some(0.1)
    except KeyboardInterrupt:
        pass
    except BaseException as error:  # noqa: BLE001 - report, do not fake success
        fatal = error
        raise
    finally:
        node.shutdown(error=fatal)
    node.destroy_node()
    rclpy.shutdown()
    print('已安全退出')


if __name__ == '__main__':
    main()
