#!/usr/bin/env python3
"""S100 station controller shared by terminal and web clients.

站点坐标不再写死在代码里：默认从
`~/wheeltec_ros2/src/wheeltec_robot_nav2/routes/stations.yaml` 读取
（用 `station_teach` 在新地图上标定生成）。文件缺失时回退到旧场地内置表，
保证升级期间 station-web 不会因为找不到配置而起不来。
"""

import math
import os
import queue
import signal
import threading
import time

import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from nav2_msgs.action import NavigateToPose
from nav2_msgs.srv import SaveMap
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import Imu, LaserScan
from std_msgs.msg import Bool
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener
from visualization_msgs.msg import Marker

from simple_follower_ros2.imu_bias import BiasHealthMonitor
from simple_follower_ros2.teleop import TeleopVelocityController
from simple_follower_ros2.topology import hash_route_payload
from simple_follower_ros2.waypoint_pilot import (
    ROUTE_NAME_PATTERN,
    PilotState,
    Pose2D,
    RouteData,
    RouteError,
    Waypoint,
    WaypointPilot,
    load_route,
    resolve_route_file,
    scan_has_obstacle,
)
from simple_follower_ros2.web_backend.lifecycle import GenerationCounter


STATIONS_FILE = os.path.expanduser(
    '~/wheeltec_ros2/src/wheeltec_robot_nav2/routes/stations.yaml')
ROUTES_DIR = os.path.dirname(STATIONS_FILE)

# 旧场地（2026-07）内置表，仅在没有 stations.yaml 时兜底
LEGACY_STATIONS = {
    'a': {'x': -0.661, 'y': 6.021, 'oz': 0.678, 'ow': 0.735},
    'b': {'x': 0.346, 'y': 6.231, 'oz': -0.040, 'ow': 0.999},
    'c': {'x': -1.637, 'y': 6.583, 'oz': 0.997, 'ow': 0.077},
}


def yaw_to_quaternion(yaw):
    return math.sin(yaw / 2.0), math.cos(yaw / 2.0)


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
# A localization restart leaves AMCL without a pose for a few seconds; a start
# request waits this long for map -> base_footprint instead of failing once.
POSE_WAIT_SECONDS = 6.0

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
        self.declare_parameter('stations_file', STATIONS_FILE)
        self.declare_parameter('dock_mode', '')      # 空 = 用 yaml 里的全局值
        self.declare_parameter('dock_distance', 0.0)  # 0 = 用 yaml 里的全局值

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
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', QoSProfile(depth=10))
        self.aruco_sub = self.create_subscription(
            Marker, ARUCO_MARKER_TOPIC, self.aruco_cb, QoSProfile(depth=1))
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
        self.route = None
        self.pilot = None
        self.route_name = None
        self.route_phase = None
        self.route_index = 0
        self.route_point_count = 0
        self.route_last_pose_mono = 0.0
        self.route_blocked = False
        self.last_scan = None
        self.last_scan_mono = 0.0
        self.last_amcl_mono = 0.0
        self.initial_pose_sent_at = 0.0
        self.mission_id = None
        self.site_store = None
        self.pending_start = None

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
        self.cmd_pub.publish(twist)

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
        if self.command_bus is not None:
            return [
                (item.action, item.value)
                for item in self.command_bus.drain(normal_limit)
            ]
        if normal_limit == 0:
            return []
        limit = (LEGACY_COMMAND_TICK_LIMIT if normal_limit is None
                 else normal_limit)
        batch = []
        for _index in range(limit):
            try:
                batch.append(self.command_queue.get_nowait())
            except queue.Empty:
                break
        return batch

    def _process_commands(self, normal_limit=None):
        for action, value in self._next_command_batch(normal_limit):
            if action == 'navigate':
                self.start_nav(value)
            elif action == 'route':
                self.start_route(value)
            elif action == 'fine':
                if self.estop_active:
                    self._warn('急停锁定中，不能进入精停')
                elif self.state in ('COARSE', 'FINE', 'CANCELING'):
                    self._warn(f'当前状态为 {self.state}，不能进入精停')
                else:
                    self._info('跳过粗导航，直接切精停')
                    self._enter_fine()
            elif action == 'cancel':
                self.cancel_current_task()
            elif action == 'estop':
                self.emergency_stop()
            elif action == 'reset_estop':
                self.reset_emergency_stop()
            elif action == 'mission':
                self.start_mission(value)
            elif action == 'initial_pose':
                self.set_initial_pose(value)
            elif action == 'save_map':
                self.save_map(value)
            elif action == 'mapping_started':
                self.reset_map_session()

    def start_nav(self, name):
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
        if self.state in ('COARSE', 'FINE', 'CANCELING'):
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

    def _lookup_pose(self, timeout=0.0):
        transform = self.tf_buffer.lookup_transform(
            'map', 'base_footprint', Time(),
            timeout=Duration(seconds=timeout))
        translation = transform.transform.translation
        rotation = transform.transform.rotation
        yaw = math.atan2(
            2.0 * (rotation.w * rotation.z + rotation.x * rotation.y),
            1.0 - 2.0 * (rotation.y ** 2 + rotation.z ** 2))
        pose = Pose2D(float(translation.x), float(translation.y), float(yaw))
        return pose, transform.header.stamp

    def _try_lookup_pose(self):
        """Return (pose, error).  Never raises into the control loop."""
        try:
            pose, _stamp = self._lookup_pose()
        except Exception as error:
            return None, str(error)
        return pose, None

    def _queue_start(self, kind, route, mission_id=None):
        """Accept a start request and wait (across ticks) for a live map pose.

        Right after a localization restart AMCL has no pose yet, and the TF
        buffer can still hold the previous AMCL's ``map -> odom_combined``
        chain.  A single lookup then fails with tf2's "extrapolation into the
        past" text, which is useless to the operator.  Waiting a few ticks lets
        the fresh AMCL settle, and the timeout message says what to do instead.
        """
        self.pending_start = {
            'kind': kind,
            'route': route,
            'mission_id': mission_id,
            'deadline': time.monotonic() + POSE_WAIT_SECONDS,
        }
        self._info(
            f'{kind == "mission" and "任务" or "路线"}已接受，'
            f'等待 map 定位就绪（最多 {POSE_WAIT_SECONDS:.0f}s）…')
        self._poll_pending_start()

    def _poll_pending_start(self):
        pending = self.pending_start
        if pending is None:
            return
        if self.estop_active or self._web_teleop_claimed():
            self._drop_pending_start('启动被中断（急停或手动驾驶占用）')
            return
        if self.state in ('COARSE', 'FINE', 'CANCELING'):
            return
        now_mono = time.monotonic()
        health = self.imu_health.snapshot(now_mono)
        if not health.task_healthy:
            if now_mono >= pending['deadline']:
                self._drop_pending_start(
                    'IMU 去偏数据未就绪，任务未启动。请保持车辆静止并执行 '
                    'IMU 校准（/imu_bias/calibrate），或检查 imu_bias_filter。'
                    f' [{self.imu_health.describe(now_mono)}]')
            return
        pose, error = self._try_lookup_pose()
        if pose is None:
            if time.monotonic() >= pending['deadline']:
                self._drop_pending_start(
                    '定位还没就绪（map→base_footprint 不可用）。'
                    '请在拓扑页重新「设置初始位姿」，等出现 AMCL 位姿后再启动。'
                    f' [TF: {error}]')
            return
        self.pending_start = None
        route = pending['route']
        first = route.points[0]
        distance = math.hypot(first.x - pose.x, first.y - pose.y)
        if distance > MISSION_START_TOLERANCE:
            message = (f'车辆距起点 {distance:.2f}m 超过 '
                       f'{MISSION_START_TOLERANCE:.2f}m 容差')
            self._warn(f'任务未启动，{message}')
            self._fail_pending_mission(pending, message)
            return
        if pending['kind'] == 'mission':
            if not self._start_route_data(
                    route, source_label='拓扑任务',
                    mission_id=pending['mission_id']):
                self._fail_pending_mission(pending, '路线启动失败')
                return
            try:
                self.site_store.update_mission_state(
                    pending['mission_id'], 'RUNNING',
                    actor='station_controller')
            except Exception as error:
                self._warn(f'任务已启动但状态写回失败: {error}')
            return
        self._start_route_data(route, source_label='路径点导航')

    def _drop_pending_start(self, message):
        pending = self.pending_start
        self.pending_start = None
        self._warn(message)
        if pending is not None:
            self._fail_pending_mission(pending, message)

    def _fail_pending_mission(self, pending, message):
        self._set_pending_mission_state(pending, 'FAILED', message)

    def _set_pending_mission_state(self, pending, state, message):
        mission_id = pending.get('mission_id')
        if not mission_id or self.site_store is None:
            return
        try:
            self.site_store.update_mission_state(
                str(mission_id), state,
                actor='station_controller', message=message)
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
        self.last_scan = message
        self.last_scan_mono = time.monotonic()

    def amcl_cb(self, _message):
        self.last_amcl_mono = time.monotonic()

    def imu_bias_cb(self, message):
        self.imu_health.on_heartbeat(
            bool(message.data), time.monotonic())

    def imu_data_cb(self, _message):
        self.imu_health.on_imu(time.monotonic())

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
        if scan is None or time.monotonic() - self.last_scan_mono > 0.75:
            return True, '雷达数据不可用或已过期'
        driving = self.pilot is not None and self.pilot.state == PilotState.DRIVE
        if scan_has_obstacle(
                scan.ranges, scan.angle_min, scan.angle_increment,
                scan.range_min, scan.range_max, driving):
            reason = '前向障碍物进入保护距离' if driving else '周身障碍物影响原地旋转'
            return True, reason
        return False, ''

    def start_route(self, name):
        if self.estop_active:
            self._warn('急停锁定中，请先复位')
            return False
        if self._web_teleop_claimed():
            self._warn('手动驾驶占用控制权，不能启动路线')
            return False
        if self.state in ('COARSE', 'FINE', 'CANCELING'):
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

    def start_mission(self, mission_id):
        if self.estop_active:
            self._warn('急停锁定中，请先复位')
            return False
        if self._web_teleop_claimed():
            self._warn('手动驾驶占用控制权，不能启动任务')
            return False
        if self.state in ('COARSE', 'FINE', 'CANCELING'):
            self._warn(f'当前状态为 {self.state}，请先取消或等待任务结束')
            return False
        if self.last_scan is None or time.monotonic() - self.last_scan_mono > 0.75:
            self._warn('任务未启动，雷达数据不可用或已过期')
            return False
        if self.site_store is None:
            self._warn('任务未启动，数据存储未就绪')
            return False
        try:
            mission = self.site_store.get_mission(str(mission_id))
        except Exception as error:
            self._warn(f'任务未启动，读取任务失败: {error}')
            return False
        if mission.get('state') != 'ACCEPTED':
            self._warn(f'任务状态为 {mission.get("state")}，不能启动')
            return False
        active = self.site_store.active_map()
        if active is None or (
                mission['map_id'] != active['id']
                or mission['map_revision'] != active['revision']):
            self._warn('任务地图与活动地图不一致')
            return False
        try:
            graph = self.site_store.get_graph(
                active['id'], active['revision'])
            if graph.graph_revision != mission['graph_revision']:
                self._warn('任务图 revision 已过期，请重新规划')
                return False
            route_data = mission.get('route') or {}
            if hash_route_payload(route_data) != mission.get('route_hash'):
                raise ValueError('任务路线 hash 不一致')
            points = tuple(
                Waypoint(
                    float(item['x']),
                    float(item['y']),
                    (float(item['yaw'])
                     if item.get('yaw') is not None else None),
                )
                for item in route_data.get('points', [])
            )
            if len(points) < 2:
                raise ValueError('任务至少需要两个路径点')
            route = RouteData(
                name=str(mission_id),
                points=points,
                station=mission.get('goal_node'),
                dock=route_data.get('dock') or 'aruco',
                dock_distance=route_data.get('dock_distance'),
            )
        except (KeyError, TypeError, ValueError) as error:
            self._warn(f'任务快照无效: {error}')
            return False

        self._queue_start('mission', route, mission_id=str(mission_id))
        return True

    def _start_route_data(self, route, source_label='路径点导航',
                          mission_id=None):
        self._reset_fine_tracking()
        self.goal_generations.invalidate()
        self.mission_id = mission_id
        self.route = route
        self.pilot = WaypointPilot(route.points)
        self.route_name = route.name
        self.route_phase = PilotState.ALIGN.value
        self.route_index = 0
        self.route_point_count = len(route.points)
        self.route_last_pose_mono = time.monotonic()
        self.route_blocked = False
        self.target_station = route.station or route.name
        station = self._route_station()
        self.dock_distance = self.effective_dock_distance(station)
        self.state = 'COARSE'
        self._info(
            f'{source_label} -> {route.name}，{len(route.points)} 点，'
            f'逐段原地对准后直行，到站模式={self.effective_dock_mode(station)}')
        return True

    def _clear_route(self):
        self.route = None
        self.pilot = None
        self.route_name = None
        self.route_phase = None
        self.route_index = 0
        self.route_point_count = 0
        self.route_last_pose_mono = 0.0
        self.route_blocked = False
        self.mission_id = None

    def _finish_mission(self, state, message=None):
        mission_id = self.mission_id
        self.mission_id = None
        if mission_id is None or self.site_store is None:
            return
        try:
            self.site_store.update_mission_state(
                mission_id, state, actor='station_controller',
                message=message)
        except Exception as error:
            self._warn(f'任务状态写回失败: {error}')

    def _abort_route(self, message):
        if self.pilot is not None and self.pilot.active:
            self.pilot.cancel()
        self._finish_mission('FAILED', message)
        self.cmd_pub.publish(Twist())
        self._clear_route()
        self.state = 'ESTOP' if self.estop_active else 'IDLE'
        if not self.estop_active:
            self.target_station = None
        self._warn(message)

    def _complete_coarse(self, station):
        mode = self.effective_dock_mode(station) if station else 'aruco'
        if mode == 'nav':
            self.state = 'DOCKED'
            self._info('粗导航完成：本站按 nav 模式直接到站，不做视觉精停')
        else:
            self._info('粗导航完成，切换视觉精停')
            self._enter_fine()

    def _spin_route(self):
        if self.pilot is None or not self.pilot.active or self.state != 'COARSE':
            return
        now_mono = time.monotonic()
        health = self.imu_health.snapshot(now_mono)
        if not health.task_healthy:
            self.cmd_pub.publish(Twist())
            self._abort_route(
                '路线停止，IMU 去偏数据失效: '
                f'{self.imu_health.describe(now_mono)}')
            return
        try:
            pose, stamp = self._lookup_pose()
            now = self.get_clock().now().to_msg()
            stamp_age = ((now.sec - stamp.sec)
                         + (now.nanosec - stamp.nanosec) / 1e9)
            if stamp_age > 0.75 or stamp_age < -0.25:
                raise RuntimeError(f'定位时间戳异常: {stamp_age:.3f}s')
        except Exception as error:
            self.cmd_pub.publish(Twist())
            if now_mono - self.route_last_pose_mono > 0.5:
                self._abort_route(f'路线停止，定位丢失或过期: {error}')
            return

        blocked, reason = self._route_scan_blocked()
        if blocked:
            self.cmd_pub.publish(Twist())
            self.route_phase = 'BLOCKED'
            if not self.route_blocked:
                self._warn(f'路线暂停: {reason}')
            self.route_blocked = True
            return
        if self.route_blocked:
            self._info('障碍物保护解除，继续路径点任务')
        self.route_blocked = False
        self.route_last_pose_mono = now_mono
        output = self.pilot.update(pose, now_mono)
        self.route_phase = output.state.value
        self.route_index = output.point_index
        twist = Twist()
        twist.linear.x = output.linear
        twist.angular.z = output.angular
        self.cmd_pub.publish(twist)
        if output.event and output.message:
            self._info(output.message)

        if output.state == PilotState.SUCCEEDED:
            station = self._route_station()
            self._finish_mission('SUCCEEDED')
            self._clear_route()
            self._complete_coarse(station)
        elif output.state in (PilotState.FAILED, PilotState.CANCELED):
            message = output.message or '路线已取消'
            terminal = ('CANCELED' if output.state == PilotState.CANCELED
                        else 'FAILED')
            self._finish_mission(terminal, message)
            self._clear_route()
            self.state = 'IDLE'
            self.target_station = None
            self._warn(message)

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
            self._complete_coarse(station)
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

    def cancel_current_task(self):
        self.cmd_pub.publish(Twist())
        self._reset_fine_tracking()
        if self.pending_start is not None:
            pending = self.pending_start
            self.pending_start = None
            self._set_pending_mission_state(pending, 'CANCELED', '等待定位期间被取消')
            self._info('已取消等待中的启动请求')
            return
        route_active = self.pilot is not None
        if route_active:
            self.pilot.cancel()
            self._finish_mission('CANCELED', '任务已取消')
            self._clear_route()

        if self.estop_active:
            self._request_goal_cancel()
            self.state = 'ESTOP'
            self._warn('任务已取消，急停保持锁定')
            return
        if route_active:
            self.state = 'IDLE'
            self.target_station = None
            self._info('路径点任务已取消')
            return

        if self.state == 'COARSE':
            self.state = 'CANCELING'
            self._request_goal_cancel()
            self._info('正在取消导航任务')
            return

        self.state = 'IDLE'
        self.target_station = None
        self._info('当前任务已取消')

    def emergency_stop(self):
        self.goal_generations.invalidate()
        if self.web_teleop_manager is not None:
            self.web_teleop_manager.revoke('estop_active')
        if self.pending_start is not None:
            pending = self.pending_start
            self.pending_start = None
            self._set_pending_mission_state(pending, 'FAILED', '急停触发')
        if self.pilot is not None:
            self.pilot.cancel()
            self._finish_mission('FAILED', '急停触发')
            self._clear_route()
        self.estop_active = True
        self.state = 'ESTOP'
        self.cmd_pub.publish(Twist())
        self._request_goal_cancel()
        self._reset_fine_tracking()
        self._warn('急停已触发，车辆保持停止')

    def reset_emergency_stop(self):
        if not self.estop_active:
            self._info('急停未锁定')
            return
        self.goal_generations.invalidate()
        self.estop_active = False
        self.state = 'IDLE'
        self.target_station = None
        self.cmd_pub.publish(Twist())
        self._info('急停已复位，可以接收新任务')

    def _reset_fine_tracking(self):
        self.marker_distance = 0.0
        self.marker_y = 0.0
        self.marker_visible = False
        self.fine_marker_seen = False
        self.dock_stable_count = 0
        self.last_marker_time = self.get_clock().now()

    def _enter_fine(self):
        if self.estop_active:
            return False
        if self._web_teleop_claimed():
            self._warn('手动驾驶占用控制权，不能进入精停')
            return False
        camera_available, aruco_available = self._vision_readiness()
        if not camera_available:
            self.state = 'IDLE'
            self.target_station = None
            self.cmd_pub.publish(Twist())
            self._error(
                f'视觉精停未启动：相机图像话题 {CAMERA_IMAGE_TOPIC} 未就绪')
            return False
        if not aruco_available:
            self.state = 'IDLE'
            self.target_station = None
            self.cmd_pub.publish(Twist())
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
        if self.state != 'FINE' or self.estop_active:
            return

        self.marker_y = message.pose.position.x
        self.marker_distance = message.pose.position.z
        self.last_marker_time = self.get_clock().now()
        self.marker_visible = True
        self.fine_marker_seen = True

        twist = Twist()
        distance_valid = np.isfinite(self.marker_distance) and self.marker_distance > 0.0
        distance_reached = (
            distance_valid
            and self.marker_distance <= self.dock_distance + DOCK_DISTANCE_TOLERANCE
        )

        if distance_reached:
            self.dock_stable_count += 1
            self.cmd_pub.publish(twist)
            if self.dock_stable_count >= DOCK_STABLE_FRAMES:
                self.state = 'DOCKED'
                self._info(
                    f'到站: 距离={self.marker_distance:.3f}m, '
                    f'横向误差={self.marker_y:.3f}m')
            return

        self.dock_stable_count = 0
        if not distance_valid:
            self.cmd_pub.publish(twist)
            return

        distance_error = self.marker_distance - self.dock_distance
        linear_speed = max(distance_error * LINEAR_GAIN, MIN_LINEAR)
        twist.linear.x = np.clip(linear_speed, 0.0, MAX_LINEAR)
        twist.angular.z = np.clip(
            -self.marker_y * ANGULAR_GAIN, -MAX_ANGULAR, MAX_ANGULAR)
        self.cmd_pub.publish(twist)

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

    def status_snapshot(self):
        marker_age = (self.get_clock().now() - self.last_marker_time).nanoseconds / 1e9
        camera_available, aruco_available = self._vision_readiness()
        try:
            base_available = self.count_publishers('/odom') > 0
            lidar_available = self.count_publishers('/scan') > 0
            map_available = self.count_publishers('/map') > 0
            amcl_available = self.count_publishers('/amcl_pose') > 0
            cmd_vel_publishers = self.count_publishers('/cmd_vel')
        except Exception:
            base_available = False
            lidar_available = False
            map_available = False
            amcl_available = False
            cmd_vel_publishers = 0
        try:
            nav_available = self.nav_client.server_is_ready()
        except Exception:
            nav_available = False
        imu_health = self.imu_health.snapshot()

        return {
            'state': self.state,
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
            'cmd_vel_publishers': cmd_vel_publishers,
            'camera_available': camera_available,
            'aruco_available': aruco_available,
            'imu_bias_ready': imu_health.ready,
            'imu_bias_fresh': imu_health.heartbeat_fresh,
            'imu_data_fresh': imu_health.imu_fresh,
            'teleop_output_enabled': bool(
                self.web_teleop_manager
                and self.web_teleop_manager.output_enabled),
            'teleop_claimed': self._web_teleop_claimed(),
            'route_name': self.route_name,
            'route_phase': self.route_phase,
            'route_index': self.route_index,
            'route_point_count': self.route_point_count,
            'route_active': self.pilot is not None and self.pilot.active,
            'route_blocked': self.route_blocked,
            'mission_id': self.mission_id,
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

    def spin_once(self):
        self._process_commands()
        rclpy.spin_once(self, timeout_sec=0.1)
        self._process_commands(normal_limit=0)
        self._process_web_teleop()

        if self.estop_active:
            self.pending_start = None
            self.cmd_pub.publish(Twist())
            return

        self._poll_pending_start()
        self._spin_route()
        if self.state != 'FINE':
            return

        marker_age = (self.get_clock().now() - self.last_marker_time).nanoseconds / 1e9
        if marker_age > self.fine_timeout_sec:
            reason = 'ArUco 标记连续丢失' if self.fine_marker_seen else '未检测到 ArUco 标记'
            self.cmd_pub.publish(Twist())
            self.state = 'IDLE'
            self.target_station = None
            self._reset_fine_tracking()
            self._warn(f'{reason}超过 {self.fine_timeout_sec:.1f}s，任务结束')
        elif self.marker_visible and marker_age > self.marker_timeout_sec:
            self.marker_visible = False
            self.cmd_pub.publish(Twist())
            self._warn('ArUco 标记丢失，已停止精停速度输出')

    def shutdown(self):
        self.running = False
        self.goal_generations.invalidate()
        if self.web_teleop_manager is not None:
            self.web_teleop_manager.revoke('controller_shutdown')
        if self.pilot is not None:
            self.pilot.cancel()
            self._finish_mission('CANCELED', '控制器关闭')
            self._clear_route()
        self.cmd_pub.publish(Twist())
        self._request_goal_cancel()


def main():
    rclpy.init()
    node = StationController(enable_keyboard=True)
    signal.signal(signal.SIGINT, lambda _signal, _frame: node.shutdown())
    try:
        while node.running:
            node.spin_once()
    except KeyboardInterrupt:
        pass
    node.shutdown()
    node.destroy_node()
    rclpy.shutdown()
    print('已安全退出')


if __name__ == '__main__':
    main()
