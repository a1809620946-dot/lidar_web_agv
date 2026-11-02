"""ROS-thread adapter for workbench docking commissioning.

The HTTP server only submits commands. This object is owned by StationController.
The optional detector child never owns or publishes vehicle velocity.
"""

import json
import math
import os
import signal
import subprocess
import time

from geometry_msgs.msg import Twist
from rcl_interfaces.srv import GetParameters
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, CompressedImage

from simple_follower_ros2.docking_debug import DockingRun, validate_config
from simple_follower_ros2.waypoint_pilot import scan_has_obstacle


MESSAGES = {
    'waiting': '等待新鲜标签或传感器数据，保持停车',
    'approaching': '低速逼近中', 'settling': '误差达标，正在保持验证',
    'docked': '调试精停完成（尚未验证输送带机械对接精度）',
    'too_close': '标签距离过近，停止；本阶段不自动倒车',
    'alignment_required': '已到目标距离但横向或角度未达标，请退出后重新对准',
    'outside_entry': '偏差超出调试入口范围，请先重新对准',
    'lost': '有效标签或传感器持续丢失，已退出',
    'timeout': '达到单次测试最长时间，已退出',
}


class DockingRuntime:
    def __init__(self, node, settings, preview):
        self.node, self.settings, self.preview = node, settings, preview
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
        self.message = '仅观察；点击开始测试才会运动'
        self.phase = 'idle'
        self.params = node.create_client(GetParameters, '/aruco_single/get_parameters')
        self.names = ['marker_id', 'marker_size', 'reference_frame',
                      'camera_frame', 'image_is_rectified']
        self.info_sub = node.create_subscription(CameraInfo,
            '/camera/color/camera_info', self.camera_cb, qos_profile_sensor_data)
        self.image_sub = node.create_subscription(CompressedImage,
            '/camera/color/image_raw/compressed', self.image_cb, qos_profile_sensor_data)

    def source_age(self, stamp):
        timestamp = stamp.sec + stamp.nanosec / 1e9
        return self.node.get_clock().now().nanoseconds / 1e9 - timestamp

    def camera_cb(self, msg):
        if not 0 <= self.source_age(msg.header.stamp) <= 1.:
            return
        self.camera = {'frame': msg.header.frame_id, 'width': msg.width,
                       'height': msg.height, 'calibrated': bool(msg.k[0] > 0),
                       'distortion_nonzero': any(abs(v) > 1e-8 for v in msg.d)}
        self.camera_time = time.monotonic()

    def image_cb(self, msg):
        self.preview.update(msg.data, self.source_age(msg.header.stamp))

    def observe(self, msg):
        age = self.source_age(msg.header.stamp)
        stamp = msg.header.stamp.sec * 1000000000 + msg.header.stamp.nanosec
        # Reject replay/future/invalid observations, including while stationary.
        if (not 0 <= age <= .5 or (self.sample and stamp <= self.sample['stamp'])
                or msg.action != 0):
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
        self.sample = {'stamp': stamp, 'received': time.monotonic() - age,
                       'distance': p.z, 'lateral': p.x,
                       'yaw_deg': math.degrees(math.atan2(nx, -nz)),
                       'frame': msg.header.frame_id, 'size': msg.scale.x}

    def poll(self):
        now = time.monotonic()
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
                self.detector = dict(zip(self.names, [values[0].integer_value,
                    values[1].double_value, values[2].string_value,
                    values[3].string_value, values[4].bool_value]))
                self.detector_time = now
            except Exception:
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

    def observation(self):
        if self.sample is None:
            return None
        return {**self.sample, 'age': max(0., time.monotonic() - self.sample['received'])}

    def blocked_reason(self):
        n, now = self.node, time.monotonic()
        s = self.settings.snapshot()
        c, d = s['config'], self.detector
        if s['error']:
            return s['error']
        if n.estop_active or n._web_teleop_claimed():
            return '急停或手动驾驶占用'
        if n.nav_client.server_is_ready():
            return '独立调试要求先停止 NAV2，避免其他速度源'
        if n.count_publishers('/odom') == 0:
            return '底盘未就绪'
        if n.count_publishers('/aruco_single/marker') != 1:
            return '需要且只能有一个 ArUco 检测发布者'
        if self.child is None or self.child.poll() is not None or self.stopping:
            return '调试测试需要由本页启动标签识别；外部检测器可观察但不能用于本页测试'
        if (not self.child_config or any(self.child_config[k] != c[k]
                for k in ('marker_id', 'marker_size'))):
            return 'ID／尺寸变更后需要停止并重新启动标签识别'
        if now - self.camera_time > 2. or not self.camera.get('calibrated'):
            return '相机内参未就绪或已过期'
        if now - self.detector_time > 5.:
            return '等待检测器实际参数'
        if d.get('marker_id') != c['marker_id'] or abs(d.get('marker_size', 0) - c['marker_size']) > 1e-6:
            return '标签 ID／尺寸与检测器不一致，请停止识别后按已保存参数重启'
        sample = self.observation()
        if not sample or sample['age'] > c['lost_timeout']:
            return '未看到新鲜的目标标签'
        if (sample['frame'] != self.camera.get('frame')
                or d.get('reference_frame') not in ('', sample['frame'])
                or d.get('camera_frame') != sample['frame']):
            return '检测器坐标系与相机光学坐标系不一致'
        if abs(sample['size'] - c['marker_size']) > 1e-6:
            return '标签消息尺寸不匹配'
        if n.last_scan is None or now - n.last_scan_mono > .75:
            return '雷达数据未就绪或已过期'
        scan = n.last_scan
        if scan_has_obstacle(scan.ranges, scan.angle_min, scan.angle_increment,
                scan.range_min, scan.range_max, driving=True,
                drive_distance=c['front_stop_distance'], rotate_distance=.25,
                forward_half_angle=math.radians(40)):
            return '雷达前方停车范围内有障碍物'
        return ''

    def snapshot(self):
        sample = self.observation()
        if sample:
            sample['age'] = min(60., round(sample['age'], 2))
        return {**self.settings.snapshot(), 'sample': sample,
                'updated_at': int(time.time()),
                'camera': self.camera, 'camera_fresh': time.monotonic() - self.camera_time < 2.,
                'detector': self.detector, 'detector_fresh': time.monotonic() - self.detector_time < 5.,
                'detector_owned': self.child is not None,
                'detector_stopping': bool(self.stopping),
                'phase': self.phase, 'message': self.message,
                'start_blocked': self.blocked_reason(),
                'active': self.run is not None}

    def command(self, action, value):
        n = self.node
        idle = n.state in ('IDLE', 'DOCKED') and not n._web_teleop_claimed()
        if action == 'docking_config':
            request = json.loads(value)
            try:
                if not idle:
                    raise ValueError('车辆忙碌，参数未应用')
                self.settings.save(request['config'], request['request_id'])
                self.message = '参数已保存；ID／尺寸变更后需要重启识别'
            except (ValueError, OSError) as error:
                self.settings.reject(request['request_id'], str(error))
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
            except (OSError, ValueError) as error:
                self.message = str(error)
                n._warn(self.message)
        elif action == 'docking_start':
            block = self.blocked_reason()
            if value != self.settings.snapshot()['revision']:
                block = '参数版本已变更，请刷新后确认'
            if block:
                self.message = block
                n._warn(block)
                return
            if n._enter_fine():
                self.run = DockingRun(self.settings.snapshot()['config'], time.monotonic())
                self.phase, self.message = 'waiting', MESSAGES['waiting']

    def start_detector(self):
        if self.child is not None:
            raise ValueError('调试识别已启动；修改 ID／尺寸后请先停止再启动')
        if self.node.count_publishers('/aruco_single/marker') or self.params.service_is_ready():
            raise ValueError('已有外部检测器；请先停止它，避免重复识别节点')
        if time.monotonic() - self.camera_time > 2. or not self.camera.get('calibrated'):
            raise ValueError('请先启动相机，并等待有效内参')
        c = validate_config(self.settings.snapshot()['config'])
        frame = self.camera['frame']
        command = ['ros2', 'run', 'aruco_ros', 'single', '--ros-args',
                   '-r', '__node:=aruco_single',
                   '-r', '/image:=/camera/color/image_raw',
                   '-r', '/camera_info:=/camera/color/camera_info']
        params = {'marker_id': c['marker_id'], 'marker_size': c['marker_size'],
                  'camera_frame': frame, 'reference_frame': frame,
                  'marker_frame': 'aruco_marker_frame', 'image_is_rectified': 'true'}
        for key, val in params.items():
            command.extend(['-p', f'{key}:={val}'])
        self.child = subprocess.Popen(command, stdin=subprocess.DEVNULL,
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True)
        self.child_config, self.stopping = c, 0.
        self.sample, self.detector_time = None, 0.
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
            self.run = None
            self.phase, self.message = 'canceled', '调试已停止'

    def tick(self):
        if self.run is None:
            return False
        phase, v, w = self.run.step(self.observation(), time.monotonic(),
                                    ready=not self.blocked_reason())
        self.phase = phase
        self.message = MESSAGES[phase]
        cmd = Twist()
        cmd.linear.x, cmd.angular.z = v, w
        # P3: the station controller owns the single velocity exit, so the
        # estop/owned checks apply here too.  Older test doubles without that
        # method fall back to the bare publisher.
        publish = getattr(self.node, 'publish_motion', None)
        if publish is not None:
            publish(cmd)
        else:
            self.node.cmd_pub.publish(cmd)
        if phase in ('docked', 'too_close', 'alignment_required', 'outside_entry', 'lost', 'timeout'):
            self.node.state = 'DOCKED' if phase == 'docked' else 'IDLE'
            self.node.target_station = None
            self.run = None
            self.node._info(self.message)
        return True

    def close(self):
        self.cancel()
        if self.child is not None and self.child.poll() is None:
            self.stop_detector()
            try:
                self.child.wait(timeout=3.)
            except subprocess.TimeoutExpired:
                os.killpg(self.child.pid, signal.SIGKILL)
                self.child.wait(timeout=2.)
