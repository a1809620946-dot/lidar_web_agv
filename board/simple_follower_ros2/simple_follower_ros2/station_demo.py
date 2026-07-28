#!/usr/bin/env python3
"""S100 station controller shared by terminal and web clients."""

import queue
import signal
import threading

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import QoSProfile
from visualization_msgs.msg import Marker

from simple_follower_ros2.teleop import TeleopVelocityController


STATIONS = {
    'a': {'x': -0.661, 'y': 6.021, 'oz': 0.678, 'ow': 0.735},
    'b': {'x': 0.346, 'y': 6.231, 'oz': -0.040, 'ow': 0.999},
    'c': {'x': -1.637, 'y': 6.583, 'oz': 0.997, 'ow': 0.077},
}

DOCK_DISTANCE = 0.25
DOCK_DISTANCE_TOLERANCE = 0.02
DOCK_STABLE_FRAMES = 3
ANGULAR_GAIN = 0.5
LINEAR_GAIN = 0.3
MIN_LINEAR = 0.03
MAX_ANGULAR = 0.4
MAX_LINEAR = 0.15
CAMERA_IMAGE_TOPIC = '/camera/color/image_raw'
ARUCO_MARKER_TOPIC = '/aruco_single/marker'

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
        self.nav_client = ActionClient(self, NavigateToPose, '/navigate_to_pose')
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', QoSProfile(depth=10))
        self.aruco_sub = self.create_subscription(
            Marker, ARUCO_MARKER_TOPIC, self.aruco_cb, QoSProfile(depth=1))

        self.state = 'IDLE'
        self.target_station = None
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
        self.last_message = '控制器就绪'
        self.web_teleop_manager = None
        self.web_teleop_output = None

        if enable_keyboard:
            threading.Thread(target=self.keyboard_loop, daemon=True).start()
            self._info('控制器就绪，输入 a/b/c | x取消 | e急停 | r复位 | Ctrl-C退出')
        else:
            self._info('Web 控制器就绪')

    def _info(self, message):
        self.last_message = message
        self.get_logger().info(message)

    def _warn(self, message):
        self.last_message = message
        self.get_logger().warn(message)

    def _error(self, message):
        self.last_message = message
        self.get_logger().error(message)

    def enqueue_command(self, action, value=None):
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

            if command in STATIONS:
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

    def _process_commands(self):
        while True:
            try:
                action, value = self.command_queue.get_nowait()
            except queue.Empty:
                return

            if action == 'navigate':
                self.start_nav(value)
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

    def start_nav(self, name):
        if name not in STATIONS:
            self._warn(f'未知站点: {name}')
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

        station = STATIONS[name]
        self._reset_fine_tracking()
        self.target_station = name
        self.state = 'COARSE'
        self._info(
            f"粗导航 -> 站{name.upper()} ({station['x']:.2f},{station['y']:.2f})")

        if not self.nav_client.wait_for_server(timeout_sec=3.0):
            self._error('NAV2 未运行，目标未发送')
            self.state = 'IDLE'
            self.target_station = None
            return False

        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = station['x']
        goal.pose.pose.position.y = station['y']
        goal.pose.pose.orientation.z = station['oz']
        goal.pose.pose.orientation.w = station['ow']

        self.goal_request_future = self.nav_client.send_goal_async(goal)
        self.goal_request_future.add_done_callback(self._goal_cb)
        return True

    def _goal_cb(self, future):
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
        goal_handle.get_result_async().add_done_callback(self._result_cb)

        if self.estop_active or self.state == 'CANCELING':
            self._request_goal_cancel()
            return

        self._info('粗导航行驶中')

    def _result_cb(self, future):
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
            self._info('粗导航完成，切换视觉精停')
            self._enter_fine()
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

        if self.estop_active:
            self._request_goal_cancel()
            self.state = 'ESTOP'
            self._warn('任务已取消，急停保持锁定')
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
        if self.web_teleop_manager is not None:
            self.web_teleop_manager.revoke('estop_active')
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
            and self.marker_distance <= DOCK_DISTANCE + DOCK_DISTANCE_TOLERANCE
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

        distance_error = self.marker_distance - DOCK_DISTANCE
        linear_speed = max(distance_error * LINEAR_GAIN, MIN_LINEAR)
        twist.linear.x = np.clip(linear_speed, 0.0, MAX_LINEAR)
        twist.angular.z = np.clip(
            -self.marker_y * ANGULAR_GAIN, -MAX_ANGULAR, MAX_ANGULAR)
        self.cmd_pub.publish(twist)

    def status_snapshot(self):
        marker_age = (self.get_clock().now() - self.last_marker_time).nanoseconds / 1e9
        camera_available, aruco_available = self._vision_readiness()
        try:
            base_available = self.count_publishers('/odom') > 0
            lidar_available = self.count_publishers('/scan') > 0
        except Exception:
            base_available = False
            lidar_available = False
        try:
            nav_available = self.nav_client.server_is_ready()
        except Exception:
            nav_available = False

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
            'camera_available': camera_available,
            'aruco_available': aruco_available,
            'teleop_output_enabled': bool(
                self.web_teleop_manager
                and self.web_teleop_manager.output_enabled),
            'teleop_claimed': self._web_teleop_claimed(),
            'last_message': self.last_message,
        }

    def spin_once(self):
        self._process_commands()
        rclpy.spin_once(self, timeout_sec=0.1)
        self._process_commands()
        self._process_web_teleop()

        if self.estop_active:
            self.cmd_pub.publish(Twist())
            return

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
        if self.web_teleop_manager is not None:
            self.web_teleop_manager.revoke('controller_shutdown')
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
