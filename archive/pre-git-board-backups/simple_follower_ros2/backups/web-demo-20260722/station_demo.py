#!/usr/bin/env python3
"""
工作站控制器 - 精简版，只依赖 nav2 + ArUco
用法: python3 station_demo.py
"""

import rclpy
import threading
import signal
import numpy as np
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile
from geometry_msgs.msg import Twist
from visualization_msgs.msg import Marker
from nav2_msgs.action import NavigateToPose

# ========== 三站粗坐标 ==========
STATIONS = {
    'a': {'x': -0.661, 'y': 6.021, 'oz': 0.678, 'ow': 0.735},
    'b': {'x':  0.346, 'y': 6.231, 'oz': -0.040, 'ow': 0.999},
    'c': {'x': -1.637, 'y': 6.583, 'oz': 0.997, 'ow': 0.077},
}

# ========== 精停参数 ==========
DOCK_DISTANCE  = 0.25
DOCK_DISTANCE_TOLERANCE = 0.02
DOCK_STABLE_FRAMES = 3
ANGULAR_GAIN   = 0.5
LINEAR_GAIN    = 0.3
MIN_LINEAR     = 0.03
MAX_ANGULAR    = 0.4
MAX_LINEAR     = 0.15

STATUS_MAP = {0:'UNKNOWN', 1:'ACCEPTED', 2:'EXECUTING',
              3:'CANCELING', 4:'SUCCEEDED', 5:'CANCELED', 6:'ABORTED'}


class StationController(Node):
    def __init__(self):
        super().__init__('station_controller')
        self.nav_client = ActionClient(self, NavigateToPose, '/navigate_to_pose')
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', QoSProfile(depth=10))
        self.aruco_sub = self.create_subscription(
            Marker, '/aruco_single/marker', self.aruco_cb, QoSProfile(depth=1))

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
        self.cancel_future = None
        self.running = True

        threading.Thread(target=self.keyboard_loop, daemon=True).start()
        self.get_logger().info("控制器就绪，输入 a/b/c | Ctrl-C 退出")

    def keyboard_loop(self):
        while self.running:
            try:
                cmd = input().strip().lower()
            except (EOFError, KeyboardInterrupt):
                return
            if cmd in STATIONS:
                self.start_nav(cmd)
            elif cmd == 'f':
                self.get_logger().info("跳过粗导航，直接切精停")
                self._enter_fine()
            elif cmd == 's':
                self.get_logger().info(f"状态: {self.state}")

    def start_nav(self, name):
        if self.state in ('COARSE', 'FINE'):
            self.get_logger().warn(f"当前状态为 {self.state}，请等待本次任务结束")
            return

        s = STATIONS[name]
        self.target_station = name
        self.state = 'COARSE'
        self.get_logger().info(f"粗导航 -> 站{name.upper()} ({s['x']:.2f},{s['y']:.2f})")

        if not self.nav_client.wait_for_server(timeout_sec=3.0):
            self.get_logger().error("NAV2 未运行，目标未发送；需要直接精停时请输入 f")
            self.state = 'IDLE'
            return

        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = s['x']
        goal.pose.pose.position.y = s['y']
        goal.pose.pose.orientation.z = s['oz']
        goal.pose.pose.orientation.w = s['ow']

        self.nav_client.send_goal_async(goal).add_done_callback(self._goal_cb)

    def _goal_cb(self, future):
        gh = future.result()
        if not gh or not gh.accepted:
            self.get_logger().error("nav2 拒绝目标")
            self.state = 'IDLE'
            return
        self.goal_handle = gh
        self.get_logger().info("粗导航行驶中...")
        gh.get_result_async().add_done_callback(self._result_cb)

    def _result_cb(self, future):
        s = future.result().status
        self.goal_handle = None
        self.get_logger().info(f"粗导航结束: {STATUS_MAP.get(s, s)}")
        if s == 4:
            self.get_logger().info("→ 切视觉精停")
            self._enter_fine()
        else:
            self.state = 'IDLE'

    def _enter_fine(self):
        self.state = 'FINE'
        self.marker_distance = 0.0
        self.marker_y = 0.0
        self.marker_visible = False
        self.fine_marker_seen = False
        self.dock_stable_count = 0
        self.last_marker_time = self.get_clock().now()

    def aruco_cb(self, msg: Marker):
        if self.state != 'FINE':
            return
        self.marker_y = msg.pose.position.x
        self.marker_distance = msg.pose.position.z
        self.last_marker_time = self.get_clock().now()
        self.marker_visible = True
        self.fine_marker_seen = True

        t = Twist()
        distance_valid = np.isfinite(self.marker_distance) and self.marker_distance > 0.0
        distance_reached = (
            distance_valid
            and self.marker_distance <= DOCK_DISTANCE + DOCK_DISTANCE_TOLERANCE
        )

        if distance_reached:
            self.dock_stable_count += 1
            self.cmd_pub.publish(t)
            if self.dock_stable_count >= DOCK_STABLE_FRAMES:
                self.state = 'DOCKED'
                self.get_logger().info(
                    f"到站! 距离={self.marker_distance:.3f}m, "
                    f"横向误差={self.marker_y:.3f}m, "
                    f"连续稳定={self.dock_stable_count}帧")
            return

        self.dock_stable_count = 0
        if not distance_valid:
            self.cmd_pub.publish(t)
            return

        distance_error = self.marker_distance - DOCK_DISTANCE
        linear_speed = max(distance_error * LINEAR_GAIN, MIN_LINEAR)
        t.linear.x = np.clip(linear_speed, 0.0, MAX_LINEAR)
        t.angular.z = np.clip(-self.marker_y * ANGULAR_GAIN, -MAX_ANGULAR, MAX_ANGULAR)
        self.cmd_pub.publish(t)

    def spin_once(self):
        rclpy.spin_once(self, timeout_sec=0.1)
        if self.state == 'FINE':
            marker_age = (self.get_clock().now() - self.last_marker_time).nanoseconds / 1e9
            if marker_age > self.fine_timeout_sec:
                if self.fine_marker_seen:
                    reason = "ArUco 标记连续丢失"
                else:
                    reason = "未检测到 ArUco 标记"
                self.get_logger().warn(
                    f"{reason}超过 {self.fine_timeout_sec:.1f}s，结束当前任务并回到 IDLE")
                self.cmd_pub.publish(Twist())
                self.state = 'IDLE'
                self.target_station = None
                self.marker_distance = 0.0
                self.marker_y = 0.0
                self.marker_visible = False
                self.fine_marker_seen = False
                self.dock_stable_count = 0
            elif self.marker_visible and marker_age > self.marker_timeout_sec:
                self.get_logger().warn("ArUco 标记丢失，已停止精停速度输出")
                self.marker_visible = False
                self.cmd_pub.publish(Twist())

    def shutdown(self):
        self.running = False
        self.cmd_pub.publish(Twist())
        if self.goal_handle is not None and self.cancel_future is None:
            self.cancel_future = self.goal_handle.cancel_goal_async()
            self.goal_handle = None


def main():
    rclpy.init()
    node = StationController()
    signal.signal(signal.SIGINT, lambda s, f: node.shutdown())
    try:
        while node.running:
            node.spin_once()
    except KeyboardInterrupt:
        pass
    node.shutdown()
    if node.cancel_future is not None:
        cancel_deadline = node.get_clock().now().nanoseconds + 1_000_000_000
        while not node.cancel_future.done():
            if node.get_clock().now().nanoseconds >= cancel_deadline:
                break
            rclpy.spin_once(node, timeout_sec=0.1)
    node.destroy_node()
    rclpy.shutdown()
    print("已安全退出")


if __name__ == '__main__':
    main()
