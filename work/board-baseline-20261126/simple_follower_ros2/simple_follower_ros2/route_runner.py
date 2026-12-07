#!/usr/bin/env python3
"""按 YAML 里的路径点，从 A 依次走到 B。

用法（板卡）：
    # 逐点导航：每个点发一次 NavigateToPose，规划器仍在点间找路（点密即可贴近）
    ros2 run simple_follower_ros2 route_runner --ros-args \
        -p route_file:=$HOME/wheeltec_ros2/src/wheeltec_robot_nav2/routes/to_a.yaml \
        -p mode:=waypoints

    # 固定路径：把点插值成一条密集 Path，交给 /follow_path 严格贴着走
    ros2 run simple_follower_ros2 route_runner --ros-args \
        -p route_file:=.../to_a.yaml -p mode:=path

其它参数：
    loops:=1        跑几遍（0 = 无限循环，Ctrl-C 停）
    dry_run:=false  只发布路径 /route_path，不发目标（先在 RViz 里看线对不对）

RViz：加 Path 显示，话题 /route_path，就能看到要走的线。
"""

import math
import os

import rclpy
import yaml
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import FollowPath, NavigateToPose
from nav_msgs.msg import Path
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener


def yaw_to_quaternion(yaw):
    return math.sin(yaw / 2.0), math.cos(yaw / 2.0)


class RouteRunner(Node):
    def __init__(self):
        super().__init__('route_runner')
        self.declare_parameter('route_file', '')
        self.declare_parameter('mode', 'waypoints')      # waypoints | path
        self.declare_parameter('loops', 1)
        self.declare_parameter('dry_run', False)
        self.declare_parameter('frame_id', 'map')
        self.declare_parameter('spacing', 0.10)          # path 模式插值间距（米）
        self.declare_parameter('retries', 1)             # 单个航点失败重试次数
        self.declare_parameter('start_from_current', False)  # 用当前位姿替换第一个点

        self.route_file = str(self.get_parameter('route_file').value)
        self.mode = str(self.get_parameter('mode').value)
        self.loops = int(self.get_parameter('loops').value)
        self.dry_run = bool(self.get_parameter('dry_run').value)
        self.frame_id = str(self.get_parameter('frame_id').value)
        self.spacing = float(self.get_parameter('spacing').value)
        self.retries = int(self.get_parameter('retries').value)
        self.start_from_current = bool(self.get_parameter('start_from_current').value)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.points = self.load_route(self.route_file)
        self.path = self.build_path(self.points)

        self.path_pub = self.create_publisher(Path, '/route_path', 10)
        self.create_timer(1.0, lambda: self.path_pub.publish(self.path))

        self.nav_client = ActionClient(self, NavigateToPose, '/navigate_to_pose')
        self.follow_client = ActionClient(self, FollowPath, '/follow_path')

        self.index = 0
        self.loop_count = 0
        self.failures = 0
        self.active = False
        self.create_timer(1.0, self.start_once)

    # ---------------- 载入 ----------------

    def load_route(self, path):
        if not path or not os.path.isfile(path):
            raise RuntimeError(f'route_file 不存在: {path!r}')
        with open(path, 'r', encoding='utf-8') as handle:
            data = yaml.safe_load(handle)
        points = []
        for item in data.get('points', []):
            points.append((float(item['x']), float(item['y']),
                           float(item.get('yaw', 0.0))))
        if len(points) < 2:
            raise RuntimeError('路径至少需要 2 个点')
        self.get_logger().info(
            f'载入 {path}: {len(points)} 个点，mode={self.mode} loops={self.loops}')
        return points

    def build_path(self, points):
        """按 spacing 线性插值，yaw 取该段方向。"""
        path = Path()
        path.header.frame_id = self.frame_id
        stamp = self.get_clock().now().to_msg()
        path.header.stamp = stamp
        for i in range(len(points) - 1):
            x0, y0, _ = points[i]
            x1, y1, _ = points[i + 1]
            dist = math.hypot(x1 - x0, y1 - y0)
            steps = max(1, int(math.ceil(dist / max(self.spacing, 0.02))))
            for step in range(steps):
                t = step / float(steps)
                x = x0 + (x1 - x0) * t
                y = y0 + (y1 - y0) * t
                yaw = math.atan2(y1 - y0, x1 - x0)
                pose = PoseStamped()
                pose.header.frame_id = self.frame_id
                pose.header.stamp = stamp
                pose.pose.position.x = x
                pose.pose.position.y = y
                qz, qw = yaw_to_quaternion(yaw)
                pose.pose.orientation.z = qz
                pose.pose.orientation.w = qw
                path.poses.append(pose)
        # 终点
        x, y, yaw = points[-1]
        pose = PoseStamped()
        pose.header.frame_id = self.frame_id
        pose.header.stamp = stamp
        pose.pose.position.x = x
        pose.pose.position.y = y
        qz, qw = yaw_to_quaternion(yaw)
        pose.pose.orientation.z = qz
        pose.pose.orientation.w = qw
        path.poses.append(pose)
        self.get_logger().info(f'生成路径 {len(path.poses)} 个点')
        return path

    # ---------------- 执行 ----------------

    def start_once(self):
        if self.active:
            return
        self.active = True
        if self.start_from_current and not self.dry_run:
            try:
                transform = self.tf_buffer.lookup_transform(
                    self.frame_id, 'base_footprint', Time(),
                    timeout=Duration(seconds=2.0))
                t = transform.transform.translation
                q = transform.transform.rotation
                yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                                 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
                self.points[0] = (t.x, t.y, yaw)
                self.path = self.build_path(self.points)
                self.get_logger().info(
                    f'起点已替换为当前位姿 ({t.x:.2f}, {t.y:.2f}, {math.degrees(yaw):.0f}°)')
            except Exception as error:  # noqa: BLE001
                self.get_logger().warn(f'取当前位姿失败，沿用 YAML 起点: {error}')
        if self.dry_run:
            self.get_logger().info('dry_run：只发布 /route_path，不发送目标')
            return
        if self.mode == 'path':
            self.send_follow_path()
        else:
            self.send_next_waypoint()

    def send_follow_path(self):
        if not self.follow_client.wait_for_server(timeout_sec=5.0):
            self.get_logger().error('/follow_path 不可用，nav2 起来了吗？')
            return
        goal = FollowPath.Goal()
        goal.path = self.path
        goal.controller_id = ''
        self.get_logger().info(f'发送 FollowPath（{len(self.path.poses)} 个点）')
        future = self.follow_client.send_goal_async(goal)
        future.add_done_callback(self.on_follow_goal)

    def on_follow_goal(self, future):
        handle = future.result()
        if not handle or not handle.accepted:
            self.get_logger().error('FollowPath 被拒绝')
            return
        handle.get_result_async().add_done_callback(self.on_result)

    def send_next_waypoint(self):
        if self.index >= len(self.points):
            self.loop_count += 1
            if self.loops != 0 and self.loop_count >= self.loops:
                self.get_logger().info('全部航点完成')
                return
            self.get_logger().info(f'第 {self.loop_count + 1} 圈')
            self.index = 0

        if not self.nav_client.wait_for_server(timeout_sec=5.0):
            self.get_logger().error('/navigate_to_pose 不可用')
            return

        x, y, yaw = self.points[self.index]
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = self.frame_id
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = x
        goal.pose.pose.position.y = y
        qz, qw = yaw_to_quaternion(yaw)
        goal.pose.pose.orientation.z = qz
        goal.pose.pose.orientation.w = qw

        self.get_logger().info(
            f'-> 航点 {self.index}/{len(self.points) - 1}  ({x:.2f}, {y:.2f})')
        future = self.nav_client.send_goal_async(goal)
        future.add_done_callback(self.on_nav_goal)

    def on_nav_goal(self, future):
        handle = future.result()
        if not handle or not handle.accepted:
            self.get_logger().error('目标被拒绝')
            self.retry_or_skip()
            return
        handle.get_result_async().add_done_callback(self.on_result)

    def on_result(self, future):
        status = future.result().status
        if status == GoalStatus.STATUS_SUCCEEDED:
            self.failures = 0
            self.get_logger().info(f'航点 {self.index} 到达')
            if self.mode == 'path':
                self.get_logger().info('固定路径执行完成')
                return
            self.index += 1
            self.send_next_waypoint()
            return

        name = {4: 'SUCCEEDED', 5: 'CANCELED', 6: 'ABORTED'}.get(status, str(status))
        self.get_logger().warn(f'航点 {self.index} 结束状态 {name}')
        if status == GoalStatus.STATUS_CANCELED:
            self.get_logger().info('已取消，停止')
            return
        self.retry_or_skip()

    def retry_or_skip(self):
        self.failures += 1
        if self.failures > self.retries:
            self.get_logger().error(f'航点 {self.index} 连续失败，放弃')
            return
        self.get_logger().warn(f'航点 {self.index} 重试 {self.failures}/{self.retries}')
        if self.mode == 'path':
            self.send_follow_path()
        else:
            self.send_next_waypoint()


def main(args=None):
    rclpy.init(args=args)
    try:
        node = RouteRunner()
    except RuntimeError as error:
        print(f'启动失败: {error}')
        rclpy.shutdown()
        return
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
