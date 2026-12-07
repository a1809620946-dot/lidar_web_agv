#!/usr/bin/env python3
"""在地图上画路径点，存成 YAML。

用法（板卡）：
    ros2 run simple_follower_ros2 route_teach --ros-args \
        -p route_name:=to_a \
        -p out_dir:=$HOME/wheeltec_ros2/src/wheeltec_robot_nav2/routes

RViz：
    工具栏选 "Publish Point"，在地图上按顺序点；点完在终端按 s 保存。
    已画的点会通过 /route_points 显示成带编号的球，路径通过 /route_path 显示。

终端按键：
    s = 保存   u = 撤销上一个   c = 清空   q = 退出

不方便开终端时也可以用服务：
    ros2 service call /route_teach/save std_srvs/srv/Trigger
    ros2 service call /route_teach/clear std_srvs/srv/Trigger

保存格式（yaw 由相邻点连线方向自动算出，最后一个点沿用上一段方向）：
    frame_id: map
    route: to_a
    points:
      - {x: 0.52, y: 1.20, yaw: 0.00}
      - {x: 1.80, y: 2.60, yaw: 1.57}
"""

import math
import os
import select
import sys
import threading
import tty

import rclpy
import yaml
from geometry_msgs.msg import PointStamped, PoseStamped
from nav_msgs.msg import Path
from rclpy.node import Node
from std_srvs.srv import Trigger
from visualization_msgs.msg import Marker, MarkerArray


class RouteTeach(Node):
    def __init__(self):
        super().__init__('route_teach')
        self.declare_parameter('route_name', 'route')
        self.declare_parameter(
            'out_dir', os.path.expanduser('~/wheeltec_ros2/src/wheeltec_robot_nav2/routes'))
        self.declare_parameter('frame_id', 'map')

        self.route_name = str(self.get_parameter('route_name').value)
        self.out_dir = str(self.get_parameter('out_dir').value)
        self.frame_id = str(self.get_parameter('frame_id').value)

        self.points = []          # [(x, y), ...]
        self.create_subscription(PointStamped, '/clicked_point', self.on_click, 10)

        self.marker_pub = self.create_publisher(MarkerArray, '/route_points', 10)
        self.path_pub = self.create_publisher(Path, '/route_path', 10)

        self.create_service(Trigger, '~/save', self.on_save)
        self.create_service(Trigger, '~/clear', self.on_clear)
        self.create_timer(1.0, self.publish_visuals)

        self.get_logger().info(
            f'route_teach 就绪：route={self.route_name}  out={self.out_dir}')
        self.get_logger().info(
            'RViz 用 "Publish Point" 点地图；终端按键 s=保存 u=撤销 c=清空 q=退出')
        threading.Thread(target=self.keyboard_loop, daemon=True).start()

    # ---------------- 采集 ----------------

    def on_click(self, msg: PointStamped):
        self.points.append((msg.point.x, msg.point.y))
        self.get_logger().info(
            f'#{len(self.points) - 1}  ({msg.point.x:.2f}, {msg.point.y:.2f})')
        self.publish_visuals()

    # ---------------- 保存 ----------------

    def save(self):
        if len(self.points) < 2:
            self.get_logger().warn('至少需要 2 个点')
            return False, 'need at least 2 points'

        os.makedirs(self.out_dir, exist_ok=True)
        data_points = []
        n = len(self.points)
        for i, (x, y) in enumerate(self.points):
            j = i + 1 if i + 1 < n else i
            k = i if i + 1 < n else i - 1
            dx = self.points[j][0] - self.points[k][0]
            dy = self.points[j][1] - self.points[k][1]
            yaw = math.atan2(dy, dx) if (dx or dy) else 0.0
            data_points.append({'x': round(x, 3), 'y': round(y, 3),
                                'yaw': round(yaw, 4)})

        payload = {'frame_id': self.frame_id,
                   'route': self.route_name,
                   'points': data_points}
        path = os.path.join(self.out_dir, f'{self.route_name}.yaml')
        with open(path, 'w', encoding='utf-8') as handle:
            yaml.safe_dump(payload, handle, sort_keys=False,
                           allow_unicode=True, default_flow_style=False)
        self.get_logger().info(f'已保存 {len(data_points)} 个点 -> {path}')
        return True, path

    def on_save(self, request, response):
        ok, info = self.save()
        response.success = ok
        response.message = info
        return response

    def on_clear(self, request, response):
        count = len(self.points)
        self.points.clear()
        self.publish_visuals()
        response.success = True
        response.message = f'cleared {count} points'
        return response

    # ---------------- 可视化 ----------------

    def publish_visuals(self):
        now = self.get_clock().now().to_msg()
        array = MarkerArray()

        for i, (x, y) in enumerate(self.points):
            sphere = Marker()
            sphere.header.frame_id = self.frame_id
            sphere.header.stamp = now
            sphere.ns = 'route_points'
            sphere.id = i
            sphere.type = Marker.SPHERE
            sphere.action = Marker.ADD
            sphere.pose.position.x = x
            sphere.pose.position.y = y
            sphere.pose.position.z = 0.05
            sphere.pose.orientation.w = 1.0
            sphere.scale.x = sphere.scale.y = sphere.scale.z = 0.18
            sphere.color.r, sphere.color.g, sphere.color.b, sphere.color.a = (
                1.0, 0.6, 0.0, 0.9)
            array.markers.append(sphere)

            label = Marker()
            label.header = sphere.header
            label.ns = 'route_numbers'
            label.id = 1000 + i
            label.type = Marker.TEXT_VIEW_FACING
            label.action = Marker.ADD
            label.pose.position.x = x
            label.pose.position.y = y
            label.pose.position.z = 0.35
            label.pose.orientation.w = 1.0
            label.scale.z = 0.25
            label.color.r = label.color.g = label.color.b = 1.0
            label.color.a = 1.0
            label.text = str(i)
            array.markers.append(label)

        if len(self.points) >= 2:
            line = Marker()
            line.header.frame_id = self.frame_id
            line.header.stamp = now
            line.ns = 'route_line'
            line.id = 2000
            line.type = Marker.LINE_STRIP
            line.action = Marker.ADD
            line.pose.orientation.w = 1.0
            line.scale.x = 0.04
            line.color.r, line.color.g, line.color.b, line.color.a = (
                0.1, 0.9, 0.2, 1.0)
            for x, y in self.points:
                p = PoseStamped().pose
                p.position.x = x
                p.position.y = y
                line.points.append(p.position)
            array.markers.append(line)

        self.marker_pub.publish(array)

        path = Path()
        path.header.frame_id = self.frame_id
        path.header.stamp = now
        for x, y in self.points:
            pose = PoseStamped()
            pose.header = path.header
            pose.pose.position.x = x
            pose.pose.position.y = y
            pose.pose.orientation.w = 1.0
            path.poses.append(pose)
        self.path_pub.publish(path)

    # ---------------- 键盘 ----------------

    def keyboard_loop(self):
        if not sys.stdin or not sys.stdin.isatty():
            self.get_logger().info('标准输入不是终端，跳过键盘监听（用服务保存）')
            return
        fd = sys.stdin.fileno()
        old = tty.tcgetattr(fd)
        try:
            tty.setcbreak(fd)
            while rclpy.ok():
                ready, _, _ = select.select([sys.stdin], [], [], 0.5)
                if not ready:
                    continue
                key = sys.stdin.read(1)
                if key == 's':
                    self.save()
                elif key == 'u':
                    if self.points:
                        self.points.pop()
                        self.get_logger().info('撤销一个点')
                        self.publish_visuals()
                elif key == 'c':
                    self.points.clear()
                    self.publish_visuals()
                    self.get_logger().info('已清空')
                elif key == 'q':
                    break
        finally:
            tty.tcsetattr(fd, tty.TCSADRAIN, old)


def main(args=None):
    rclpy.init(args=args)
    node = RouteTeach()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
