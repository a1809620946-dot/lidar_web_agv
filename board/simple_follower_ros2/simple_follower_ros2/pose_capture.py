#!/usr/bin/env python3
"""采集机器人当前的 map 位姿，用于导航精度对比。

数据来源是 TF（map -> base_footprint），等价于 AMCL 的定位结果，
比订阅 /amcl_pose 可靠：车静止时 AMCL 不一定发新位姿，但 TF 一直在。

用法（板卡）：
    ros2 run simple_follower_ros2 pose_capture --ros-args \
        -p out_file:=$HOME/wheeltec_ros2/src/wheeltec_robot_nav2/routes/captured.yaml

采集一次：
    ros2 service call /pose_capture/capture std_srvs/srv/Trigger

清空：
    ros2 service call /pose_capture/clear std_srvs/srv/Trigger

典型流程：
    1) 地面贴十字，车手动开到十字上，调 capture  -> 记录真值点 target
    2) 车开回起点，跑 route_runner 到 target
    3) 车停稳后再 capture 一次                    -> 记录实际到达点
    4) 两点的距离就是定位/控制的自洽误差；再用卷尺量车体相对地面的偏差，才是绝对精度
"""

import math
import os

import rclpy
import yaml
from geometry_msgs.msg import PoseStamped, TransformStamped
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener
from visualization_msgs.msg import Marker, MarkerArray


class PoseCapture(Node):
    def __init__(self):
        super().__init__('pose_capture')
        self.declare_parameter(
            'out_file',
            os.path.expanduser('~/wheeltec_ros2/src/wheeltec_robot_nav2/routes/captured.yaml'))
        self.declare_parameter('frame_id', 'map')
        self.declare_parameter('base_frame', 'base_footprint')

        self.out_file = str(self.get_parameter('out_file').value)
        self.frame_id = str(self.get_parameter('frame_id').value)
        self.base_frame = str(self.get_parameter('base_frame').value)

        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.records = []

        self.marker_pub = self.create_publisher(MarkerArray, '/captured_points', 10)
        self.create_service(Trigger, '~/capture', self.on_capture)
        self.create_service(Trigger, '~/clear', self.on_clear)
        self.create_timer(1.0, self.publish_markers)

        self.get_logger().info(f'pose_capture 就绪，输出 {self.out_file}')

    def lookup(self):
        transform: TransformStamped = self.buffer.lookup_transform(
            self.frame_id, self.base_frame, Time(),
            timeout=Duration(seconds=0.5))
        t = transform.transform.translation
        q = transform.transform.rotation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        return float(t.x), float(t.y), float(yaw)

    def on_capture(self, request, response):
        try:
            x, y, yaw = self.lookup()
        except Exception as error:  # noqa: BLE001 - 现场诊断需要原文
            self.get_logger().error(f'取位姿失败: {error}')
            response.success = False
            response.message = str(error)
            return response

        entry = {'index': len(self.records),
                 'stamp': self.get_clock().now().nanoseconds / 1e9,
                 'x': round(x, 4), 'y': round(y, 4), 'yaw': round(yaw, 4)}
        self.records.append(entry)
        self.save()
        self.get_logger().info(
            f'#{entry["index"]}  x={x:.3f}  y={y:.3f}  yaw={math.degrees(yaw):.1f}°')
        response.success = True
        response.message = f'{entry["index"]}: {x:.3f}, {y:.3f}, {yaw:.3f}'
        return response

    def on_clear(self, request, response):
        self.records.clear()
        self.save()
        response.success = True
        response.message = 'cleared'
        return response

    def save(self):
        os.makedirs(os.path.dirname(self.out_file), exist_ok=True)
        with open(self.out_file, 'w', encoding='utf-8') as handle:
            yaml.safe_dump({'frame_id': self.frame_id, 'points': self.records},
                           handle, sort_keys=False, allow_unicode=True)

    def publish_markers(self):
        now = self.get_clock().now().to_msg()
        array = MarkerArray()
        for record in self.records:
            marker = Marker()
            marker.header.frame_id = self.frame_id
            marker.header.stamp = now
            marker.ns = 'captured'
            marker.id = record['index']
            marker.type = Marker.ARROW
            marker.action = Marker.ADD
            marker.pose.position.x = record['x']
            marker.pose.position.y = record['y']
            marker.pose.position.z = 0.1
            marker.pose.orientation.z = math.sin(record['yaw'] / 2.0)
            marker.pose.orientation.w = math.cos(record['yaw'] / 2.0)
            marker.scale.x = 0.4
            marker.scale.y = 0.06
            marker.scale.z = 0.06
            marker.color.r, marker.color.g, marker.color.b, marker.color.a = (
                0.1, 0.4, 1.0, 0.9)
            array.markers.append(marker)
        self.marker_pub.publish(array)


def main(args=None):
    rclpy.init(args=args)
    node = PoseCapture()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
