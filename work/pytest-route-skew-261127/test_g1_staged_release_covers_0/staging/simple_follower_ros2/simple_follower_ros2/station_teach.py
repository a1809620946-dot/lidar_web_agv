#!/usr/bin/env python3
"""在新地图上标定到站点位，写进 `stations.yaml`。

为什么需要它：`station_demo` 原先把 a/b/c 的坐标写死在代码里，换场地换地图后
全部失效。本节点把「车当前在 map 系里的位姿」直接写成站点条目，
`station_demo` 读同一份文件，就能按新点位跑。

标定步骤（每个站一次）
    1) 手动把车开到**预备点**：车头正对标记板，车头到板约
       dock_distance + 0.3 m（ArUco 精停时车会再往前贴到 dock_distance）；
    2) 录点：
         ros2 run simple_follower_ros2 station_teach --ros-args -p name:=a
         ros2 service call /station_teach/capture std_srvs/srv/Trigger
       （`-p overwrite:=true` 才会覆盖已存在的站；默认拒绝，防手滑）
    3) 让控制器热加载，不用重启 station-web：
         ros2 service call /station_controller/reload_stations std_srvs/srv/Trigger

RViz：站点会画成球 + 朝向箭头（话题 `/station_points`），
    一眼就能看出坐标和朝向对不对。

注意
    - 位姿取自 TF `map -> base_footprint`，等价于 AMCL 的定位结果，
      所以**录点前必须先给初始位姿**，否则取不到或取到错的；
    - 朝向（yaw）就是录点时车头的方向；粗导航会按这个 yaw 停，再交给精停；
    - 无标记板、只靠 nav2 停的站，加 `-p dock:=nav`。
"""

import math
import os
import time

import rclpy
import yaml
from geometry_msgs.msg import PoseStamped
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener
from visualization_msgs.msg import Marker, MarkerArray


STATIONS_FILE = os.path.expanduser(
    '~/wheeltec_ros2/src/wheeltec_robot_nav2/routes/stations.yaml')

HEADER = """# 到站点位表（station_teach 生成，2026-10-30）
# 换场地/换地图后必须重新标定；enabled=false 的站不会被执行。
#
# frame_id       : 坐标所在坐标系，固定 map
# dock_mode      : 全局默认精停方式  aruco=视觉精停(需相机+标记板) | nav=nav2 直接停
# dock_distance  : aruco 精停时车头到标记板的目标距离（m）
# station.dock   : 单站覆盖全局 dock_mode
# station.yaw    : 车头朝向（rad），等价于 oz/ow，二选一
"""


def yaw_to_quaternion(yaw):
    return math.sin(yaw / 2.0), math.cos(yaw / 2.0)


def quaternion_to_yaw(oz, ow):
    return 2.0 * math.atan2(oz, ow)


class StationTeach(Node):
    def __init__(self):
        super().__init__('station_teach')
        self.declare_parameter('name', '')
        self.declare_parameter('stations_file', STATIONS_FILE)
        self.declare_parameter('frame_id', 'map')
        self.declare_parameter('base_frame', 'base_footprint')
        self.declare_parameter('dock', '')
        self.declare_parameter('dock_distance', 0.0)
        self.declare_parameter('overwrite', False)

        self.name = str(self.get_parameter('name').value).lower()
        self.stations_file = str(self.get_parameter('stations_file').value)
        self.frame_id = str(self.get_parameter('frame_id').value)
        self.base_frame = str(self.get_parameter('base_frame').value)
        self.dock = str(self.get_parameter('dock').value).lower()
        self.dock_distance = float(self.get_parameter('dock_distance').value)
        self.overwrite = bool(self.get_parameter('overwrite').value)

        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)

        self.data = self.load_file()
        self.marker_pub = self.create_publisher(MarkerArray, '/station_points', 10)
        self.create_service(Trigger, '~/capture', self.on_capture)
        self.create_timer(1.0, self.publish_markers)

        if not self.name:
            self.get_logger().warn(
                '没有给 name，capture 会被拒绝。用 -p name:=a 指定站点名')
        self.get_logger().info(
            f'station_teach 就绪：站点={self.name or "(未指定)"} '
            f'文件={self.stations_file} 覆盖={self.overwrite}')
        self.get_logger().info(
            '把车摆到预备点（车头对板），然后 '
            'ros2 service call /station_teach/capture std_srvs/srv/Trigger')

    # ---------------- 文件 ----------------

    def load_file(self):
        try:
            with open(self.stations_file, 'r', encoding='utf-8') as handle:
                data = yaml.safe_load(handle) or {}
        except FileNotFoundError:
            data = {}
        data.setdefault('frame_id', self.frame_id)
        data.setdefault('dock_mode', 'aruco')
        data.setdefault('dock_distance', 0.25)
        data.setdefault('stations', [])
        return data

    def find(self, name):
        for index, item in enumerate(self.data['stations']):
            if str(item.get('name', '')).lower() == name:
                return index
        return -1

    def save_file(self):
        os.makedirs(os.path.dirname(self.stations_file), exist_ok=True)
        with open(self.stations_file, 'w', encoding='utf-8') as handle:
            handle.write(HEADER)
            yaml.safe_dump(self.data, handle, sort_keys=False,
                           allow_unicode=True, default_flow_style=False)

    # ---------------- 采点 ----------------

    def lookup(self):
        transform = self.buffer.lookup_transform(
            self.frame_id, self.base_frame, Time(),
            timeout=Duration(seconds=1.0))
        t = transform.transform.translation
        q = transform.transform.rotation
        return float(t.x), float(t.y), quaternion_to_yaw(q.z, q.w)

    def on_capture(self, request, response):
        if not self.name:
            response.success = False
            response.message = '未指定站点名，用 -p name:=a 启动本节点'
            return response

        try:
            x, y, yaw = self.lookup()
        except Exception as error:  # noqa: BLE001 - 现场诊断需要原文
            response.success = False
            response.message = f'取位姿失败（先给 2D Pose Estimate？）: {error}'
            self.get_logger().error(response.message)
            return response

        index = self.find(self.name)
        if index >= 0 and not self.overwrite:
            response.success = False
            response.message = (f'站点 {self.name} 已存在；'
                                f'要覆盖请加 -p overwrite:=true')
            self.get_logger().warn(response.message)
            return response

        entry = {'name': self.name, 'enabled': True,
                 'x': round(x, 4), 'y': round(y, 4), 'yaw': round(yaw, 4)}
        if self.dock:
            entry['dock'] = self.dock
        if self.dock_distance > 0.0:
            entry['dock_distance'] = self.dock_distance

        if index >= 0:
            self.data['stations'][index] = entry
        else:
            self.data['stations'].append(entry)
        self.save_file()

        self.get_logger().info(
            f'已记录 站{self.name.upper()}: x={x:.3f} y={y:.3f} '
            f'yaw={math.degrees(yaw):.1f}° -> {self.stations_file}')
        self.get_logger().info(
            '让控制器生效：ros2 service call /station_controller/reload_stations '
            'std_srvs/srv/Trigger')
        self.publish_markers()
        response.success = True
        response.message = f'{self.name}: {x:.3f}, {y:.3f}, {yaw:.3f}'
        return response

    # ---------------- RViz ----------------

    def publish_markers(self):
        now = self.get_clock().now().to_msg()
        array = MarkerArray()
        for index, item in enumerate(self.data.get('stations', [])):
            try:
                x = float(item['x'])
                y = float(item['y'])
            except (KeyError, TypeError, ValueError):
                continue
            if 'yaw' in item:
                yaw = float(item['yaw'])
            else:
                yaw = quaternion_to_yaw(float(item.get('oz', 0.0)),
                                        float(item.get('ow', 1.0)))
            enabled = bool(item.get('enabled', True))

            arrow = Marker()
            arrow.header.frame_id = self.frame_id
            arrow.header.stamp = now
            arrow.ns = 'station_arrow'
            arrow.id = index
            arrow.type = Marker.ARROW
            arrow.action = Marker.ADD
            arrow.pose.position.x = x
            arrow.pose.position.y = y
            arrow.pose.position.z = 0.08
            arrow.pose.orientation.z = math.sin(yaw / 2.0)
            arrow.pose.orientation.w = math.cos(yaw / 2.0)
            arrow.scale.x = 0.45
            arrow.scale.y = 0.07
            arrow.scale.z = 0.07
            if enabled:
                arrow.color.r, arrow.color.g, arrow.color.b = 0.2, 0.9, 0.3
            else:
                arrow.color.r, arrow.color.g, arrow.color.b = 0.6, 0.6, 0.6
            arrow.color.a = 1.0
            array.markers.append(arrow)

            label = Marker()
            label.header = arrow.header
            label.ns = 'station_label'
            label.id = 1000 + index
            label.type = Marker.TEXT_VIEW_FACING
            label.action = Marker.ADD
            label.pose.position.x = x
            label.pose.position.y = y
            label.pose.position.z = 0.5
            label.pose.orientation.w = 1.0
            label.scale.z = 0.3
            label.color.r = label.color.g = label.color.b = 1.0
            label.color.a = 1.0
            tag = str(item.get('name', index)).upper()
            label.text = tag if enabled else f'{tag} (off)'
            array.markers.append(label)
        self.marker_pub.publish(array)


def main(args=None):
    rclpy.init(args=args)
    node = StationTeach()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
