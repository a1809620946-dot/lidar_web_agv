#!/usr/bin/env python3
"""导航精度测试：从 RViz 点目标点开始，到数据落盘结束，全程不用碰终端。

设计原则 —— **只旁听，不抢目标**
    RViz 的 "2D Goal Pose" 工具把目标发到 /goal_pose，nav2 的 bt_navigator
    收下并执行。本节点只订阅 /goal_pose 和 TF(map -> base_footprint)，
    自己从不发布目标、从不发速度，也不改变导航行为。

一次测试 = 一次 RViz 点击
    1) 车在 A 点停稳 → RViz 点 "2D Goal Pose" 到 B → 本节点记下目标
    2) 车走、停稳（1 s 时间窗内位姿离散度 < 3 cm/3°）→ 自动采停点
    3) 停点与目标点做差 → 画回 RViz + 追加进报告
    4) 再点回 A → 第 2 趟，如此往复

指标
    到达偏差 dist   停点与目标点的平面距离（含鼠标点击抖动）
    纵向/横向       按目标朝向分解；横向误差才是"贴线"精度
    重复定位精度    同一目标（snap_radius 内视为同一点）多次停点的离散度

    ⚠ nav2 的 xy_goal_tolerance = 0.10 m，到点判据本身就是 10 cm，
      所以"到达偏差"天然有 10 cm 天花板，**单趟数值不代表精度**，
      重复性（同一目标多次停点的离散度）才是这台车真正能守住的指标。

RViz 显示（MarkerArray -> /acc_test/markers）
    白色小圆 + 细圈  = 目标点、到点容差圈（arrive_radius）
    箭头             = 每次停点（朝向为停车朝向）
    细线             = 目标点到停点的误差向量
    文字             = 每趟偏差（mm）、每点统计、顶部状态行
    绿色 < 20 mm，黄色 < 50 mm，红色 >= 50 mm（阈值可参数化）

报告（每次采点后自动写盘，覆盖更新）
    ~/wheeltec_ros2/src/wheeltec_robot_nav2/routes/acc_test_report.yaml
    ~/wheeltec_ros2/src/wheeltec_robot_nav2/routes/acc_test_report.csv

无终端也能操作（应急用，正常测试不需要）
    ros2 service call /acc_test/reset std_srvs/srv/Trigger
    ros2 service call /acc_test/save  std_srvs/srv/Trigger
    ros2 service call /acc_test/abort std_srvs/srv/Trigger

⚠ 测试前必须确认 `waypoint_cycle` 没在跑：它也订阅 /goal_pose 的兄弟话题
  /clicked_point 并会往 /goal_pose 发目标，会把测试搅乱。
"""

import csv
import math
import os
import time
from collections import deque

import rclpy
import yaml
from geometry_msgs.msg import PoseStamped
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener
from visualization_msgs.msg import Marker, MarkerArray


def wrap_angle(angle):
    """把角度折到 (-pi, pi]。"""
    return math.atan2(math.sin(angle), math.cos(angle))


def quaternion_to_yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class AccTest(Node):
    """旁听 /goal_pose，车停稳后采点并打分。"""

    def __init__(self):
        super().__init__('acc_test')

        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('base_frame', 'base_footprint')
        self.declare_parameter('goal_topic', '/goal_pose')
        self.declare_parameter(
            'out_dir', os.path.expanduser('~/wheeltec_ros2/src/wheeltec_robot_nav2/routes'))
        self.declare_parameter('report_name', 'acc_test_report')

        # 停稳判据：用时间窗内的位移离散度，不用瞬时速度
        # ——AMCL 静止时也会有厘米级位姿跳变，按瞬时速度判永远"在动"
        self.declare_parameter('settle_time', 1.0)      # 静止多久算停稳（s）
        self.declare_parameter('still_window', 1.0)     # 判定用的时间窗（s）
        self.declare_parameter('still_pos_eps', 0.03)   # 窗内位移离散度上限（m）
        self.declare_parameter('still_yaw_eps', 0.05)   # 窗内朝向离散度上限（rad）
        self.declare_parameter('arrive_radius', 0.35)   # 距目标多近算"到点"（m）
        self.declare_parameter('start_timeout', 8.0)    # 发出目标后多久必须动（s）
        self.declare_parameter('stall_timeout', 5.0)    # 动过之后停多久算失败（s）
        self.declare_parameter('run_timeout', 120.0)    # 单趟总超时（s）
        self.declare_parameter('dup_window', 5.0)       # 多久内的同一目标算重复发布（s）

        # 分组与配色
        self.declare_parameter('snap_radius', 0.30)     # 同一点聚类半径（m）
        self.declare_parameter('green_mm', 20.0)
        self.declare_parameter('yellow_mm', 50.0)

        self.map_frame = str(self.get_parameter('map_frame').value)
        self.base_frame = str(self.get_parameter('base_frame').value)
        self.out_dir = str(self.get_parameter('out_dir').value)
        self.report_name = str(self.get_parameter('report_name').value)
        self.settle_time = float(self.get_parameter('settle_time').value)
        self.still_window = float(self.get_parameter('still_window').value)
        self.still_pos_eps = float(self.get_parameter('still_pos_eps').value)
        self.still_yaw_eps = float(self.get_parameter('still_yaw_eps').value)
        self.arrive_radius = float(self.get_parameter('arrive_radius').value)
        self.start_timeout = float(self.get_parameter('start_timeout').value)
        self.stall_timeout = float(self.get_parameter('stall_timeout').value)
        self.run_timeout = float(self.get_parameter('run_timeout').value)
        self.dup_window = float(self.get_parameter('dup_window').value)
        self.snap_radius = float(self.get_parameter('snap_radius').value)
        self.green_mm = float(self.get_parameter('green_mm').value)
        self.yellow_mm = float(self.get_parameter('yellow_mm').value)

        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)

        self.runs = []       # 每趟一条记录
        self.clusters = []   # 目标聚类 [{id, x, y}]

        # 当前趟
        self.active = None   # dict 或 None
        self.history = deque(maxlen=400)   # [(t, x, y, yaw), ...] 判定静止用
        self.still_since = None
        self.seen_motion = False
        self.last_goal = None       # 去重用
        self.last_goal_wall = 0.0

        self.marker_pub = self.create_publisher(MarkerArray, '/acc_test/markers', 10)
        self.state_text = 'IDLE - click 2D Goal Pose to start run 1'

        self.create_subscription(
            PoseStamped, str(self.get_parameter('goal_topic').value), self.on_goal, 10)
        self.create_service(Trigger, '~/reset', self.on_reset)
        self.create_service(Trigger, '~/save', self.on_save)
        self.create_service(Trigger, '~/abort', self.on_abort)

        self.create_timer(0.05, self.tick)         # 20 Hz 采样
        self.create_timer(1.0, self.publish_markers)

        self.get_logger().info(
            f'acc_test 就绪：监听 /goal_pose，输出 {self.out_dir}/{self.report_name}.*')
        self.get_logger().info(
            'RViz 用 "2D Goal Pose" 点目标即可；每点一次跑一趟，'
            f'停稳 {self.settle_time:.1f}s 后自动采点打分')

    # ------------------------------------------------------------------ 采点

    def lookup_pose(self):
        """返回 (x, y, yaw)；查不到返回 None。"""
        try:
            transform = self.buffer.lookup_transform(
                self.map_frame, self.base_frame, Time(), timeout=Duration(seconds=0.2))
        except Exception:  # noqa: BLE001 - TF 没起来是常态，不该刷屏报错
            return None
        t = transform.transform.translation
        yaw = quaternion_to_yaw(transform.transform.rotation)
        return float(t.x), float(t.y), yaw

    def on_goal(self, msg: PoseStamped):
        frame = msg.header.frame_id or self.map_frame
        if frame.lstrip('/') != self.map_frame:
            self.get_logger().warn(f'忽略非 {self.map_frame} 系的目标（frame={frame}）')
            return

        goal = (float(msg.pose.position.x), float(msg.pose.position.y),
                quaternion_to_yaw(msg.pose.orientation))

        # 同一条命令被重复发布（或手抖双击）不能算成多趟
        if (self.last_goal is not None
                and time.monotonic() - self.last_goal_wall <= self.dup_window
                and math.hypot(goal[0] - self.last_goal[0],
                               goal[1] - self.last_goal[1]) <= 0.02
                and abs(wrap_angle(goal[2] - self.last_goal[2])) <= 0.03):
            self.get_logger().debug('忽略重复目标（与上一目标一致）')
            return
        self.last_goal = goal
        self.last_goal_wall = time.monotonic()

        if self.active is not None:
            # 上一趟还没判定成功就来了新目标 —— 上一趟作废，不阻塞新的点击
            self.finish_run(ok=False, reason='superseded')

        cluster = self.match_cluster(goal[0], goal[1])
        self.active = {
            'index': len(self.runs) + 1,
            'goal': goal,
            'cluster': cluster['id'],
            't0': time.monotonic(),
            'trail_max': 0.0,
        }
        self.seen_motion = False
        self.still_since = None
        self.history.clear()   # 别把上一趟的运动当成这一趟已经动过
        self.get_logger().info(
            f'第 {self.active["index"]} 趟目标 T{cluster["id"]}'
            f'({goal[0]:.3f}, {goal[1]:.3f}, {math.degrees(goal[2]):.0f}°)')

    def match_cluster(self, x, y):
        for cluster in self.clusters:
            if math.hypot(x - cluster['x'], y - cluster['y']) <= self.snap_radius:
                return cluster
        cluster = {'id': len(self.clusters) + 1, 'x': x, 'y': y}
        self.clusters.append(cluster)
        self.get_logger().info(
            f'新目标点 T{cluster["id"]} ({x:.3f}, {y:.3f})，'
            f'{self.snap_radius * 100:.0f} cm 内再点算同一点')
        return cluster

    def is_still(self):
        """时间窗内的位移离散度是否小于阈值。样本不够返回 None（还不知道）。"""
        if len(self.history) < 5:
            return None
        window = list(self.history)
        if window[-1][0] - window[0][0] < self.still_window * 0.8:
            return None
        mean_x = sum(item[1] for item in window) / len(window)
        mean_y = sum(item[2] for item in window) / len(window)
        spread = max(math.hypot(item[1] - mean_x, item[2] - mean_y)
                     for item in window)
        last_yaw = window[-1][3]
        yaw_spread = max(abs(wrap_angle(item[3] - last_yaw)) for item in window)
        return spread <= self.still_pos_eps and yaw_spread <= self.still_yaw_eps

    def tick(self):
        pose = self.lookup_pose()
        now = time.monotonic()
        if pose is None:
            self.state_text = 'NO TF map -> base_footprint (AMCL not localized?)'
            return

        # 静止判定用时间窗离散度：AMCL 静止时也会厘米级跳变，瞬时速度判不出来
        self.history.append((now, pose[0], pose[1], pose[2]))
        while self.history and now - self.history[0][0] > self.still_window:
            self.history.popleft()

        still_now = self.is_still()
        if still_now is True:
            if self.still_since is None:
                self.still_since = now
        elif still_now is False:
            self.seen_motion = True
            self.still_since = None

        if self.active is None:
            if self.runs:
                self.state_text = (
                    f'IDLE - {len(self.runs)} runs done, click to add run '
                    f'{len(self.runs) + 1}')
            return

        run = self.active
        elapsed = now - run['t0']
        gx, gy, _ = run['goal']
        dist = math.hypot(pose[0] - gx, pose[1] - gy)
        still_for = (now - self.still_since) if self.still_since is not None else 0.0

        if dist <= self.arrive_radius and still_for >= self.settle_time:
            self.capture(pose, dist)
            return

        if elapsed >= self.run_timeout:
            self.finish_run(ok=False, reason='timeout')
            return

        if not self.seen_motion and elapsed >= self.start_timeout:
            if dist <= self.arrive_radius:
                self.capture(pose, dist)     # 目标就在原地，没动也算到点
            else:
                self.finish_run(ok=False, reason='never moved')
            return

        if (self.seen_motion and still_for >= self.stall_timeout
                and dist > self.arrive_radius):
            self.finish_run(ok=False, reason=f'stalled {dist * 100:.0f}cm short')
            return

        if self.seen_motion:
            self.state_text = (
                f'RUN {run["index"]}/T{run["cluster"]} moving, {dist * 100:.0f}cm to go')
        else:
            self.state_text = f'RUN {run["index"]}/T{run["cluster"]} waiting to start'

    def capture(self, pose, dist):
        run = self.active
        gx, gy, gyaw = run['goal']
        sx, sy, syaw = pose
        dx = sx - gx
        dy = sy - gy
        # 按目标朝向分解：纵向沿目标朝向，横向垂直它
        longitudinal = dx * math.cos(gyaw) + dy * math.sin(gyaw)
        lateral = -dx * math.sin(gyaw) + dy * math.cos(gyaw)
        yaw_err = wrap_angle(syaw - gyaw)

        entry = {
            'index': run['index'],
            'cluster': run['cluster'],
            'goal_x': round(gx, 4), 'goal_y': round(gy, 4),
            'goal_yaw': round(gyaw, 4),
            'stop_x': round(sx, 4), 'stop_y': round(sy, 4),
            'stop_yaw': round(syaw, 4),
            'dx': round(dx, 4), 'dy': round(dy, 4),
            'dist': round(dist, 4),
            'longitudinal': round(longitudinal, 4),
            'lateral': round(lateral, 4),
            'yaw_err': round(yaw_err, 4),
            'elapsed': round(time.monotonic() - run['t0'], 2),
            'ok': True,
        }
        self.runs.append(entry)
        self.active = None

        self.get_logger().info(
            f'#{entry["index"]} T{entry["cluster"]} 到达：偏差 {dist * 1000:.0f} mm'
            f'（纵向 {longitudinal * 1000:+.0f}  横向 {lateral * 1000:+.0f}）'
            f'  朝向 {math.degrees(yaw_err):+.1f}°')
        self.save_report()
        self.log_summary()

    def finish_run(self, ok, reason):
        run = self.active
        self.active = None
        if run is None:
            return
        self.runs.append({
            'index': run['index'], 'cluster': run['cluster'],
            'goal_x': round(run['goal'][0], 4), 'goal_y': round(run['goal'][1], 4),
            'goal_yaw': round(run['goal'][2], 4),
            'stop_x': None, 'stop_y': None, 'stop_yaw': None,
            'dx': None, 'dy': None, 'dist': None,
            'longitudinal': None, 'lateral': None, 'yaw_err': None,
            'elapsed': round(time.monotonic() - run['t0'], 2),
            'ok': False, 'reason': reason,
        })
        self.get_logger().warn(f'第 {run["index"]} 趟未计入：{reason}')
        self.save_report()

    # ------------------------------------------------------------------ 统计

    def cluster_stats(self):
        stats = []
        for cluster in self.clusters:
            points = [(run['stop_x'], run['stop_y'], run['dist'])
                      for run in self.runs
                      if run.get('ok') and run['cluster'] == cluster['id']]
            if not points:
                continue
            n = len(points)
            mean_x = sum(p[0] for p in points) / n
            mean_y = sum(p[1] for p in points) / n
            radial = [math.hypot(p[0] - mean_x, p[1] - mean_y) for p in points]
            dists = [p[2] for p in points]
            stats.append({
                'target': cluster['id'],
                'target_x': round(cluster['x'], 4),
                'target_y': round(cluster['y'], 4),
                'n': n,
                'mean_offset_mm': round(1000.0 * sum(dists) / n, 1),
                'std_x_mm': round(1000.0 * math.sqrt(
                    sum((p[0] - mean_x) ** 2 for p in points) / n), 1),
                'std_y_mm': round(1000.0 * math.sqrt(
                    sum((p[1] - mean_y) ** 2 for p in points) / n), 1),
                'rms_radial_mm': round(1000.0 * math.sqrt(
                    sum(r * r for r in radial) / n), 1),
                'max_radial_mm': round(1000.0 * max(radial), 1),
            })
        return stats

    def overall_stats(self):
        ok_runs = [run for run in self.runs if run.get('ok')]
        if not ok_runs:
            return {'runs': len(self.runs), 'ok_runs': 0}
        dists = [run['dist'] for run in ok_runs]
        lats = [abs(run['lateral']) for run in ok_runs]
        yaw_errs = [abs(math.degrees(run['yaw_err'])) for run in ok_runs]
        return {
            'runs': len(self.runs),
            'ok_runs': len(ok_runs),
            'targets': len(self.clusters),
            'mean_offset_mm': round(1000.0 * sum(dists) / len(dists), 1),
            'max_offset_mm': round(1000.0 * max(dists), 1),
            'mean_abs_lateral_mm': round(1000.0 * sum(lats) / len(lats), 1),
            'max_abs_lateral_mm': round(1000.0 * max(lats), 1),
            'mean_abs_yaw_deg': round(sum(yaw_errs) / len(yaw_errs), 2),
            'max_abs_yaw_deg': round(max(yaw_errs), 2),
        }

    def log_summary(self):
        stats = self.cluster_stats()
        overall = self.overall_stats()
        self.get_logger().info('---------- 精度汇总 ----------')
        for item in stats:
            self.get_logger().info(
                f'T{item["target"]}  n={item["n"]}  平均偏差 {item["mean_offset_mm"]:.0f} mm'
                f'  离散 RMS {item["rms_radial_mm"]:.0f} mm'
                f'  最大 {item["max_radial_mm"]:.0f} mm')
        if overall.get('ok_runs'):
            self.get_logger().info(
                f'全部 {overall["ok_runs"]} 趟：平均 {overall["mean_offset_mm"]:.0f} mm，'
                f'最大 {overall["max_offset_mm"]:.0f} mm，'
                f'横向平均 {overall["mean_abs_lateral_mm"]:.0f} mm')
        self.get_logger().info('------------------------------')

    # ------------------------------------------------------------------ 落盘

    def report_paths(self):
        base = os.path.join(self.out_dir, self.report_name)
        return base + '.yaml', base + '.csv'

    def save_report(self):
        yaml_path, csv_path = self.report_paths()
        os.makedirs(self.out_dir, exist_ok=True)
        payload = {
            'frame_id': self.map_frame,
            'generated': time.strftime('%Y-%m-%d %H:%M:%S'),
            'note': 'distance is measured against the goal published on '
                    '/goal_pose; nav2 xy_goal_tolerance is 0.10 m',
            'summary': self.overall_stats(),
            'per_target': self.cluster_stats(),
            'runs': self.runs,
        }
        with open(yaml_path, 'w', encoding='utf-8') as handle:
            yaml.safe_dump(payload, handle, sort_keys=False, allow_unicode=True)

        fields = ['index', 'cluster', 'ok', 'reason',
                  'goal_x', 'goal_y', 'goal_yaw',
                  'stop_x', 'stop_y', 'stop_yaw',
                  'dx', 'dy', 'dist', 'longitudinal', 'lateral', 'yaw_err', 'elapsed']
        with open(csv_path, 'w', encoding='utf-8', newline='') as handle:
            writer = csv.DictWriter(handle, fieldnames=fields, extrasaction='ignore')
            writer.writeheader()
            for run in self.runs:
                writer.writerow(run)

    def on_reset(self, request, response):
        self.runs.clear()
        self.clusters.clear()
        self.active = None
        self.save_report()
        self.publish_markers()
        response.success = True
        response.message = 'cleared'
        return response

    def on_save(self, request, response):
        self.save_report()
        yaml_path, csv_path = self.report_paths()
        response.success = True
        response.message = f'{yaml_path} , {csv_path}'
        return response

    def on_abort(self, request, response):
        if self.active is None:
            response.success = False
            response.message = 'no active run'
            return response
        self.finish_run(ok=False, reason='aborted')
        response.success = True
        response.message = 'aborted'
        return response

    # ------------------------------------------------------------------ RViz

    def color_for(self, distance_m):
        marker = Marker()
        millimetres = distance_m * 1000.0
        if millimetres < self.green_mm:
            marker.color.r, marker.color.g, marker.color.b = 0.1, 0.9, 0.2
        elif millimetres < self.yellow_mm:
            marker.color.r, marker.color.g, marker.color.b = 1.0, 0.85, 0.1
        else:
            marker.color.r, marker.color.g, marker.color.b = 1.0, 0.15, 0.15
        marker.color.a = 1.0
        return marker

    def text_marker(self, text, x, y, z, size, ident, rgba, ns='acc_text'):
        marker = Marker()
        marker.header.frame_id = self.map_frame
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = ns
        marker.id = ident
        marker.type = Marker.TEXT_VIEW_FACING
        marker.action = Marker.ADD
        marker.pose.position.x = x
        marker.pose.position.y = y
        marker.pose.position.z = z
        marker.pose.orientation.w = 1.0
        marker.scale.z = size
        marker.color.r, marker.color.g, marker.color.b, marker.color.a = rgba
        marker.text = text
        return marker

    def publish_markers(self):
        now = self.get_clock().now().to_msg()
        array = MarkerArray()

        for cluster in self.clusters:
            ring = Marker()
            ring.header.frame_id = self.map_frame
            ring.header.stamp = now
            ring.ns = 'acc_target_ring'
            ring.id = cluster['id']
            ring.type = Marker.LINE_STRIP
            ring.action = Marker.ADD
            ring.pose.position.x = cluster['x']
            ring.pose.position.y = cluster['y']
            ring.pose.position.z = 0.02
            ring.pose.orientation.w = 1.0
            ring.scale.x = 0.02
            ring.color.r, ring.color.g, ring.color.b, ring.color.a = 0.9, 0.9, 0.9, 0.45
            steps = 48
            for i in range(steps + 1):
                theta = 2.0 * math.pi * i / steps
                point = PoseStamped().pose
                point.position.x = self.arrive_radius * math.cos(theta)
                point.position.y = self.arrive_radius * math.sin(theta)
                point.position.z = 0.0
                ring.points.append(point.position)
            array.markers.append(ring)

            array.markers.append(self.text_marker(
                f'T{cluster["id"]}', cluster['x'], cluster['y'], 0.55, 0.30,
                1000 + cluster['id'], (1.0, 1.0, 1.0, 1.0), ns='acc_target_label'))

        for run in self.runs:
            if not run.get('ok'):
                continue
            arrow = self.color_for(run['dist'])
            arrow.header.frame_id = self.map_frame
            arrow.header.stamp = now
            arrow.ns = 'acc_stop'
            arrow.id = run['index']
            arrow.type = Marker.ARROW
            arrow.action = Marker.ADD
            arrow.pose.position.x = run['stop_x']
            arrow.pose.position.y = run['stop_y']
            arrow.pose.position.z = 0.06
            arrow.pose.orientation.z = math.sin(run['stop_yaw'] / 2.0)
            arrow.pose.orientation.w = math.cos(run['stop_yaw'] / 2.0)
            arrow.scale.x = 0.34
            arrow.scale.y = 0.055
            arrow.scale.z = 0.055
            array.markers.append(arrow)

            line = self.color_for(run['dist'])
            line.header.frame_id = self.map_frame
            line.header.stamp = now
            line.ns = 'acc_error_line'
            line.id = run['index']
            line.type = Marker.LINE_STRIP
            line.action = Marker.ADD
            line.pose.orientation.w = 1.0
            line.scale.x = 0.012
            for x, y in ((run['goal_x'], run['goal_y']),
                         (run['stop_x'], run['stop_y'])):
                point = PoseStamped().pose
                point.position.x = x
                point.position.y = y
                point.position.z = 0.02
                line.points.append(point.position)
            array.markers.append(line)

            array.markers.append(self.text_marker(
                f'{run["index"]}: {run["dist"] * 1000:.0f}mm',
                run['stop_x'], run['stop_y'], 0.42, 0.22,
                2000 + run['index'], (arrow.color.r, arrow.color.g, arrow.color.b, 1.0)))

        # 顶部 HUD：状态 + 每个目标的统计
        xs = [cluster['x'] for cluster in self.clusters]
        ys = [cluster['y'] for cluster in self.clusters]
        for run in self.runs:
            if run.get('ok'):
                xs.append(run['stop_x'])
                ys.append(run['stop_y'])
        if xs:
            hud_x = min(xs) - 0.6
            hud_y = max(ys) + 0.9
            lines = [(self.state_text, (0.0, 1.0, 1.0, 1.0))]
            for item in self.cluster_stats():
                lines.append((
                    f'T{item["target"]} n={item["n"]} '
                    f'mean={item["mean_offset_mm"]:.0f} '
                    f'rms={item["rms_radial_mm"]:.0f} '
                    f'max={item["max_radial_mm"]:.0f} mm',
                    (1.0, 1.0, 1.0, 1.0)))
            for offset, (text, rgba) in enumerate(lines):
                array.markers.append(self.text_marker(
                    text, hud_x, hud_y - 0.30 * offset, 0.8, 0.22,
                    9000 + offset, rgba, ns='acc_hud'))

        self.marker_pub.publish(array)


def main(args=None):
    rclpy.init(args=args)
    node = AccTest()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
