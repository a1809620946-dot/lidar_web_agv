#!/usr/bin/env python3
"""Sample stationary localization drift on the S100.

Records /amcl_pose, /odom, /odom_combined and TF map->base_footprint.  Run it
with the robot parked; the summary prints the max deviation from the first
sample and every AMCL update jump.  A healthy parked robot should stay at
0.0000 in all four sources (AMCL may simply not publish, which is fine).

Usage on the board:
    source /opt/ros/humble/setup.bash
    source ~/wheeltec_ros2/install/setup.bash
    python3 drift_probe.py --seconds 60
"""

import argparse
import math
import os
import time

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data)
import tf2_ros


def yaw_of(q):
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class Probe(Node):
    def __init__(self, seconds):
        super().__init__('drift_probe')
        self.seconds = float(seconds)
        self.amcl = None
        self.odom = None
        self.odom_combined = None
        self.samples = []
        qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(
            PoseWithCovarianceStamped, '/amcl_pose', self.on_amcl, qos)
        self.create_subscription(
            Odometry, '/odom', self.on_odom, qos_profile_sensor_data)
        self.create_subscription(
            Odometry, '/odom_combined', self.on_combined,
            qos_profile_sensor_data)
        self.buffer = tf2_ros.Buffer()
        self.listener = tf2_ros.TransformListener(self.buffer, self)
        self.started = time.monotonic()
        self.create_timer(2.0, self.tick)
        self.create_timer(self.seconds + 1.0, self.finish)
        print('t_s,amcl_age,amcl_x,amcl_y,amcl_yaw,odom_x,odom_y,odom_yaw,'
              'oc_x,oc_y,oc_yaw,tf_x,tf_y,tf_yaw', flush=True)

    def on_amcl(self, msg):
        p = msg.pose.pose
        self.amcl = {
            'at': time.monotonic(),
            'x': p.position.x, 'y': p.position.y,
            'yaw': yaw_of(p.orientation),
        }

    def on_odom(self, msg):
        p = msg.pose.pose
        self.odom = {
            'x': p.position.x, 'y': p.position.y,
            'yaw': yaw_of(p.orientation),
        }

    def on_combined(self, msg):
        p = msg.pose.pose
        self.odom_combined = {
            'x': p.position.x, 'y': p.position.y,
            'yaw': yaw_of(p.orientation),
        }

    def tf_pose(self):
        try:
            tr = self.buffer.lookup_transform(
                'map', 'base_footprint', rclpy.time.Time())
        except Exception:
            return None
        t = tr.transform.translation
        r = tr.transform.rotation
        return {'x': t.x, 'y': t.y, 'yaw': yaw_of(r)}

    def tick(self):
        now = time.monotonic()
        tf = self.tf_pose()
        amcl_age = (now - self.amcl['at']) if self.amcl else None
        row = {
            't': now - self.started,
            'amcl_age': amcl_age,
            'amcl': self.amcl,
            'odom': self.odom,
            'oc': self.odom_combined,
            'tf': tf,
        }
        self.samples.append(row)

        def value(item, key, digits=4):
            return '' if not item else f'{item[key]:.{digits}f}'

        print(
            f"{row['t']:.1f},{'' if amcl_age is None else f'{amcl_age:.2f}'},"
            f"{value(self.amcl, 'x')},{value(self.amcl, 'y')},"
            f"{value(self.amcl, 'yaw')},"
            f"{value(self.odom, 'x')},{value(self.odom, 'y')},"
            f"{value(self.odom, 'yaw')},"
            f"{value(self.odom_combined, 'x')},"
            f"{value(self.odom_combined, 'y')},"
            f"{value(self.odom_combined, 'yaw')},"
            f"{value(tf, 'x')},{value(tf, 'y')},{value(tf, 'yaw')}",
            flush=True)

    def finish(self):
        print('--- summary (max abs deviation from first valid sample) ---',
              flush=True)
        for key in ('amcl', 'odom', 'oc', 'tf'):
            first = None
            last = None
            max_dx = max_dy = max_dyaw = 0.0
            count = 0
            for row in self.samples:
                item = row[key]
                if not item:
                    continue
                count += 1
                if first is None:
                    first = item
                last = item
                max_dx = max(max_dx, abs(item['x'] - first['x']))
                max_dy = max(max_dy, abs(item['y'] - first['y']))
                dyaw = math.atan2(
                    math.sin(item['yaw'] - first['yaw']),
                    math.cos(item['yaw'] - first['yaw']))
                max_dyaw = max(max_dyaw, abs(dyaw))
            if first and last:
                end_dx = last['x'] - first['x']
                end_dy = last['y'] - first['y']
                end_dyaw = math.atan2(
                    math.sin(last['yaw'] - first['yaw']),
                    math.cos(last['yaw'] - first['yaw']))
                print(
                    f'{key}: samples={count} max_dx={max_dx:.4f} '
                    f'max_dy={max_dy:.4f} max_dyaw={max_dyaw:.4f} '
                    f'end_dx={end_dx:.4f} end_dy={end_dy:.4f} '
                    f'end_dyaw={end_dyaw:.4f}', flush=True)
            else:
                print(f'{key}: samples={count}', flush=True)

        print('--- AMCL update jumps ---', flush=True)
        prev = None
        for row in self.samples:
            item = row['amcl']
            if not item or item is prev:
                continue
            if prev is not None:
                dx = item['x'] - prev['x']
                dy = item['y'] - prev['y']
                dyaw = math.atan2(
                    math.sin(item['yaw'] - prev['yaw']),
                    math.cos(item['yaw'] - prev['yaw']))
                print(
                    f'jump dx={dx:.4f} dy={dy:.4f} dyaw={dyaw:.4f}',
                    flush=True)
            prev = item
        os._exit(0)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seconds', type=float, default=60.0)
    args = parser.parse_args()
    rclpy.init()
    node = Probe(args.seconds)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
