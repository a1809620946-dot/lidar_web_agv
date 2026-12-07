#!/usr/bin/env python3
"""ROS-level fault matrix for the V2.1 localization gate (F01-F06, F16).

Runs on an isolated domain and never touches the chassis::

    ROS_DOMAIN_ID=99 ros2 run simple_follower_ros2 tf_fault_matrix

It publishes the two dynamic edges of the localization chain itself, feeds a
real ``tf2_ros.Buffer`` through the same code path as the controller, and
asserts the health model's verdict for each injected fault.  This is the
integration half of the F-matrix; ``test_localization_health.py`` covers the
same rules as pure logic.

No message is ever published on ``/cmd_vel``, no service is called and no
chassis device is opened.  ``ROS_DOMAIN_ID`` isolates topics only - it does not
isolate CPU or devices, so this must not be run on a vehicle in use.
"""

from __future__ import annotations

import argparse
import json
import os
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from geometry_msgs.msg import TransformStamped
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer

from simple_follower_ros2.localization_health import (
    CLOCK_JUMP,
    EDGE_STALE,
    OK,
    TF_INVALID_POSE,
    TF_STALE,
    TF_UNAVAILABLE,
    LocalizationTracker,
    Thresholds,
)

EDGES = (('map', 'odom_combined'), ('odom_combined', 'base_footprint'))


def _transform(parent, child, stamp, x=0.0, y=0.0, yaw=0.0):
    message = TransformStamped()
    message.header.stamp.sec = int(stamp)
    message.header.stamp.nanosec = int((stamp - int(stamp)) * 1e9)
    message.header.frame_id = parent
    message.child_frame_id = child
    message.transform.translation.x = x
    message.transform.translation.y = y
    message.transform.rotation.z = yaw
    message.transform.rotation.w = 1.0
    return message


class FaultMatrix(Node):
    def __init__(self):
        super().__init__('tf_fault_matrix')
        qos = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.VOLATILE)
        self.pub = self.create_publisher(TFMessage, '/tf', qos)
        self.buffer = Buffer()
        self.tracker = LocalizationTracker(
            thresholds=Thresholds(), session='fault-matrix',
            required_edges=EDGES)
        self.create_subscription(TFMessage, '/tf', self._on_tf, qos)
        self.results = []

    # -- plumbing ------------------------------------------------------
    def _on_tf(self, message):
        now = time.monotonic()
        for transform in message.transforms:
            parent = transform.header.frame_id.lstrip('/')
            child = transform.child_frame_id.lstrip('/')
            if (parent, child) in EDGES:
                stamp = (float(transform.header.stamp.sec)
                         + float(transform.header.stamp.nanosec) / 1e9)
                self.tracker.on_edge(parent, child, stamp, now,
                                     source=parent)
            try:
                self.buffer.set_transform(transform, 'default_authority')
            except Exception:  # noqa: BLE001
                return

    def publish(self, stamp, yaw=0.0):
        message = TFMessage()
        # Same translation on both edges so the composed pose is finite.
        message.transforms = [
            _transform('map', 'odom_combined', stamp, 1.0, 2.0),
            _transform('odom_combined', 'base_footprint', stamp, 0.0, 0.0,
                       yaw),
        ]
        self.pub.publish(message)

    def spin_for(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.005)

    def read_pose(self):
        try:
            transform = self.buffer.lookup_transform(
                'map', 'base_footprint', Time())
        except Exception as error:  # noqa: BLE001
            return None, None, str(error)
        stamp = (float(transform.header.stamp.sec)
                 + float(transform.header.stamp.nanosec) / 1e9)
        pose = (transform.transform.translation.x,
                transform.transform.translation.y,
                transform.transform.rotation.z)
        return pose, stamp, ''

    def ros_now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def sample(self, now_ros=None, pose_override=None):
        pose, stamp, error = self.read_pose()
        if pose_override is not None:
            pose = pose_override
        now_ros = (self.get_clock().now().nanoseconds / 1e9
                   if now_ros is None else now_ros)
        now_mono = time.monotonic()
        self.tracker.on_query(
            now_ros, now_mono, stamp=stamp, pose=pose,
            ok=pose is not None and not error, error=error, elapsed=0.001)
        return self.tracker.evaluate(now_ros, now_mono)

    def record(self, case, expect, result, note=''):
        ok = result.code == expect
        self.results.append({
            'case': case, 'expect': expect, 'actual': result.code,
            'pass': ok, 'detail': result.detail, 'note': note,
            'metrics': {k: result.metrics.get(k) for k in
                        ('combined_age_s', 'progress_silence_s',
                         'clock_delta_s')},
        })
        status = 'PASS' if ok else 'FAIL'
        print(f'{case:6} expect={expect:15} actual={result.code:15} {status} '
              f'{result.detail}', flush=True)

    # -- cases ---------------------------------------------------------
    def run(self):
        thresholds = self.tracker.thresholds

        # Baseline: a healthy, progressing chain.
        for _ in range(20):
            self.publish(self.get_clock().now().nanoseconds / 1e9)
            self.spin_for(0.05)
        self.record('F00', OK, self.sample(), 'healthy baseline')

        # F01: a chain whose newest sample is older than the limit.  The
        # buffer must start empty: tf2 keeps the newer transform it already
        # has, so "publishing an old stamp" alone would change nothing.
        self.buffer.clear()
        self.tracker = LocalizationTracker(
            thresholds=Thresholds(), session='fault-matrix-1',
            required_edges=EDGES)
        base = self.ros_now()
        for _ in range(8):
            self.publish(base - 0.9)
            self.spin_for(0.05)
        result = self.sample(now_ros=self.ros_now())
        self.record('F01', TF_STALE, result,
                    f'newest stamp 0.9s old, limit '
                    f'{thresholds.combined_max_age}s')

        # F03: the same old frame replayed at 20 Hz must not refresh progress.
        for _ in range(8):
            self.publish(base - 0.9)
            self.spin_for(0.05)
        result = self.sample(now_ros=self.ros_now())
        self.record('F03', TF_STALE, result,
                    'replayed stamp; callback_silence stays small')
        progress = result.metrics.get('progress_silence_s') or 0.0
        self.results.append({
            'case': 'F03b', 'expect': '>=0.3',
            'actual': round(progress, 3), 'pass': progress >= 0.3,
            'detail': 'progress_silence on a replayed frame',
            'note': '', 'metrics': {},
        })
        print('F03b   progress_silence={:.3f}s {}'.format(
            progress, 'PASS' if progress >= 0.3 else 'FAIL'), flush=True)

        # F04: AMCL stamps map->odom in the future by transform_tolerance.
        # The composed chain is still bounded by the real-time odometry edge,
        # so a legitimate future stamp must not be reported as TF_FUTURE.
        self.tracker = LocalizationTracker(
            thresholds=Thresholds(amcl_future_tolerance=1.0),
            session='fault-matrix-4a', required_edges=EDGES)
        for _ in range(6):
            now = self.get_clock().now().nanoseconds / 1e9
            message = TFMessage()
            message.transforms = [
                _transform('map', 'odom_combined', now + 0.9, 1.0, 2.0),
                _transform('odom_combined', 'base_footprint', now)]
            self.pub.publish(message)
            self.spin_for(0.05)
            self.sample(now_ros=now)
        self.record('F04', OK, self.sample(),
                    'map edge stamped +0.9s; composed chain stays sane')

        # F05: a publisher that stops is not masked by the remaining edges.
        # The edge limit is tightened on purpose: with both limits at 0.75 s
        # the composed age fires first, which would hide whether the edge guard
        # itself works.  ROS time is used consistently here - mixing synthetic
        # and real ``now`` is indistinguishable from a clock jump.
        self.buffer.clear()
        self.tracker = LocalizationTracker(
            thresholds=Thresholds(edge_max_silence=0.3),
            session='fault-matrix-5', required_edges=EDGES)
        start = self.ros_now()
        frozen = start
        for _ in range(8):
            frozen = self.ros_now()
            self.publish(frozen)
            self.spin_for(0.03)
            self.sample()
        deadline = time.monotonic() + 0.45
        while time.monotonic() < deadline:
            message = TFMessage()
            message.transforms = [
                _transform('odom_combined', 'base_footprint', frozen)]
            self.pub.publish(message)
            self.spin_for(0.02)
        self.record('F05', EDGE_STALE, self.sample(),
                    'map edge silent >0.3s while composed age stays <0.75s')

        # F02: a required edge disappears entirely -> the chain is unavailable.
        self.tracker = LocalizationTracker(
            thresholds=Thresholds(), session='fault-matrix-2',
            required_edges=EDGES)
        self.buffer.clear()
        for _ in range(4):
            message = TFMessage()
            message.transforms = [
                _transform('odom_combined', 'base_footprint',
                           self.get_clock().now().nanoseconds / 1e9)]
            self.pub.publish(message)
            self.spin_for(0.05)
        self.record('F02', TF_UNAVAILABLE, self.sample(),
                    'map->odom_combined never observed')

        # F06: a non-finite pose is rejected even with a fresh stamp.
        self.tracker = LocalizationTracker(
            thresholds=Thresholds(), session='fault-matrix-3',
            required_edges=EDGES)
        for _ in range(20):
            self.publish(self.get_clock().now().nanoseconds / 1e9)
            self.spin_for(0.02)
        self.record('F06', TF_INVALID_POSE,
                    self.sample(pose_override=(float('nan'), 0.0, 0.0)),
                    'NaN translation')

        # F16: ROS clock jumps forward relative to the monotonic clock.
        self.tracker = LocalizationTracker(
            thresholds=Thresholds(), session='fault-matrix-4',
            required_edges=EDGES)
        now_ros = self.get_clock().now().nanoseconds / 1e9
        for index in range(10):
            now_ros += 0.05
            self.publish(now_ros)
            self.spin_for(0.05)
            self.sample(now_ros=now_ros)
        self.record('F16', CLOCK_JUMP,
                    self.sample(now_ros=now_ros + 0.5),
                    'ROS now stepped +0.5s against monotonic')

        return self.results


def main(argv=None):
    parser = argparse.ArgumentParser(description='S100 V2.1 tf fault matrix')
    parser.add_argument('--output', default=None)
    args = parser.parse_args(argv)

    rclpy.init()
    node = FaultMatrix()
    passed = 0
    total = 0
    try:
        node.spin_for(0.5)          # discovery
        results = node.run()
        passed = sum(1 for item in results if item['pass'])
        total = len(results)
        report = {
            'schema': 's100.tf_fault_matrix/1',
            'cases': results,
            'passed': passed,
            'total': total,
            'domain_id': os.environ.get('ROS_DOMAIN_ID', '0'),
        }
        print(json.dumps(report, indent=2, ensure_ascii=False))
        if args.output:
            from simple_follower_ros2.motion_trace import write_json
            write_json(args.output, report)
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return 0 if total and passed == total else 1


if __name__ == '__main__':
    sys.exit(main())
