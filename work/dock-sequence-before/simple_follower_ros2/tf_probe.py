#!/usr/bin/env python3
"""Independent read-only observer for the S100 V2.1 localization work.

Channel B of the dual-channel evidence: a separate process with its own TF
buffer that only subscribes.  It never creates a publisher, never calls a
control service and never touches the chassis.

Usage on the board::

    ros2 run simple_follower_ros2 tf_probe -- \
        --seconds 600 --run-dir ~/s100_data/diagnostics/tf-v21/<run_id>

The probe answers "did the data itself get old, and when", while the
controller's own trace answers "what did the control thread see".  Correlating
the two is only valid on the same boot: ``boot_id`` is recorded for that reason
and monotonic values from different boots must not be subtracted.
"""

from __future__ import annotations

import argparse
import importlib
import json
import math
from pathlib import Path
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)

from simple_follower_ros2.localization_health import OK, classify_tf_error
from simple_follower_ros2.motion_trace import (
    TraceWriter,
    boot_id,
    iso_now,
    system_sample,
    write_json,
)

REQUIRED_EDGES = (('map', 'odom_combined'), ('odom_combined', 'base_footprint'))
SLOW_QUERY_MS = 50.0
EDGE_MAX_SILENCE = 0.75      # mirrors localization_health.Thresholds
MAX_SAMPLES = 200000


def _stamp_of(message):
    stamp = message.header.stamp
    return float(stamp.sec) + float(stamp.nanosec) / 1e9


def _percentiles(values, points=(0.5, 0.95, 0.99)):
    if not values:
        return {f'p{int(round(point * 100))}': None for point in points}
    ordered = sorted(values)
    result = {}
    for point in points:
        index = min(len(ordered) - 1, int(round(point * (len(ordered) - 1))))
        result[f'p{int(round(point * 100))}'] = ordered[index]
    return result


class StreamStats:
    """Arrival statistics for one subscribed topic."""

    def __init__(self, topic):
        self.topic = topic
        self.count = 0
        self.first_mono = None
        self.last_mono = None
        self.last_stamp = None
        self.max_gap = 0.0
        self.gaps = []
        self.duplicates = 0
        self.backward = 0
        self.last_age = None

    def on_message(self, mono, stamp=None, now_ros=None):
        self.count += 1
        if self.first_mono is None:
            self.first_mono = mono
        elif self.last_mono is not None:
            gap = mono - self.last_mono
            if gap > self.max_gap:
                self.max_gap = gap
            if gap > 0.5:
                self.gaps.append(round(gap, 3))
        self.last_mono = mono
        if stamp is not None and now_ros is not None:
            self.last_age = now_ros - stamp
        if stamp is None:
            return
        if self.last_stamp is not None:
            if abs(stamp - self.last_stamp) <= 1e-9:
                self.duplicates += 1
            elif stamp < self.last_stamp:
                self.backward += 1
        self.last_stamp = stamp

    def summary(self, now_mono):
        duration = 0.0
        if self.first_mono is not None:
            duration = max(0.0, now_mono - self.first_mono)
        return {
            'topic': self.topic,
            'count': self.count,
            'duration_s': round(duration, 3),
            'rate_hz': round(self.count / duration, 2) if duration > 0 else None,
            'age_s': (round(now_mono - self.last_mono, 4)
                      if self.last_mono is not None else None),
            'source_age_s': (round(self.last_age, 4)
                             if self.last_age is not None else None),
            'max_gap_s': round(self.max_gap, 4),
            'gaps_over_0_5s': self.gaps[:50],
            'duplicate_stamps': self.duplicates,
            'backward_stamps': self.backward,
        }


class EdgeStats:
    def __init__(self, frame_id, child_frame_id):
        self.frame_id = frame_id
        self.child_frame_id = child_frame_id
        self.count = 0
        self.new = 0
        self.last_stamp = None
        self.last_mono = None
        self.last_new_mono = None
        self.max_silence = 0.0
        self.last_age = None

    def key(self):
        return f'{self.frame_id}->{self.child_frame_id}'

    def on_message(self, mono, stamp, now_ros=None):
        self.count += 1
        if self.last_mono is not None:
            self.max_silence = max(self.max_silence, mono - self.last_mono)
        self.last_mono = mono
        if stamp is None or not math.isfinite(stamp) or stamp <= 0.0:
            return
        if now_ros is not None:
            self.last_age = now_ros - stamp
        if self.last_stamp is not None and stamp <= self.last_stamp + 1e-9:
            return
        self.last_stamp = stamp
        self.new += 1
        self.last_new_mono = mono

    def summary(self, now_mono):
        return {
            'edge': self.key(),
            'count': self.count,
            'new_stamps': self.new,
            'stamp': self.last_stamp,
            'source_age_s': (round(self.last_age, 4)
                             if self.last_age is not None else None),
            'callback_silence_s': (round(now_mono - self.last_mono, 4)
                                   if self.last_mono else None),
            'progress_silence_s': (round(now_mono - self.last_new_mono, 4)
                                   if self.last_new_mono else None),
            'max_silence_s': round(self.max_silence, 4),
            'healthy': bool(
                self.last_new_mono is not None
                and now_mono - self.last_new_mono <= EDGE_MAX_SILENCE),
        }


class TfProbe(Node):
    """Subscribing-only collector; no publishers are created anywhere."""

    def __init__(self, query_hz=20.0, trace=None):
        super().__init__('tf_probe')
        self.trace = trace
        self.started_mono = time.monotonic()
        self.started_iso = iso_now()
        self.streams = {}
        self.edges = {}
        for frame_id, child_frame_id in REQUIRED_EDGES:
            self.edges[(frame_id, child_frame_id)] = EdgeStats(
                frame_id, child_frame_id)
        self.query_ages = []
        self.query_latency_ms = []
        self.query_errors = {}
        self.query_count = 0
        self.first_chain_mono = None
        self.first_chain_wall = None
        self.edge_values = {}
        self.cmd_vel_last_mono = 0.0
        self.mission_phase = 'unknown'
        self.last_query_emit = 0.0
        self.last_system_emit = 0.0
        self._setup_subscriptions()
        from tf2_ros import Buffer, TransformListener
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.query_period = 1.0 / max(1.0, float(query_hz))
        self.get_logger().info(
            'tf_probe is read-only: subscriptions only, no publishers')

    # -- subscriptions -------------------------------------------------
    def _setup_subscriptions(self):
        sensor_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST, depth=10,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE)
        tf_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST, depth=100,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE)
        static_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST, depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL)
        reliable = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=20)

        self._subscribe('/tf', 'tf2_msgs/msg/TFMessage', self._on_tf, tf_qos)
        self._subscribe('/tf_static', 'tf2_msgs/msg/TFMessage',
                        self._on_tf_static, static_qos)
        self._subscribe('/scan', 'sensor_msgs/msg/LaserScan',
                        self._on_stamped('/scan'), sensor_qos)
        self._subscribe('/odom', 'nav_msgs/msg/Odometry',
                        self._on_stamped('/odom'), reliable)
        self._subscribe('/odom_combined', 'nav_msgs/msg/Odometry',
                        self._on_stamped('/odom_combined'), reliable)
        self._subscribe('/imu/data_raw', 'sensor_msgs/msg/Imu',
                        self._on_stamped('/imu/data_raw'), sensor_qos)
        self._subscribe('/imu/data_ekf', 'sensor_msgs/msg/Imu',
                        self._on_stamped('/imu/data_ekf'), reliable)
        self._subscribe('/imu_bias/policy_ack', 'std_msgs/msg/String',
                        self._on_stamped('/imu_bias/policy_ack'), reliable)
        self._subscribe('/motion/imu_policy', 'std_msgs/msg/String',
                        self._on_stamped('/motion/imu_policy'), reliable)
        self._subscribe('/amcl_pose',
                        'geometry_msgs/msg/PoseWithCovarianceStamped',
                        self._on_stamped('/amcl_pose'), sensor_qos)
        self._subscribe('/cmd_vel', 'geometry_msgs/msg/Twist',
                        self._on_cmd_vel, reliable)

    def _subscribe(self, topic, type_name, callback, qos):
        module_name, _, class_name = type_name.partition('/msg/')
        try:
            module = importlib.import_module(f'{module_name}.msg')
            message_type = getattr(module, class_name)
        except (ImportError, AttributeError) as error:  # pragma: no cover
            self.get_logger().warning(f'{topic} unavailable: {error}')
            return
        self.streams[topic] = StreamStats(topic)
        self.create_subscription(message_type, topic, callback, qos)

    # -- callbacks -----------------------------------------------------
    def _on_tf(self, message):
        now = time.monotonic()
        now_ros = self.ros_now()
        self.streams['/tf'].on_message(now)
        for transform in message.transforms:
            parent = transform.header.frame_id.lstrip('/')
            child = transform.child_frame_id.lstrip('/')
            edge = self.edges.get((parent, child))
            if edge is None:
                continue
            stamp = (float(transform.header.stamp.sec)
                     + float(transform.header.stamp.nanosec) / 1e9)
            edge.on_message(now, stamp, now_ros)
            translation = transform.transform.translation
            self.edge_values[edge.key()] = {
                'x': translation.x, 'y': translation.y,
                'parent': parent, 'child': child,
            }

    def _on_tf_static(self, message):
        self.streams['/tf_static'].on_message(time.monotonic())
        for transform in message.transforms:
            parent = transform.header.frame_id.lstrip('/')
            child = transform.child_frame_id.lstrip('/')
            self.edge_values[f'static:{parent}->{child}'] = {
                'x': transform.transform.translation.x,
                'y': transform.transform.translation.y,
                'parent': parent, 'child': child,
            }

    def _on_stamped(self, topic):
        """Return a handler bound to the *topic key* used in ``streams``."""

        def handler(message):
            stamp = None
            if hasattr(message, 'header'):
                stamp = _stamp_of(message)
            stats = self.streams.get(topic)
            if stats is not None:
                stats.on_message(time.monotonic(), stamp, self.ros_now())
        return handler

    def _on_cmd_vel(self, message):
        now = time.monotonic()
        stats = self.streams.get('/cmd_vel')
        if stats is not None:
            stats.on_message(now)
        twist = message
        moving = (abs(twist.linear.x) > 1e-4 or abs(twist.linear.y) > 1e-4
                  or abs(twist.angular.z) > 1e-4)
        if moving:
            self.cmd_vel_last_mono = now
            self.mission_phase = 'moving'

    # -- query loop ----------------------------------------------------
    def poll(self):
        now = time.monotonic()
        started = time.perf_counter()
        error = ''
        stamp = None
        try:
            from rclpy.time import Time
            transform = self.tf_buffer.lookup_transform(
                'map', 'base_footprint', Time())
            stamp = (float(transform.header.stamp.sec)
                     + float(transform.header.stamp.nanosec) / 1e9)
        except Exception as exc:  # noqa: BLE001 - tf2 raises several types
            error = str(exc)
        elapsed_ms = (time.perf_counter() - started) * 1000.0
        self.query_count += 1
        self.query_latency_ms.append(elapsed_ms)
        if len(self.query_latency_ms) > MAX_SAMPLES:
            self.query_latency_ms.pop(0)
        if error:
            code = classify_tf_error(error)
            self.query_errors[code] = self.query_errors.get(code, 0) + 1
            emit = True
        else:
            code = OK
            age = (self.ros_now() - stamp) if stamp else None
            if age is not None:
                self.query_ages.append(age)
                if len(self.query_ages) > MAX_SAMPLES:
                    self.query_ages.pop(0)
            if self.first_chain_mono is None:
                self.first_chain_mono = now
                self.first_chain_wall = iso_now()
                emit = True
            else:
                emit = elapsed_ms > SLOW_QUERY_MS
        if emit and self.trace is not None:
            self.trace.record(
                'query', ok=not error, code=code, error=error or None,
                age_s=(round(now - stamp, 4) if stamp else None),
                lookup_ms=round(elapsed_ms, 3),
                phase=self.current_phase())
        self.last_query_emit = now
        if now - self.last_system_emit >= 1.0:
            self.last_system_emit = now
            if self.trace is not None:
                sample = system_sample()
                sample['phase'] = self.current_phase()
                self.trace.record('system', **sample)

    def ros_now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def current_phase(self):
        if self.first_chain_mono is None:
            return 'discovery'
        if time.monotonic() - self.cmd_vel_last_mono <= 1.0:
            return 'moving'
        return 'stationary'

    def report(self):
        now = time.monotonic()
        edges = {edge.key(): edge.summary(now)
                 for edge in self.edges.values()}
        return {
            'schema': 's100.tf_probe/1',
            'started_at': self.started_iso,
            'boot_id': boot_id(),
            'duration_s': round(now - self.started_mono, 3),
            'monotonic_ns': int(time.monotonic_ns()),
            'first_complete_chain_at': self.first_chain_wall,
            'phases': {
                'discovery_s': (round(self.first_chain_mono - self.started_mono, 3)
                                if self.first_chain_mono else None),
                'note': 'prepare/run/stop intervals come from the controller '
                        'trace; correlate by boot_id + t_mono',
            },
            'queries': {
                'count': self.query_count,
                'errors': dict(self.query_errors),
                'age_s': _percentiles(self.query_ages),
                'age_max_s': round(max(self.query_ages), 4)
                if self.query_ages else None,
                'lookup_ms': _percentiles(self.query_latency_ms),
                'lookup_max_ms': round(max(self.query_latency_ms), 3)
                if self.query_latency_ms else None,
            },
            'edges': edges,
            'streams': {name: stats.summary(now)
                        for name, stats in self.streams.items()},
            'publisher_gid': 'unavailable (rclpy exposes no gid)',
            'notes': [
                'read-only: no publisher, no control service call',
                'source_age uses message stamps; callback_silence uses the '
                'monotonic clock of this process',
            ],
        }


def main(argv=None):
    parser = argparse.ArgumentParser(
        description='S100 read-only TF/localization observer (channel B).')
    parser.add_argument('--seconds', type=float, default=600.0)
    parser.add_argument('--query-hz', type=float, default=20.0)
    parser.add_argument('--output', default=None,
                        help='final JSON report path')
    parser.add_argument('--run-dir', default=None,
                        help='shared evidence directory (observer.jsonl)')
    args = parser.parse_args(argv)

    trace = None
    if args.run_dir:
        run_dir = Path(args.run_dir).expanduser()
        trace = TraceWriter(
            root=str(run_dir.parent), run_id=run_dir.name,
            filename='observer.jsonl',
            manifest_name='observer-manifest.json')
        trace.start({'node': 'tf_probe', 'role': 'channel B observer'})

    rclpy.init()
    node = TfProbe(query_hz=args.query_hz, trace=trace)
    deadline = time.monotonic() + max(0.1, args.seconds)
    next_query = time.monotonic()
    try:
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.01)
            now = time.monotonic()
            if now >= next_query:
                node.poll()
                next_query = max(now, next_query + node.query_period)
        report = node.report()
        if args.output:
            write_json(Path(args.output).expanduser(), report)
        print(json.dumps(report, indent=2, ensure_ascii=False))
    finally:
        node.destroy_node()
        rclpy.shutdown()
        if trace is not None:
            trace.stop()
    return 0


if __name__ == '__main__':
    sys.exit(main())
