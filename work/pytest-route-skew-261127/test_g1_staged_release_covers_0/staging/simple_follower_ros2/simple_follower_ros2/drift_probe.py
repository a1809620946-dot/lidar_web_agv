#!/usr/bin/env python3
"""Read-only drift probe for the S100 IMU/EKF remediation.

Usage on the board::

    ros2 run simple_follower_ros2 drift_probe -- \
        --seconds 180 --output ~/s100_data/diagnostics/drift.json

The probe only subscribes.  It never publishes ``/cmd_vel`` or
``/initialpose`` and never restarts a service.  Results deliberately separate
``ekf_pass`` (the EKF heading) from ``localization_pass`` (AMCL/TF), because a
bad AMCL particle cloud must not be misreported as an IMU failure.
"""

import argparse
from datetime import datetime
import json
import math
import os
import statistics
import sys
import time

import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from std_msgs.msg import Bool

from simple_follower_ros2.imu_bias import BiasHealthMonitor

try:
    from geometry_msgs.msg import PoseWithCovarianceStamped
except ImportError:  # pragma: no cover - ROS always provides it
    PoseWithCovarianceStamped = None

try:
    from nav2_msgs.msg import ParticleCloud
except Exception:  # pragma: no cover - optional on some installs
    ParticleCloud = None


def wrap_angle(angle):
    """Wrap an angle into ``[-pi, pi)``."""

    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def yaw_from_quaternion(quaternion):
    return math.atan2(
        2.0 * (quaternion.w * quaternion.z
               + quaternion.x * quaternion.y),
        1.0 - 2.0 * (quaternion.y ** 2 + quaternion.z ** 2))


def circular_std(angles):
    if not angles:
        return 0.0
    sin_sum = sum(math.sin(item) for item in angles)
    cos_sum = sum(math.cos(item) for item in angles)
    resultant = math.hypot(sin_sum, cos_sum) / len(angles)
    resultant = max(min(resultant, 1.0), 1.0e-9)
    return math.sqrt(-2.0 * math.log(resultant))


class PoseSeries:
    """First/last pose plus maximum deviation from the first sample."""

    def __init__(self, name):
        self.name = name
        self.samples = []

    def add(self, mono, stamp, x, y, yaw):
        self.samples.append((mono, stamp, float(x), float(y), float(yaw)))

    def summary(self):
        if not self.samples:
            return {
                'topic': self.name,
                'samples': 0,
                'first': None,
                'last': None,
                'dx': 0.0,
                'dy': 0.0,
                'dyaw_rad': 0.0,
                'dyaw_deg': 0.0,
                'max_xy_m': 0.0,
                'max_yaw_deg': 0.0,
            }
        first = self.samples[0]
        last = self.samples[-1]
        dx = last[2] - first[2]
        dy = last[3] - first[3]
        dyaw = wrap_angle(last[4] - first[4])
        max_xy = max(math.hypot(item[2] - first[2], item[3] - first[3])
                     for item in self.samples)
        max_yaw = max(abs(wrap_angle(item[4] - first[4]))
                      for item in self.samples)
        return {
            'topic': self.name,
            'samples': len(self.samples),
            'first': {
                't': first[1],
                'x': first[2],
                'y': first[3],
                'yaw': first[4],
            },
            'last': {
                't': last[1],
                'x': last[2],
                'y': last[3],
                'yaw': last[4],
            },
            'dx': dx,
            'dy': dy,
            'dyaw_rad': dyaw,
            'dyaw_deg': math.degrees(dyaw),
            'max_xy_m': max_xy,
            'max_yaw_deg': math.degrees(max_yaw),
        }


class ScalarSeries:
    def __init__(self, name):
        self.name = name
        self.samples = []

    def add(self, mono, value):
        self.samples.append((float(mono), float(value)))

    def summary(self):
        if not self.samples:
            return {'name': self.name, 'samples': 0}
        values = [item[1] for item in self.samples]
        duration = self.samples[-1][0] - self.samples[0][0]
        rate = ((len(values) - 1) / duration) if duration > 0.0 else 0.0
        return {
            'name': self.name,
            'samples': len(values),
            'first_t': self.samples[0][0],
            'last_t': self.samples[-1][0],
            'duration_s': duration,
            'rate_hz': rate,
            'mean': statistics.fmean(values),
            'std': statistics.pstdev(values),
            'min': min(values),
            'max': max(values),
        }


class DriftProbe(Node):
    """Subscribing-only collector."""

    def __init__(self, ekf_max_yaw_deg=0.5, amcl_max_yaw_deg=1.0,
                 amcl_max_yaw_std=0.05):
        super().__init__('drift_probe')
        self.ekf_max_yaw_deg = float(ekf_max_yaw_deg)
        self.amcl_max_yaw_deg = float(amcl_max_yaw_deg)
        self.amcl_max_yaw_std = float(amcl_max_yaw_std)

        self.poses = {
            '/odom': PoseSeries('/odom'),
            '/odom_combined': PoseSeries('/odom_combined'),
            '/amcl_pose': PoseSeries('/amcl_pose'),
            '/tf_map_base': PoseSeries('/tf map->base_footprint'),
        }
        self.imu_raw = ScalarSeries('/imu/data_raw gyro.z')
        self.imu_ekf = ScalarSeries('/imu/data_ekf gyro.z')
        self.health = BiasHealthMonitor()
        self.bias_status = {}
        self.amcl_yaw_cov = []
        self.particle_yaw_std = None
        self.last_amcl_cov = None
        self.started = time.time()
        self.started_iso = datetime.now().astimezone().isoformat()

        self.create_subscription(
            Odometry, '/odom', self._on_odom, 10)
        self.create_subscription(
            Odometry, '/odom_combined', self._on_odom_combined, 10)
        if PoseWithCovarianceStamped is not None:
            self.create_subscription(
                PoseWithCovarianceStamped, '/amcl_pose', self._on_amcl,
                qos_profile_sensor_data)
        self.create_subscription(
            Imu, '/imu/data_raw', self._on_imu_raw,
            qos_profile_sensor_data)
        self.create_subscription(
            Imu, '/imu/data_ekf', self._on_imu_ekf, 10)
        self.create_subscription(
            Bool, '/imu/bias_ready', self._on_bias_ready, 10)
        self.create_subscription(
            DiagnosticArray, '/imu_bias/diagnostics', self._on_diagnostics,
            10)
        if ParticleCloud is not None:
            self.create_subscription(
                ParticleCloud, '/particle_cloud', self._on_particles, 10)

        self.tf_buffer = None
        self.tf_listener = None
        try:
            from tf2_ros import Buffer, TransformListener
            self.tf_buffer = Buffer()
            self.tf_listener = TransformListener(self.tf_buffer, self)
        except Exception as error:  # pragma: no cover
            self.get_logger().warning(f'tf2 unavailable: {error}')

        self.get_logger().info('drift_probe is read-only: no publishers')

    # ------------------------------------------------------------------
    # Callbacks
    # ------------------------------------------------------------------
    def _on_odom(self, message):
        pose = message.pose.pose
        self.poses['/odom'].add(
            time.monotonic(), self._stamp(message), pose.position.x,
            pose.position.y, yaw_from_quaternion(pose.orientation))

    def _on_odom_combined(self, message):
        pose = message.pose.pose
        self.poses['/odom_combined'].add(
            time.monotonic(), self._stamp(message), pose.position.x,
            pose.position.y, yaw_from_quaternion(pose.orientation))

    def _on_amcl(self, message):
        pose = message.pose.pose
        self.last_amcl_cov = list(message.pose.covariance)
        self.amcl_yaw_cov.append(float(message.pose.covariance[35]))
        self.poses['/amcl_pose'].add(
            time.monotonic(), self._stamp(message), pose.position.x,
            pose.position.y, yaw_from_quaternion(pose.orientation))

    def _on_imu_raw(self, message):
        self.imu_raw.add(time.monotonic(), message.angular_velocity.z)

    def _on_imu_ekf(self, message):
        now = time.monotonic()
        self.imu_ekf.add(now, message.angular_velocity.z)
        self.health.on_imu(now)

    def _on_bias_ready(self, message):
        self.health.on_heartbeat(bool(message.data), time.monotonic())

    def _on_diagnostics(self, message):
        if not message.status:
            return
        status = message.status[0]
        values = {item.key: item.value for item in status.values}
        level = status.level
        if isinstance(level, (bytes, bytearray)):
            level = level[0] if level else 0
        try:
            values['level'] = int(level)
        except (TypeError, ValueError):
            values['level'] = -1
        values['message'] = status.message
        self.bias_status = values

    def _on_particles(self, message):
        angles = []
        for particle in message.particles:
            angles.append(yaw_from_quaternion(particle.pose.orientation))
        if angles:
            self.particle_yaw_std = circular_std(angles)

    # ------------------------------------------------------------------
    # Helpers
    # ------------------------------------------------------------------
    @staticmethod
    def _stamp(message):
        stamp = message.header.stamp
        return float(stamp.sec) + float(stamp.nanosec) / 1.0e9

    def poll_tf(self):
        if self.tf_buffer is None:
            return
        try:
            from rclpy.time import Time
            if not self.tf_buffer.can_transform(
                    'map', 'base_footprint', Time()):
                return
            transform = self.tf_buffer.lookup_transform(
                'map', 'base_footprint', Time())
        except Exception:
            return
        translation = transform.transform.translation
        rotation = transform.transform.rotation
        self.poses['/tf_map_base'].add(
            time.monotonic(), self._stamp(transform),
            translation.x, translation.y, yaw_from_quaternion(rotation))

    def report(self, duration):
        now = time.monotonic()
        health = self.health.snapshot(now)
        odom = self.poses['/odom'].summary()
        combined = self.poses['/odom_combined'].summary()
        amcl = self.poses['/amcl_pose'].summary()
        tf_pose = self.poses['/tf_map_base'].summary()
        raw = self.imu_raw.summary()
        ekf = self.imu_ekf.summary()

        bias_z = self._float_or_none(self.bias_status.get('bias_z'))
        r_gz = self._float_or_none(self.bias_status.get('r_gz'))
        bias_ready = self._bool_or_none(self.bias_status.get('ready'))
        if bias_ready is None:
            bias_ready = health.ready

        ekf_pass = (
            combined['samples'] > 0
            and abs(combined['dyaw_deg']) <= self.ekf_max_yaw_deg
            and combined['max_yaw_deg'] <= self.ekf_max_yaw_deg)
        amcl_std = (math.sqrt(self.amcl_yaw_cov[-1])
                    if self.amcl_yaw_cov else None)
        localization_pass = (
            amcl['samples'] > 0
            and abs(amcl['dyaw_deg']) <= self.amcl_max_yaw_deg
            and amcl_std is not None
            and amcl_std <= self.amcl_max_yaw_std)
        health_pass = health.task_healthy

        notes = []
        if combined['samples'] == 0:
            notes.append('/odom_combined has no samples; ekf_pass is false')
        if amcl['samples'] == 0:
            notes.append(
                '/amcl_pose has no samples; localization_pass is false')
        if not health_pass:
            notes.append(
                'IMU bias heartbeat/corrected data unhealthy; mission gate '
                'must reject a start')
        notes.append(
            'ekf_pass only covers /odom_combined; localization_pass covers '
            'AMCL pose/covariance and must be judged separately')

        return {
            'schema': 's100.drift_probe/1',
            'started_at': self.started_iso,
            'duration_s': duration,
            'topics': {
                '/odom': odom,
                '/odom_combined': combined,
                '/amcl_pose': amcl,
                '/tf_map_base': tf_pose,
            },
            'imu': {
                'raw': raw,
                'ekf': ekf,
                'bias': {
                    'ready': bias_ready,
                    'state': self.bias_status.get('state'),
                    'bias_z': bias_z,
                    'r_gz': r_gz,
                    'last_reason': self.bias_status.get('last_reason'),
                    'diagnostics_level': self.bias_status.get('level'),
                },
            },
            'localization': {
                'amcl_yaw_covariance_last': (
                    self.amcl_yaw_cov[-1] if self.amcl_yaw_cov else None),
                'amcl_yaw_std_last': amcl_std,
                'particle_yaw_std_last': self.particle_yaw_std,
            },
            'health': {
                'heartbeat_fresh': health.heartbeat_fresh,
                'imu_fresh': health.imu_fresh,
                'ready': health.ready,
                'heartbeat_age_s': self._finite_or_none(
                    health.heartbeat_age),
                'imu_age_s': self._finite_or_none(health.imu_age),
            },
            'checks': {
                'ekf_pass': bool(ekf_pass),
                'localization_pass': bool(localization_pass),
                'health_pass': bool(health_pass),
                'overall_pass': bool(ekf_pass and health_pass),
            },
            'notes': notes,
        }

    @staticmethod
    def _float_or_none(value):
        try:
            number = float(value)
        except (TypeError, ValueError):
            return None
        return number if math.isfinite(number) else None

    @staticmethod
    def _bool_or_none(value):
        if isinstance(value, bool):
            return value
        if value is None:
            return None
        text = str(value).strip().lower()
        if text in ('true', '1', 'yes'):
            return True
        if text in ('false', '0', 'no'):
            return False
        return None

    @staticmethod
    def _finite_or_none(value):
        return value if value is not None and math.isfinite(value) else None


def write_json(report, output):
    if not output:
        return
    directory = os.path.dirname(os.path.abspath(output))
    os.makedirs(directory, exist_ok=True)
    temporary = output + '.tmp'
    with open(temporary, 'w', encoding='utf-8') as handle:
        json.dump(report, handle, indent=2, ensure_ascii=False)
        handle.write('\n')
    os.replace(temporary, output)


def main(argv=None):
    parser = argparse.ArgumentParser(
        description='Read-only S100 drift probe (subscribes only).')
    parser.add_argument('--seconds', type=float, default=60.0)
    parser.add_argument('--output', default=None)
    parser.add_argument('--ekf-max-yaw-deg', type=float, default=0.5)
    parser.add_argument('--amcl-max-yaw-deg', type=float, default=1.0)
    parser.add_argument('--amcl-max-yaw-std', type=float, default=0.05)
    args = parser.parse_args(argv)

    rclpy.init()
    node = DriftProbe(
        ekf_max_yaw_deg=args.ekf_max_yaw_deg,
        amcl_max_yaw_deg=args.amcl_max_yaw_deg,
        amcl_max_yaw_std=args.amcl_max_yaw_std)
    deadline = time.monotonic() + max(0.1, args.seconds)
    try:
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            node.poll_tf()
        report = node.report(args.seconds)
        write_json(report, args.output)
        print(json.dumps(report, indent=2, ensure_ascii=False))
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
