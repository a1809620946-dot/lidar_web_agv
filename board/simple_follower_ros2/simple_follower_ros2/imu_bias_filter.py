#!/usr/bin/env python3
"""ROS 2 wrapper around :mod:`simple_follower_ros2.imu_bias`.

Publishes a corrected copy of ``/imu/data_raw`` on ``/imu/data_ekf`` only after
an explicit, successful calibration.  The raw topic is never modified and the
EKF is expected to consume only the corrected topic.

Topics
------
``/imu/data_raw``            input  sensor_msgs/Imu (best effort)
``/odom``                    input  nav_msgs/Odometry
``/cmd_vel``                 input  geometry_msgs/Twist (calibration exclusion)
``/imu/data_ekf``            output sensor_msgs/Imu (reliable, ready only)
``/imu/bias_ready``          output std_msgs/Bool at 5 Hz
``/imu_bias/diagnostics``    output diagnostic_msgs/DiagnosticArray at 1 Hz
``/imu_bias/calibrate``      service std_srvs/Trigger
"""

import math
import time

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Imu
from std_msgs.msg import Bool
from std_srvs.srv import Trigger

from simple_follower_ros2.imu_bias import (
    BiasConfig,
    BiasHealthMonitor,
    BiasState,
    ImuBiasCalibrator,
    StationaryResidualTracker,
    apply_bias_to_imu,
    finite,
)


class ImuBiasFilter(Node):
    """Calibrate and remove the gyro-z bias from the raw IMU stream."""

    def __init__(self):
        super().__init__('imu_bias_filter')

        config = BiasConfig(
            window_seconds=self.declare_parameter(
                'window_seconds', 5.0).value,
            min_samples=int(self.declare_parameter(
                'min_samples', 90).value),
            imu_max_age=self.declare_parameter(
                'imu_max_age', 0.20).value,
            odom_max_age=self.declare_parameter(
                'odom_max_age', 0.20).value,
            cmd_quiet_seconds=self.declare_parameter(
                'cmd_quiet_seconds', 2.0).value,
            odom_linear_limit=self.declare_parameter(
                'odom_linear_limit', 0.01).value,
            odom_angular_limit=self.declare_parameter(
                'odom_angular_limit', 0.01).value,
            gyro_motion_limit=self.declare_parameter(
                'gyro_motion_limit', 0.005).value,
            mad_limit=self.declare_parameter(
                'mad_limit', 0.001).value,
            bias_limit=self.declare_parameter(
                'bias_limit', 0.01).value,
            bias_uncertainty=self.declare_parameter(
                'bias_uncertainty', 5.0e-4).value,
            residual_enabled=bool(self.declare_parameter(
                'residual_enabled', True).value),
            residual_tau=self.declare_parameter(
                'residual_tau', 20.0).value,
            residual_limit=self.declare_parameter(
                'residual_limit', 3.0e-4).value,
            residual_still_streak=self.declare_parameter(
                'residual_still_streak', 3.0).value,
        )
        self.calibrator = ImuBiasCalibrator(config)
        self.tracker = StationaryResidualTracker(
            tau=config.residual_tau,
            limit=config.residual_limit,
            enabled=config.residual_enabled,
            still_streak=config.residual_still_streak)
        self.health = BiasHealthMonitor()

        raw_topic = str(self.declare_parameter(
            'raw_topic', '/imu/data_raw').value)
        odom_topic = str(self.declare_parameter(
            'odom_topic', '/odom').value)
        cmd_topic = str(self.declare_parameter(
            'cmd_vel_topic', '/cmd_vel').value)
        output_topic = str(self.declare_parameter(
            'output_topic', '/imu/data_ekf').value)
        heartbeat_topic = str(self.declare_parameter(
            'heartbeat_topic', '/imu/bias_ready').value)
        diagnostics_topic = str(self.declare_parameter(
            'diagnostics_topic', '/imu_bias/diagnostics').value)
        service_name = str(self.declare_parameter(
            'calibrate_service', '/imu_bias/calibrate').value)

        self._last_imu_mono = 0.0
        self._last_odom_mono = 0.0
        self._odom_vx = 0.0
        self._odom_vy = 0.0
        self._odom_wz = 0.0
        self._last_cmd_mono = 0.0
        self._last_cmd_nonzero = False
        self._last_cmd_nonzero_at = None
        self._still = False

        self.imu_sub = self.create_subscription(
            Imu, raw_topic, self._on_imu, qos_profile_sensor_data)
        self.odom_sub = self.create_subscription(
            Odometry, odom_topic, self._on_odom, QoSProfile(depth=10))
        self.cmd_sub = self.create_subscription(
            Twist, cmd_topic, self._on_cmd_vel, QoSProfile(depth=10))

        self.imu_pub = self.create_publisher(
            Imu, output_topic,
            QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE))
        self.heartbeat_pub = self.create_publisher(
            Bool, heartbeat_topic, QoSProfile(depth=10))
        self.diagnostic_pub = self.create_publisher(
            DiagnosticArray, diagnostics_topic, QoSProfile(depth=10))

        self.calibrate_srv = self.create_service(
            Trigger, service_name, self._on_calibrate)

        self.create_timer(0.2, self._publish_heartbeat)
        self.create_timer(1.0, self._publish_diagnostics)

        self.get_logger().info(
            'imu_bias_filter ready: explicit calibration required; '
            f'raw={raw_topic} output={output_topic}')

    # ------------------------------------------------------------------
    # Inputs
    # ------------------------------------------------------------------
    def _on_imu(self, message):
        now = time.monotonic()
        self._last_imu_mono = now
        self.health.on_imu(now)

        if not finite(message.angular_velocity.z):
            return

        odom_age = (
            now - self._last_odom_mono
            if self._last_odom_mono > 0.0 else float('inf'))
        result = self.calibrator.update(
            now=now,
            gyro_z=message.angular_velocity.z,
            imu_age=0.0,
            odom_age=odom_age,
            odom_vx=self._odom_vx,
            odom_vy=self._odom_vy,
            odom_wz=self._odom_wz)

        if not self.calibrator.ready:
            return
        if result is not None:
            # A fresh bias already contains the residual; start it over.
            self.tracker.reset()

        bias = self.calibrator.bias
        without_bias = message.angular_velocity.z - bias
        self._still = self._is_still(now, without_bias)
        residual = self.tracker.observe(
            now,
            float(without_bias) - self.tracker.residual,
            self._still)
        try:
            corrected = apply_bias_to_imu(
                message, float(bias) + float(residual), self.calibrator.r_gz)
        except ValueError:
            return
        self.imu_pub.publish(corrected)

    def _is_still(self, now, bias_removed_rate):
        """True only when wheels, cmd_vel and the gyro all say "not moving".

        The residual tracker is allowed to learn *only* inside this verdict,
        so a commanded or externally forced rotation can never be absorbed.
        """

        config = self.calibrator.config
        if not finite(bias_removed_rate):
            return False
        if abs(bias_removed_rate) > config.gyro_motion_limit:
            return False
        if not finite(self._odom_vx, self._odom_vy, self._odom_wz):
            return False
        if (abs(self._odom_vx) > config.odom_linear_limit
                or abs(self._odom_vy) > config.odom_linear_limit
                or abs(self._odom_wz) > config.odom_angular_limit):
            return False
        odom_age = (
            now - self._last_odom_mono
            if self._last_odom_mono > 0.0 else float('inf'))
        if odom_age > config.odom_max_age:
            return False
        if (self._last_cmd_nonzero_at is not None
                and now - self._last_cmd_nonzero_at
                < config.cmd_quiet_seconds):
            return False
        return True

    def _on_odom(self, message):
        now = time.monotonic()
        self._last_odom_mono = now
        twist = message.twist.twist
        self._odom_vx = float(twist.linear.x)
        self._odom_vy = float(twist.linear.y)
        self._odom_wz = float(twist.angular.z)

    def _on_cmd_vel(self, message):
        now = time.monotonic()
        self._last_cmd_mono = now
        nonzero = any(
            abs(value) > self.calibrator.config.cmd_epsilon
            for value in (
                message.linear.x, message.linear.y, message.linear.z,
                message.angular.x, message.angular.y, message.angular.z))
        self._last_cmd_nonzero = nonzero
        if nonzero:
            self._last_cmd_nonzero_at = now
            # Abort a running calibration immediately, even if no IMU sample
            # arrives between this command and the next one.
            self.calibrator.note_cmd_vel(True, now)

    # ------------------------------------------------------------------
    # Service and outputs
    # ------------------------------------------------------------------
    def _on_calibrate(self, request, response):
        del request
        if self.calibrator.arm():
            response.success = True
            response.message = (
                '校准已武装：保持车辆物理静止，等待约 '
                f'{self.calibrator.config.window_seconds:.1f}s 连续窗口')
            self.get_logger().info(response.message)
        else:
            response.success = False
            response.message = '校准已在进行中'
        return response

    def _publish_heartbeat(self):
        now = time.monotonic()
        ready = self.calibrator.ready
        self.health.on_heartbeat(ready, now)
        message = Bool()
        message.data = ready
        self.heartbeat_pub.publish(message)

    def _publish_diagnostics(self):
        now = time.monotonic()
        snapshot = self.calibrator.snapshot()
        health = self.health.snapshot(now)
        status = DiagnosticStatus()
        status.name = 'imu_bias_filter: calibration'
        status.hardware_id = 's100-imu'

        if snapshot['state'] == BiasState.CALIBRATION_REJECTED.value:
            status.level = DiagnosticStatus.ERROR
            status.message = 'calibration rejected'
        elif snapshot['ready']:
            status.level = DiagnosticStatus.OK
            status.message = 'bias frozen'
        elif snapshot['calibrating']:
            status.level = DiagnosticStatus.WARN
            status.message = 'calibrating'
        else:
            status.level = DiagnosticStatus.WARN
            status.message = 'not calibrated'

        def add(key, value):
            status.values.append(
                KeyValue(key=key, value='' if value is None else str(value)))

        def fmt(value):
            return 'n/a' if value is None else f'{value:.9g}'

        add('state', snapshot['state'])
        add('ready', snapshot['ready'])
        add('calibrating', snapshot['calibrating'])
        add('frozen', snapshot['frozen'])
        add('bias_z', fmt(snapshot['bias_z']))
        add('r_gz', fmt(snapshot['r_gz']))
        add('residual_z', fmt(self.tracker.residual))
        add('residual_tracking', self._still)
        add('residual_enabled', self.tracker.enabled)
        add('window_samples', snapshot['window_samples'])
        add('last_reason', snapshot['last_reason'])
        add('imu_age', f'{health.imu_age:.3f}'
            if math.isfinite(health.imu_age) else 'inf')
        add('heartbeat_age', f'{health.heartbeat_age:.3f}'
            if math.isfinite(health.heartbeat_age) else 'inf')
        add('cmd_age', f'{max(0.0, now - self._last_cmd_mono):.3f}'
            if self._last_cmd_mono > 0.0 else 'inf')
        add('cmd_nonzero', self._last_cmd_nonzero)
        add('odom_age', f'{max(0.0, now - self._last_odom_mono):.3f}'
            if self._last_odom_mono > 0.0 else 'inf')

        message = DiagnosticArray()
        message.header.stamp = self.get_clock().now().to_msg()
        message.status = [status]
        self.diagnostic_pub.publish(message)


def main():
    rclpy.init()
    node = ImuBiasFilter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
