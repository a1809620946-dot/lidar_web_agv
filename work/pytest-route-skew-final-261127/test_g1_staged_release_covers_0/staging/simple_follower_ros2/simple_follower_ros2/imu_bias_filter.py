#!/usr/bin/env python3
"""ROS 2 wrapper around :mod:`simple_follower_ros2.imu_bias` (V2).

Publishes a corrected copy of ``/imu/data_raw`` on ``/imu/data_ekf`` only after
an explicitly authorised, successful calibration.  The raw topic is never
modified and the EKF consumes only the corrected topic.

Authority model (see ``lidar_web/docs/22_...`` sections 4 and 5):

* ``/motion/imu_policy`` (std_msgs/String, JSON schema v1, 5 Hz) is the only
  source of permission.  No fresh policy means no calibration and no residual
  learning; the already-calibrated bias keeps correcting the stream.
* ``/imu_bias/policy_ack`` (std_msgs/String, 5 Hz) tells the supervisor which
  session/seq is applied, whether the bias is frozen and the current epoch, so
  a mission can require confirmation before its first non-zero command.
* ``/imu_bias/calibrate`` still exists but only arms when a matching, fresh
  authorisation is present.  A direct CLI call cannot bypass the supervisor.
* ``/imu_bias/cancel`` aborts immediately; no algorithm work happens in a
  service callback and no callback sleeps.

Topics
------
``/imu/data_raw``            input  sensor_msgs/Imu
``/odom``                    input  nav_msgs/Odometry
``/cmd_vel``                 input  geometry_msgs/Twist (calibration exclusion)
``/motion/imu_policy``       input  std_msgs/String (authorisation)
``/imu/data_ekf``            output sensor_msgs/Imu (ready only)
``/imu/bias_ready``          output std_msgs/Bool at 5 Hz
``/imu_bias/policy_ack``     output std_msgs/String at 5 Hz
``/imu_bias/diagnostics``    output diagnostic_msgs/DiagnosticArray at 1 Hz
"""

import json
import math
import time

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Imu
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger

from simple_follower_ros2.imu_bias import (
    DEFAULT_RESIDUAL_LIMIT,
    BiasHealthMonitor,
    BiasState,
    CalibrationSample,
    ConfigError,
    ImuBiasCalibrator,
    StationaryResidualTracker,
    apply_bias_to_imu,
    config_from_parameters,
    finite,
)
from simple_follower_ros2.motion_supervisor import (
    ACK_TOPIC,
    POLICY_SCHEMA_VERSION,
    POLICY_TOPIC,
    POLICY_TTL_SECONDS,
    PolicyTracker,
    ProtocolError,
    parse_policy,
)


PARAMETER_DEFAULTS = {
    'warmup_seconds': 60.0,
    'quiet_seconds': 2.0,
    'collection_seconds': 5.0,
    'collection_min_samples': 90,
    'verification_seconds': 2.0,
    'verification_min_samples': 30,
    'attempt_timeout': 30.0,
    'imu_max_age': 0.20,
    'odom_max_age': 0.20,
    'odom_linear_limit': 0.01,
    'odom_angular_limit': 0.01,
    'odom_window_translation': 0.005,
    'odom_window_rotation': 0.005,
    'initial_raw_guard': 0.02,
    'bias_limit': 0.01,
    'mad_limit': 0.001,
    'verification_mean_limit': 0.0005,
    'residual_still_rate_limit': 0.005,
    'residual_tau': 20.0,
    'residual_limit': DEFAULT_RESIDUAL_LIMIT,
    'residual_still_streak': 3.0,
    'residual_enabled': True,
    'bias_uncertainty': 5.0e-4,
    'cmd_epsilon': 1.0e-6,
    'future_stamp_limit': 0.5,
}


def residual_tracker_enabled(config):
    """Tracker enable flag, taken from the validated configuration.

    2026-11-03: the tracker used to be constructed with a hard-coded
    ``enabled=False`` while ``residual_enabled`` defaulted to True, so the
    parameter was dead code and the residual gyro bias (about 1.7e-4 rad/s)
    was integrated by the EKF into 0.6 deg/min of heading drift (measured
    6.06 deg in 10 min; docs/17 accepted 0.125 deg with the tracker on).
    The controller permission gate (``allow_residual``) still decides *when*
    an enabled tracker may learn.
    """

    if config is None:
        return True
    return bool(config.residual_enabled)


class ImuBiasFilter(Node):
    """Calibrate and remove the gyro-z bias from the raw IMU stream."""

    def __init__(self):
        super().__init__('imu_bias_filter')

        self.config_error = ''
        config = None
        try:
            values = {name: self.declare_parameter(name, default).value
                      for name, default in PARAMETER_DEFAULTS.items()}
            legacy = float(self.declare_parameter(
                'gyro_motion_limit', 0.0).value)
            if legacy > 0.0:
                values['gyro_motion_limit'] = legacy
            config, notes = config_from_parameters(values)
            for note in notes:
                self.get_logger().warning(note)
        except (ConfigError, ValueError, TypeError) as error:
            self.config_error = str(error)
            self.get_logger().error(f'IMU 去偏参数无效，节点进入 FAULT: {error}')
            config = None

        self.calibrator = ImuBiasCalibrator(config) if config else None
        self.tracker = StationaryResidualTracker(
            tau=(config.residual_tau if config else 20.0),
            limit=(config.residual_limit if config else DEFAULT_RESIDUAL_LIMIT),
            enabled=residual_tracker_enabled(config),
            still_streak=(config.residual_still_streak if config else 3.0))
        self.health = BiasHealthMonitor()
        self.policy = PolicyTracker(ttl=POLICY_TTL_SECONDS)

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
        cancel_service = str(self.declare_parameter(
            'cancel_service', '/imu_bias/cancel').value)
        policy_topic = str(self.declare_parameter(
            'policy_topic', POLICY_TOPIC).value)
        ack_topic = str(self.declare_parameter('ack_topic', ACK_TOPIC).value)
        self._policy_topic = policy_topic

        self._last_imu_mono = 0.0
        self._last_odom_mono = 0.0
        self._odom_vx = 0.0
        self._odom_vy = 0.0
        self._odom_wz = 0.0
        self._odom_x = 0.0
        self._odom_y = 0.0
        self._odom_yaw = 0.0
        self._odom_valid = False
        self._last_cmd_mono = 0.0
        self._last_cmd_nonzero = False
        self._last_cmd_nonzero_at = None
        self._last_stamp = None
        self._still = False
        self._last_reject_reason = ''
        self._policy_errors = 0
        self._last_saturation_state = 'ok'

        self.imu_sub = self.create_subscription(
            Imu, raw_topic, self._on_imu, qos_profile_sensor_data)
        self.odom_sub = self.create_subscription(
            Odometry, odom_topic, self._on_odom, QoSProfile(depth=10))
        self.cmd_sub = self.create_subscription(
            Twist, cmd_topic, self._on_cmd_vel, QoSProfile(depth=10))
        self.policy_sub = self.create_subscription(
            String, policy_topic, self._on_policy, QoSProfile(depth=10))

        self.imu_pub = self.create_publisher(
            Imu, output_topic,
            QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE))
        self.heartbeat_pub = self.create_publisher(
            Bool, heartbeat_topic, QoSProfile(depth=10))
        self.ack_pub = self.create_publisher(
            String, ack_topic, QoSProfile(depth=10))
        self.diagnostic_pub = self.create_publisher(
            DiagnosticArray, diagnostics_topic, QoSProfile(depth=10))

        self.calibrate_srv = self.create_service(
            Trigger, service_name, self._on_calibrate)
        self.cancel_srv = self.create_service(
            Trigger, cancel_service, self._on_cancel)

        self.create_timer(0.1, self._watchdog)
        self.create_timer(0.2, self._publish_heartbeat)
        self.create_timer(0.2, self._publish_ack)
        self.create_timer(1.0, self._publish_diagnostics)

        self.get_logger().info(
            'imu_bias_filter V2 ready: policy %s, ack %s, explicit '
            'authorisation required; raw=%s output=%s'
            % (policy_topic, ack_topic, raw_topic, output_topic))

    # ------------------------------------------------------------------
    # Clock helpers
    # ------------------------------------------------------------------
    def _mono(self):
        return time.monotonic()

    def _ros_now(self):
        return self.get_clock().now().nanoseconds / 1e9

    @staticmethod
    def _stamp_seconds(message):
        stamp = message.header.stamp
        return float(stamp.sec) + float(stamp.nanosec) * 1e-9

    # ------------------------------------------------------------------
    # Inputs
    # ------------------------------------------------------------------
    def _on_imu(self, message):
        now = self._mono()
        self._last_imu_mono = now
        self.health.on_imu(now)

        if self.config_error or self.calibrator is None:
            return
        raw = message.angular_velocity.z
        if not finite(raw):
            # Do not publish, do not keep a window: the state machine must know
            # the stream is not trustworthy.
            if self.calibrator.calibrating:
                self.calibrator.report_fault('non_finite_raw')
            return
        stamp = self._stamp_seconds(message)
        if (self._last_stamp is not None and stamp <= self._last_stamp):
            # Duplicate or backwards stamp: not a new sample, not published.
            if self.calibrator.calibrating:
                self.calibrator.cancel('stamp_not_increasing')
            return
        self._last_stamp = stamp

        odom_age = (now - self._last_odom_mono
                    if self._last_odom_mono > 0.0 else float('inf'))
        sample = CalibrationSample(
            now=now,
            ros_now=self._ros_now(),
            stamp=stamp,
            gyro_z=float(raw),
            imu_age=0.0,
            odom_age=odom_age,
            odom_x=self._odom_x,
            odom_y=self._odom_y,
            odom_yaw=self._odom_yaw,
            odom_valid=self._odom_valid,
            cmd_nonzero=self._cmd_recently_nonzero(now),
            grant_fresh=self.policy.grant(now) is not None)
        result = self.calibrator.update(sample)
        if result is not None:
            self.tracker.reset()
            self.get_logger().info(
                'IMU 去偏校准完成: bias=%.9g r_gz=%.3g mad=%.3g '
                'verification_mean=%.3g epoch=%d'
                % (result.bias, result.r_gz, result.mad,
                   result.verification_mean, result.epoch))
        if self.calibrator.state is BiasState.REJECTED:
            reason = self.calibrator.last_reason
            if reason != self._last_reject_reason:
                self._last_reject_reason = reason
                self.get_logger().warning(f'IMU 去偏校准终止: {reason}')

        if not self.calibrator.ready:
            return

        bias = self.calibrator.bias
        without_bias = float(raw) - float(bias)
        self._still = self._is_still(now, without_bias)
        learning_allowed = (
            not self.calibrator.calibrating
            and self.policy.learning_allowed(now))
        if learning_allowed:
            self.tracker.resume()
        else:
            self.tracker.freeze()
        # The tracker is a closed loop: it must observe the rate we actually
        # publish (bias AND the current residual removed), otherwise it keeps
        # integrating a constant offset until it hits its clamp and then
        # over-corrects by (offset - limit).  Measured 2026-11-03: feeding the
        # pre-residual rate left +1.35e-4 rad/s (0.46 deg/min) of uncorrected
        # drift with residual pinned at -3e-4.
        residual_before = float(self.tracker.residual)
        residual = self.tracker.observe(
            now, without_bias - residual_before, self._still)
        try:
            corrected = apply_bias_to_imu(
                message, float(bias) + float(residual), self.calibrator.r_gz)
        except ValueError:
            return
        self.imu_pub.publish(corrected)

    def _cmd_recently_nonzero(self, now):
        if self._last_cmd_nonzero_at is None:
            return False
        quiet = (self.calibrator.config.quiet_seconds
                 if self.calibrator else 2.0)
        return now - self._last_cmd_nonzero_at < quiet

    def _is_still(self, now, bias_removed_rate):
        """True only when wheels, cmd_vel and the gyro all say "not moving".

        The residual tracker is allowed to learn only inside this verdict, so a
        commanded or externally forced rotation can never be absorbed.  The
        comparison uses the bias-removed rate (the residual is what we learn),
        and a real rotation is never clipped by this verdict.
        """

        if self.calibrator is None:
            return False
        config = self.calibrator.config
        if not finite(bias_removed_rate):
            return False
        if abs(bias_removed_rate) > config.residual_still_rate_limit:
            return False
        if not finite(self._odom_vx, self._odom_vy, self._odom_wz):
            return False
        if (abs(self._odom_vx) > config.odom_linear_limit
                or abs(self._odom_vy) > config.odom_linear_limit
                or abs(self._odom_wz) > config.odom_angular_limit):
            return False
        odom_age = (now - self._last_odom_mono
                    if self._last_odom_mono > 0.0 else float('inf'))
        if odom_age > config.odom_max_age:
            return False
        if self._cmd_recently_nonzero(now):
            return False
        return True

    def _on_odom(self, message):
        now = self._mono()
        self._last_odom_mono = now
        twist = message.twist.twist
        self._odom_vx = float(twist.linear.x)
        self._odom_vy = float(twist.linear.y)
        self._odom_wz = float(twist.angular.z)
        pose = message.pose.pose
        self._odom_x = float(pose.position.x)
        self._odom_y = float(pose.position.y)
        rotation = pose.orientation
        self._odom_yaw = math.atan2(
            2.0 * (rotation.w * rotation.z + rotation.x * rotation.y),
            1.0 - 2.0 * (rotation.y ** 2 + rotation.z ** 2))
        self._odom_valid = finite(
            self._odom_x, self._odom_y, self._odom_yaw,
            self._odom_vx, self._odom_vy, self._odom_wz)

    def _on_cmd_vel(self, message):
        now = self._mono()
        self._last_cmd_mono = now
        epsilon = (self.calibrator.config.cmd_epsilon
                   if self.calibrator else 1.0e-6)
        nonzero = any(
            abs(value) > epsilon
            for value in (
                message.linear.x, message.linear.y, message.linear.z,
                message.angular.x, message.angular.y, message.angular.z))
        self._last_cmd_nonzero = nonzero
        if nonzero:
            self._last_cmd_nonzero_at = now
            if self.calibrator is not None:
                self.calibrator.note_cmd_vel(True, now)

    def _on_policy(self, message):
        now = self._mono()
        previous_session = self.policy.session
        try:
            policy = parse_policy(message.data, now)
        except ProtocolError as error:
            self._policy_errors += 1
            self.get_logger().warning(f'忽略无效 IMU 许可: {error}')
            if self.calibrator is not None and self.calibrator.calibrating:
                self.calibrator.cancel('policy_invalid')
            return
        if not self.policy.observe(policy, now):
            # A rejected policy invalidates the previous permission now.
            if self.calibrator is not None and self.calibrator.calibrating:
                self.calibrator.cancel('policy_invalid')
            return
        if (previous_session is not None
                and policy.session != previous_session
                and self.calibrator is not None
                and self.calibrator.calibrating):
            self.calibrator.cancel('session_changed')

    # ------------------------------------------------------------------
    # Services
    # ------------------------------------------------------------------
    def _on_calibrate(self, request, response):
        del request
        if self.calibrator is None:
            response.success = False
            response.message = f'IMU 去偏配置无效: {self.config_error}'
            return response
        now = self._mono()
        grant = self.policy.grant(now)
        if grant is None:
            response.success = False
            response.message = (
                '未收到有效的监督授权：请在工作台点击「确认静止并校准」'
                f'（{POLICY_TOPIC} 需 5 Hz 更新且 allow_calibrate=true）')
            return response
        if not self.calibrator.arm(grant, now):
            response.success = False
            response.message = (
                f'校准未武装：当前状态 {self.calibrator.state.value}，'
                f'原因 {self.calibrator.last_reason or "未知"}')
            return response
        response.success = True
        config = self.calibrator.config
        response.message = (
            f'校准已授权（request={grant.request_id}）：保持物理静止，'
            f'预热 {config.warmup_seconds:.0f}s 后采集 '
            f'{config.collection_seconds:.0f}s 并独立验证 '
            f'{config.verification_seconds:.0f}s；总预算 '
            f'{config.attempt_timeout:.0f}s')
        self.get_logger().info(response.message)
        return response

    def _on_cancel(self, request, response):
        del request
        if self.calibrator is None:
            response.success = False
            response.message = 'IMU 去偏节点处于 FAULT'
            return response
        stopped = self.calibrator.cancel('operator_cancel', self._mono())
        response.success = True
        response.message = ('已中止本次校准' if stopped
                            else '当前没有进行中的校准')
        self.get_logger().info(response.message)
        return response

    # ------------------------------------------------------------------
    # Timers and outputs
    # ------------------------------------------------------------------
    def _watchdog(self):
        if self.calibrator is None:
            return
        now = self._mono()
        data_age = (now - self._last_imu_mono
                    if self._last_imu_mono > 0.0 else float('inf'))
        self.calibrator.tick(now, data_age)

    def _publish_heartbeat(self):
        now = self._mono()
        ready = bool(self.calibrator is not None
                     and self.calibrator.ready
                     and not self.calibrator.calibrating)
        self.health.on_heartbeat(ready, now)
        message = Bool()
        message.data = ready
        self.heartbeat_pub.publish(message)

    def _ack_payload(self, now):
        snapshot = (self.calibrator.snapshot(now) if self.calibrator
                    else {'state': 'FAULT', 'ready': False, 'bias_epoch': 0})
        policy = self.policy.current(now)
        learning = self.policy.learning_allowed(now) and bool(
            self.calibrator and not self.calibrator.calibrating)
        frozen = bool(snapshot.get('ready') and not learning)
        return {
            'schema': POLICY_SCHEMA_VERSION,
            'supervisor_session': (policy.session if policy
                                   else (self.policy.session or 'unknown')),
            'seq': (policy.seq if policy else self.policy.last_seq),
            'bias_epoch': int(snapshot.get('bias_epoch') or 0),
            'frozen': frozen,
            'learning': learning,
            'calibration_request_id': (
                policy.calibration_request_id if policy else ''),
            'attempt_request_id': str(snapshot.get('attempt_request_id') or ''),
            'ready': bool(snapshot.get('ready')),
            'state': str(snapshot.get('state')),
            'residual_z': float(self.tracker.residual),
            'bias_z': snapshot.get('bias_z'),
            'note': ('config_error:' + self.config_error
                     if self.config_error else ''),
        }

    def _publish_ack(self):
        if self.calibrator is not None:
            try:
                self.policy.note_publishers(
                    self.count_publishers(self._policy_topic))
            except Exception:
                pass
        now = self._mono()
        message = String()
        message.data = json.dumps(self._ack_payload(now), sort_keys=True)
        self.ack_pub.publish(message)

    def _publish_diagnostics(self):
        now = self._mono()
        health = self.health.snapshot(now)
        status = DiagnosticStatus()
        status.name = 'imu_bias_filter: calibration'
        status.hardware_id = 's100-imu'

        if self.calibrator is None:
            status.level = DiagnosticStatus.ERROR
            status.message = 'config fault'
            snapshot = {'state': 'FAULT', 'ready': False,
                        'calibrating': False, 'bias_z': None, 'r_gz': None,
                        'bias_epoch': 0, 'window_samples': 0,
                        'window_phase': '', 'window_elapsed': 0.0,
                        'warmup_remaining': 0.0, 'attempt_remaining': None,
                        'last_reason': self.config_error, 'frozen': False,
                        'grant_request_id': None}
        else:
            snapshot = self.calibrator.snapshot(now)
            if snapshot['state'] in (BiasState.REJECTED.value,
                                     BiasState.FAULT.value):
                status.level = DiagnosticStatus.ERROR
                status.message = ('calibration rejected' if
                                  snapshot['state'] == BiasState.REJECTED.value
                                  else 'fault')
            elif snapshot['ready']:
                status.level = DiagnosticStatus.OK
                saturation = self.tracker.saturation()
                if saturation['state'] != 'ok':
                    status.level = DiagnosticStatus.WARN
                    status.message = ('stationary residual ' + saturation['state']
                                      + '; keep still and recalibrate IMU')
                else:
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
        add('frozen', snapshot.get('frozen'))
        add('bias_z', fmt(snapshot.get('bias_z')))
        add('r_gz', fmt(snapshot.get('r_gz')))
        add('bias_epoch', snapshot.get('bias_epoch'))
        add('window_phase', snapshot.get('window_phase'))
        add('window_samples', snapshot.get('window_samples'))
        add('window_elapsed', snapshot.get('window_elapsed'))
        add('warmup_remaining', snapshot.get('warmup_remaining'))
        add('attempt_remaining', snapshot.get('attempt_remaining'))
        add('last_reason', snapshot.get('last_reason'))
        add('attempt_request_id', snapshot.get('attempt_request_id'))
        add('grant_request_id', snapshot.get('grant_request_id'))
        add('residual_z', fmt(self.tracker.residual))
        # Plan 63 B: a residual pinned at its clamp is a diagnosed limit, not a
        # reason to look healthy.  Display only; no new start gate.
        saturation = self.tracker.saturation()
        if saturation['state'] != self._last_saturation_state:
            self._last_saturation_state = saturation['state']
            if saturation['state'] != 'ok':
                self.get_logger().warning(
                    'IMU stationary residual %s: %.9g / %.9g rad/s; '
                    'keep still and recalibrate if sustained'
                    % (saturation['state'], self.tracker.residual,
                       saturation['limit']))
        add('residual_limit', fmt(saturation['limit']))
        add('residual_ratio', f'{saturation["ratio"]:.3f}')
        add('residual_saturation', saturation['state'])
        add('residual_tracking', self._still and self.tracker.tracking)
        add('residual_frozen', self.tracker.frozen)
        add('residual_enabled', self.tracker.enabled)
        add('policy_fresh', self.policy.current(now) is not None)
        add('policy_allow_residual', self.policy.learning_allowed(now))
        add('policy_seq', (self.policy.current(now).seq
                           if self.policy.current(now) else -1))
        add('policy_publishers', self.policy.snapshot(now)['publishers'])
        add('policy_fault', self.policy.fault)
        add('policy_errors', self._policy_errors)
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
