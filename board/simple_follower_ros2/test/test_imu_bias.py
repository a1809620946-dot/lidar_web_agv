import copy
import math
import types
import unittest

from simple_follower_ros2.imu_bias import (
    BiasConfig,
    BiasHealthMonitor,
    BiasState,
    ImuBiasCalibrator,
    StationaryResidualTracker,
    apply_bias_to_imu,
    robust_bias,
)


def make_imu_message(z=0.0012, covariance=None):
    covariance = covariance or [0.0] * 9
    message = types.SimpleNamespace()
    message.header = types.SimpleNamespace(
        stamp=types.SimpleNamespace(sec=123, nanosec=456),
        frame_id='imu_link')
    message.orientation = types.SimpleNamespace(x=0.1, y=0.2, z=0.3, w=0.9)
    message.orientation_covariance = [1e6, 0, 0, 0, 1e6, 0, 0, 0, 1e-6]
    message.angular_velocity = types.SimpleNamespace(x=0.01, y=-0.02, z=z)
    message.angular_velocity_covariance = list(covariance)
    message.linear_acceleration = types.SimpleNamespace(x=0.3, y=0.4, z=9.8)
    message.linear_acceleration_covariance = [1e-3] * 9
    return message


def feed_static(calibrator, start, seconds, rate=20.0, gz=0.0012,
                odom_vx=0.0, odom_vy=0.0, odom_wz=0.0, imu_age=0.0,
                odom_age=0.0):
    step = 1.0 / rate
    now = start
    result = None
    for _index in range(int(round(seconds * rate))):
        now = start + (_index + 1) * step
        value = calibrator.update(
            now=now, gyro_z=gz, imu_age=imu_age, odom_age=odom_age,
            odom_vx=odom_vx, odom_vy=odom_vy, odom_wz=odom_wz)
        if value is not None:
            result = value
    return now, result


class CalibrationTriggerTest(unittest.TestCase):
    def test_never_calibrates_without_explicit_arm(self):
        calibrator = ImuBiasCalibrator()
        now = 100.0
        for _index in range(400):
            now += 0.05
            calibrator.update(now, 0.0012, 0.0, 0.0, 0.0, 0.0, 0.0)
        self.assertFalse(calibrator.ready)
        self.assertEqual(calibrator.state, BiasState.UNARMED)
        self.assertEqual(calibrator.samples, 0)

    def test_less_than_window_or_min_samples_is_not_ready(self):
        calibrator = ImuBiasCalibrator()
        calibrator.arm(0.0)
        feed_static(calibrator, 0.0, 4.0)
        self.assertFalse(calibrator.ready)
        self.assertEqual(calibrator.state, BiasState.CALIBRATING)
        feed_static(calibrator, 4.0, 1.3)
        self.assertTrue(calibrator.ready)

    def test_89_samples_are_not_enough_even_after_five_seconds(self):
        config = BiasConfig(window_seconds=5.0, min_samples=90)
        calibrator = ImuBiasCalibrator(config)
        calibrator.arm(0.0)
        now = 0.0
        for _index in range(89):
            now += 0.06
            calibrator.update(now, 0.0012, 0.0, 0.0, 0.0, 0.0, 0.0)
        self.assertFalse(calibrator.ready)
        now += 0.06
        result = calibrator.update(now, 0.0012, 0.0, 0.0, 0.0, 0.0, 0.0)
        self.assertIsNotNone(result)
        self.assertTrue(calibrator.ready)


class CalibrationResultTest(unittest.TestCase):
    def test_static_positive_bias_is_removed(self):
        calibrator = ImuBiasCalibrator()
        calibrator.arm(0.0)
        now, result = feed_static(calibrator, 0.0, 5.2, gz=0.0012)
        self.assertIsNotNone(result)
        self.assertAlmostEqual(calibrator.bias, 0.0012, places=9)
        self.assertLess(abs(calibrator.bias - 0.0012), 1e-9)
        self.assertGreater(calibrator.r_gz, 1e-8)
        self.assertLessEqual(calibrator.r_gz, 1e-4)

        message = make_imu_message(z=0.0012)
        corrected = apply_bias_to_imu(
            message, calibrator.bias, calibrator.r_gz)
        self.assertAlmostEqual(corrected.angular_velocity.z, 0.0, places=9)
        self.assertTrue(math.isfinite(now))

    def test_robust_statistics_are_used(self):
        samples = [0.0012] * 100
        bias, variance, mad = robust_bias(samples)
        self.assertAlmostEqual(bias, 0.0012)
        self.assertEqual(mad, 0.0)
        self.assertAlmostEqual(variance, 5e-4 ** 2, places=12)


class WindowInvalidationTest(unittest.TestCase):
    def setUp(self):
        self.calibrator = ImuBiasCalibrator()
        self.calibrator.arm(0.0)

    def test_odometry_motion_discards_the_window(self):
        now, _result = feed_static(self.calibrator, 0.0, 4.0)
        self.calibrator.update(now + 0.05, 0.0012, 0.0, 0.0, 0.02, 0.0, 0.0)
        self.assertFalse(self.calibrator.ready)
        self.assertEqual(self.calibrator.last_reason, 'odom_linear_motion')
        self.assertEqual(self.calibrator.samples, 0)
        feed_static(self.calibrator, now + 0.05, 4.0)
        self.assertFalse(self.calibrator.ready)
        feed_static(self.calibrator, now + 4.05, 1.3)
        self.assertTrue(self.calibrator.ready)

    def test_stale_imu_discards_the_window(self):
        now, _result = feed_static(self.calibrator, 0.0, 4.0)
        self.calibrator.update(
            now + 0.05, 0.0012, 0.5, 0.0, 0.0, 0.0, 0.0)
        self.assertFalse(self.calibrator.ready)
        self.assertEqual(self.calibrator.last_reason, 'imu_stale')

    def test_nan_discards_the_window(self):
        now, _result = feed_static(self.calibrator, 0.0, 4.0)
        self.calibrator.update(
            now + 0.05, float('nan'), 0.0, 0.0, 0.0, 0.0, 0.0)
        self.assertFalse(self.calibrator.ready)
        self.assertEqual(self.calibrator.last_reason, 'non_finite')

    def test_noisy_mad_is_rejected(self):
        now = 0.0
        for index in range(110):
            now += 0.05
            value = 0.0 if index % 2 == 0 else 0.004
            self.calibrator.update(
                now, value, 0.0, 0.0, 0.0, 0.0, 0.0)
        self.assertFalse(self.calibrator.ready)
        self.assertEqual(self.calibrator.last_reason, 'mad_exceeded')

    def test_nonzero_cmd_aborts_calibration(self):
        feed_static(self.calibrator, 0.0, 2.0)
        self.calibrator.note_cmd_vel(True, 2.1)
        self.assertFalse(self.calibrator.ready)
        self.assertFalse(self.calibrator.calibrating)
        self.assertEqual(self.calibrator.state, BiasState.CALIBRATION_REJECTED)
        self.assertEqual(self.calibrator.last_reason, 'cmd_vel_nonzero')

    def test_minuscule_cmd_is_ignored(self):
        feed_static(self.calibrator, 0.0, 5.2)
        self.assertTrue(self.calibrator.ready)


class SlowRotationTest(unittest.TestCase):
    def test_slow_rotation_without_cmd_is_not_learned_as_bias(self):
        calibrator = ImuBiasCalibrator()
        calibrator.arm(0.0)
        now = 0.0
        for _index in range(200):
            now += 0.05
            calibrator.update(now, 0.02, 0.0, 0.0, 0.0, 0.0, 0.0)
        self.assertFalse(calibrator.ready)
        self.assertIsNone(calibrator.bias)
        self.assertEqual(calibrator.last_reason, 'gyro_motion')


class ResidualTrackerTest(unittest.TestCase):
    def feed(self, tracker, seconds, true_rate, still=True, start=0.0,
             rate=20.0):
        """Model the node: the tracker sees the error left after residual."""

        step = 1.0 / rate
        now = start
        for _index in range(int(round(seconds * rate))):
            now += step
            tracker.observe(now, true_rate - tracker.residual, still)
        return now

    def test_stationary_residual_converges_to_the_leftover_mean(self):
        tracker = StationaryResidualTracker(
            tau=5.0, limit=1e-3, still_streak=1.0)
        self.feed(tracker, 40.0, 2.0e-4)
        self.assertAlmostEqual(tracker.residual, 2.0e-4, delta=5e-6)
        self.assertTrue(tracker.tracking)

    def test_residual_freezes_the_instant_stillness_is_lost(self):
        tracker = StationaryResidualTracker(
            tau=5.0, limit=1e-3, still_streak=1.0)
        now = self.feed(tracker, 40.0, 2.0e-4)
        frozen = tracker.residual
        self.feed(tracker, 10.0, 0.05, still=False, start=now)
        self.assertEqual(tracker.residual, frozen)
        self.assertFalse(tracker.tracking)

    def test_residual_is_clamped(self):
        tracker = StationaryResidualTracker(
            tau=1.0, limit=1.0e-4, still_streak=0.0)
        self.feed(tracker, 60.0, 5.0e-4)
        self.assertAlmostEqual(tracker.residual, 1.0e-4, delta=1e-9)

    def test_residual_waits_for_the_still_streak(self):
        tracker = StationaryResidualTracker(
            tau=1.0, limit=1e-3, still_streak=5.0)
        self.feed(tracker, 4.0, 3.0e-4)
        self.assertEqual(tracker.residual, 0.0)
        self.feed(tracker, 20.0, 3.0e-4, start=4.0)
        self.assertGreater(tracker.residual, 1.0e-4)

    def test_disabled_tracker_never_changes_the_stream(self):
        tracker = StationaryResidualTracker(enabled=False)
        self.feed(tracker, 30.0, 5.0e-4)
        self.assertEqual(tracker.residual, 0.0)
        self.assertFalse(tracker.tracking)

    def test_reset_drops_the_residual(self):
        tracker = StationaryResidualTracker(
            tau=2.0, limit=1e-3, still_streak=0.0)
        self.feed(tracker, 30.0, 2.0e-4)
        self.assertGreater(tracker.residual, 1.0e-4)
        tracker.reset()
        self.assertEqual(tracker.residual, 0.0)


class FrozenBiasTest(unittest.TestCase):
    def test_bias_and_covariance_are_frozen_after_calibration(self):
        calibrator = ImuBiasCalibrator()
        calibrator.arm(0.0)
        _now, result = feed_static(calibrator, 0.0, 5.2)
        bias = calibrator.bias
        r_gz = calibrator.r_gz
        self.assertIsNotNone(result)
        now = 5.2
        for _index in range(200):
            now += 0.05
            calibrator.update(now, 0.02, 0.0, 0.0, 0.1, 0.0, 0.2)
        self.assertEqual(calibrator.bias, bias)
        self.assertEqual(calibrator.r_gz, r_gz)
        self.assertTrue(calibrator.ready)

    def test_failed_recalibration_keeps_old_bias(self):
        calibrator = ImuBiasCalibrator()
        calibrator.arm(0.0)
        feed_static(calibrator, 0.0, 5.2)
        old_bias = calibrator.bias
        old_r_gz = calibrator.r_gz
        self.assertTrue(calibrator.arm(6.0))
        feed_static(calibrator, 6.0, 1.0)
        calibrator.note_cmd_vel(True, 7.0)
        self.assertTrue(calibrator.ready)
        self.assertFalse(calibrator.calibrating)
        self.assertEqual(calibrator.bias, old_bias)
        self.assertEqual(calibrator.r_gz, old_r_gz)
        self.assertEqual(calibrator.last_reason, 'cmd_vel_nonzero')

    def test_first_failure_stays_not_ready(self):
        calibrator = ImuBiasCalibrator()
        calibrator.arm(0.0)
        feed_static(calibrator, 0.0, 1.0)
        calibrator.note_cmd_vel(True, 1.0)
        self.assertFalse(calibrator.ready)
        self.assertIsNone(calibrator.bias)
        self.assertEqual(calibrator.state, BiasState.CALIBRATION_REJECTED)


class MessageCopyTest(unittest.TestCase):
    def test_only_gyro_z_and_its_covariance_change(self):
        message = make_imu_message(z=0.0016)
        original = copy.deepcopy(message)
        corrected = apply_bias_to_imu(message, 0.0012, 3.0e-6)

        self.assertIsNot(corrected, message)
        self.assertEqual(message.angular_velocity.z, 0.0016)
        self.assertAlmostEqual(corrected.angular_velocity.z, 0.0004)
        self.assertEqual(corrected.angular_velocity.x, 0.01)
        self.assertEqual(corrected.angular_velocity.y, -0.02)
        self.assertEqual(corrected.header.frame_id, 'imu_link')
        self.assertEqual(corrected.header.stamp.sec, 123)
        self.assertEqual(corrected.header.stamp.nanosec, 456)
        self.assertEqual(corrected.orientation.z, 0.3)
        self.assertEqual(corrected.linear_acceleration.z, 9.8)
        self.assertEqual(corrected.angular_velocity_covariance[8], 3.0e-6)
        self.assertEqual(corrected.angular_velocity_covariance[0], 0.0)
        self.assertEqual(original.angular_velocity.z, 0.0016)

    def test_non_finite_message_is_rejected(self):
        message = make_imu_message(z=float('inf'))
        with self.assertRaises(ValueError):
            apply_bias_to_imu(message, 0.0, 1e-6)


class HealthMonitorTest(unittest.TestCase):
    def test_heartbeat_and_imu_timeouts_are_independent(self):
        monitor = BiasHealthMonitor(heartbeat_timeout=2.0, imu_timeout=0.5)
        monitor.on_heartbeat(True, now=10.0)
        monitor.on_imu(now=10.0)
        self.assertTrue(monitor.snapshot(now=10.4).task_healthy)

        self.assertFalse(monitor.snapshot(now=10.6).imu_fresh)
        self.assertFalse(monitor.snapshot(now=10.6).task_healthy)
        self.assertTrue(monitor.snapshot(now=10.6).heartbeat_fresh)

        self.assertFalse(monitor.snapshot(now=12.1).heartbeat_fresh)

    def test_not_ready_heartbeat_is_unhealthy(self):
        monitor = BiasHealthMonitor()
        monitor.on_heartbeat(False, now=0.0)
        monitor.on_imu(now=0.0)
        health = monitor.snapshot(now=0.1)
        self.assertFalse(health.heartbeat_fresh)
        self.assertFalse(health.task_healthy)
        self.assertIn('未就绪', monitor.describe(now=0.1))

    def test_missing_imu_is_unhealthy(self):
        monitor = BiasHealthMonitor()
        monitor.on_heartbeat(True, now=0.0)
        health = monitor.snapshot(now=0.1)
        self.assertFalse(health.imu_fresh)
        self.assertFalse(health.task_healthy)


if __name__ == '__main__':
    unittest.main()
