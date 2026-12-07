"""Unit tests for the reversible parts of imu_bias.py (statistics, message
copying, residual freezing and health freshness).

The calibration state machine itself is covered by ``test_imu_bias_v2.py``,
which follows the T01-T10 scenarios of the V2 plan.
"""

import copy
import math
import types
import unittest

from simple_follower_ros2.imu_bias import (
    BiasHealthMonitor,
    StationaryResidualTracker,
    apply_bias_to_imu,
    robust_bias,
    wrap_angle,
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


class RobustStatisticsTest(unittest.TestCase):
    def test_robust_statistics_are_used(self):
        samples = [0.0012] * 100
        bias, variance, mad = robust_bias(samples)
        self.assertAlmostEqual(bias, 0.0012)
        self.assertEqual(mad, 0.0)
        self.assertAlmostEqual(variance, 5e-4 ** 2, places=12)

    def test_variance_stays_inside_the_configured_band(self):
        samples = [0.0012 + (index % 3 - 1) * 1e-4 for index in range(120)]
        _bias, variance, _mad = robust_bias(samples)
        self.assertGreater(variance, 1e-8)
        self.assertLess(variance, 1e-4)

    def test_empty_samples_are_an_error(self):
        with self.assertRaises(ValueError):
            robust_bias([])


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

    def test_non_finite_bias_is_rejected(self):
        message = make_imu_message()
        with self.assertRaises(ValueError):
            apply_bias_to_imu(message, float('nan'), 1e-6)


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

    def test_explicit_freeze_holds_the_value_during_motion(self):
        tracker = StationaryResidualTracker(
            tau=1.0, limit=1e-3, still_streak=0.0)
        self.feed(tracker, 20.0, 3.0e-4)
        frozen = tracker.residual
        self.assertGreater(frozen, 1e-4)
        tracker.freeze()
        self.feed(tracker, 30.0, 0.03, still=True, start=20.0)
        self.assertEqual(tracker.residual, frozen)
        self.assertFalse(tracker.tracking)
        tracker.resume()
        self.assertFalse(tracker.frozen)

    def test_disabled_tracker_freezes_instead_of_clearing(self):
        tracker = StationaryResidualTracker(
            tau=1.0, limit=1e-3, still_streak=0.0)
        self.feed(tracker, 20.0, 3.0e-4)
        learned = tracker.residual
        tracker.observe(21.0, 3.0e-4, True, enabled=False)
        self.assertEqual(tracker.residual, learned)
        self.assertEqual(tracker.snapshot()['residual_z'], learned)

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

    def test_reset_drops_the_residual(self):
        tracker = StationaryResidualTracker(
            tau=2.0, limit=1e-3, still_streak=0.0)
        self.feed(tracker, 30.0, 2.0e-4)
        self.assertGreater(tracker.residual, 1.0e-4)
        tracker.reset()
        self.assertEqual(tracker.residual, 0.0)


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


class GeometryTest(unittest.TestCase):
    def test_wrap_angle(self):
        self.assertAlmostEqual(wrap_angle(0.0), 0.0)
        self.assertAlmostEqual(wrap_angle(2.0 * math.pi), 0.0)
        self.assertAlmostEqual(wrap_angle(math.pi + 0.1), -math.pi + 0.1)


if __name__ == '__main__':
    unittest.main()
