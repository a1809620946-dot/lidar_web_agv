"""Tests for calibration V2 (imu_bias.py), mapped to T01-T10 of the plan.

Each test class is named after the plan item it covers.  The simulated node
(``Rig``) reproduces what ``imu_bias_filter`` feeds the calibrator: a monotonic
receive clock, a ROS stamp, odometry pose and the current permission state.
"""

import unittest

from simple_follower_ros2.imu_bias import (
    BiasConfig,
    BiasState,
    CalibrationGrant,
    CalibrationSample,
    ConfigError,
    ImuBiasCalibrator,
    StationaryResidualTracker,
    apply_bias_to_imu,
    config_from_parameters,
)
from simple_follower_ros2.motion_supervisor import (
    POLICY_TTL_SECONDS,
    MotionPolicy,
    PolicyTracker,
    parse_policy,
)

# The measured values from lidar_web/docs/21 on 2026-11-02: the first
# calibration failed because raw gyro_z was ~0.00693 rad/s while the V1 gate
# rejected anything above 0.005 rad/s.
MEASURED_BIAS = 0.006927
MEASURED_MAD = 0.000266


def _noise(index):
    """Deterministic, zero-mean-ish noise with the measured magnitude."""

    return ((index * 37) % 11 - 5) / 5.0 * MEASURED_MAD


class Rig:
    """Minimal stand-in for the ROS node around the calibrator."""

    def __init__(self, bias=MEASURED_BIAS, config=None, rate=50.0,
                 warmup=0.0):
        base = config or BiasConfig(
            warmup_seconds=warmup,
            quiet_seconds=0.0,
            collection_seconds=5.0,
            collection_min_samples=90,
            verification_seconds=2.0,
            verification_min_samples=30,
            attempt_timeout=30.0)
        self.cal = ImuBiasCalibrator(base)
        self.rate = rate
        self.dt = 1.0 / rate
        self.now = 100.0
        self.stamp = 1000.0
        self.bias = bias
        self.index = 0
        self.grant_ok = True
        self.cmd_nonzero = False
        self.odom = [0.0, 0.0, 0.0]
        self.step_motion = 0.0
        self.step_rotation = 0.0
        self.extra_rate = 0.0
        self.result = None

    def grant(self):
        return CalibrationGrant(
            request_id='req-1', session='session-1',
            stationary_confirmed=True, issued_at=self.now, ttl=5.0)

    def arm(self):
        self.cal.note_valid_data(self.now)
        return self.cal.arm(self.grant(), self.now)

    def sample(self, **overrides):
        self.now += self.dt
        self.stamp += self.dt
        self.index += 1
        self.odom[0] += self.step_motion
        self.odom[2] += self.step_rotation
        gyro = self.bias + _noise(self.index) + self.extra_rate
        values = dict(
            now=self.now,
            ros_now=self.stamp,
            stamp=self.stamp,
            gyro_z=gyro,
            imu_age=0.0,
            odom_age=0.0,
            odom_x=self.odom[0],
            odom_y=self.odom[1],
            odom_yaw=self.odom[2],
            odom_valid=True,
            cmd_nonzero=self.cmd_nonzero,
            grant_fresh=self.grant_ok and self.grant().fresh(self.now))
        values.update(overrides)
        return CalibrationSample(**values)

    def run(self, seconds, **overrides):
        steps = int(round(seconds * self.rate))
        for _index in range(steps):
            sample = self.sample(**overrides)
            value = self.cal.update(sample)
            if value is not None:
                self.result = value
        return self.result


class T01AuthorisationTest(unittest.TestCase):
    """T01: no stationary confirmation / no authorisation -> no calibration."""

    def test_arm_without_a_grant_is_refused(self):
        cal = ImuBiasCalibrator(BiasConfig(warmup_seconds=0.0))
        self.assertFalse(cal.arm(None, 10.0))
        self.assertEqual(cal.state, BiasState.UNARMED)
        self.assertEqual(cal.last_reason, 'grant_required')

    def test_expired_grant_is_refused(self):
        cal = ImuBiasCalibrator(BiasConfig(warmup_seconds=0.0))
        grant = CalibrationGrant('r', 's', True, issued_at=0.0, ttl=1.0)
        self.assertFalse(cal.arm(grant, 10.0))
        self.assertFalse(cal.ready)

    def test_unconfirmed_stationary_grant_is_refused(self):
        cal = ImuBiasCalibrator(BiasConfig(warmup_seconds=0.0))
        grant = CalibrationGrant('r', 's', False, issued_at=10.0, ttl=5.0)
        self.assertFalse(cal.arm(grant, 10.0))

    def test_update_without_arm_never_collects(self):
        rig = Rig()
        rig.grant_ok = True
        rig.run(10.0)
        self.assertFalse(rig.cal.ready)
        self.assertEqual(rig.cal.state, BiasState.UNARMED)
        self.assertEqual(rig.cal.samples, 0)

    def test_residual_learning_needs_permission_and_is_frozen_otherwise(self):
        tracker = StationaryResidualTracker(tau=1.0, limit=1e-3,
                                            still_streak=0.0, enabled=False)
        for index in range(200):
            tracker.observe(index * 0.05, 5e-4, True)
        self.assertEqual(tracker.residual, 0.0)
        self.assertTrue(tracker.frozen or not tracker.enabled)
        tracker.enabled = True
        tracker.resume()
        for index in range(400):
            tracker.observe(10.0 + index * 0.05, 5e-4, True)
        self.assertGreater(tracker.residual, 1e-4)


class T02MeasuredZeroBiasTest(unittest.TestCase):
    """T02: the measured 0.0069 rad/s / low-MAD case now calibrates."""

    def test_measured_case_reaches_ready_after_collection_and_verification(self):
        rig = Rig()
        self.assertTrue(rig.arm())
        rig.run(4.5)
        self.assertFalse(rig.cal.ready,
                         'collection window must not be enough on its own')
        self.assertEqual(rig.cal.state, BiasState.COLLECTING)
        rig.run(0.8)
        self.assertEqual(rig.cal.state, BiasState.VERIFYING)
        self.assertFalse(rig.cal.ready,
                         'verification window must not be skipped')
        result = rig.run(2.0)
        self.assertIsNotNone(result)
        self.assertTrue(rig.cal.ready)
        self.assertAlmostEqual(rig.cal.bias, MEASURED_BIAS, delta=2e-4)
        self.assertGreaterEqual(result.samples, 90)
        self.assertGreaterEqual(result.verification_samples, 30)
        self.assertLessEqual(abs(result.verification_mean), 5e-4)
        self.assertEqual(result.epoch, 1)

    def test_old_zero_five_gate_is_not_the_admission_criterion(self):
        # Collection may only start once the sample is inside
        # initial_raw_guard (0.02), not inside the old 0.005 limit.
        rig = Rig(bias=0.008)
        self.assertTrue(rig.arm())
        rig.run(1.0)
        self.assertNotEqual(rig.cal.last_reason, 'gyro_motion')
        rig.run(6.5)
        self.assertTrue(rig.cal.ready)
        self.assertAlmostEqual(rig.cal.bias, 0.008, delta=2e-4)


class T03BiasRangeTest(unittest.TestCase):
    """T03: sign, limit boundary, out-of-range and non-finite inputs."""

    def test_negative_bias(self):
        rig = Rig(bias=-0.0042)
        rig.arm()
        rig.run(7.2)
        self.assertTrue(rig.cal.ready)
        self.assertAlmostEqual(rig.cal.bias, -0.0042, delta=2e-4)

    def test_bias_above_limit_is_rejected(self):
        rig = Rig(bias=0.015)
        rig.arm()
        rig.run(6.0)
        self.assertFalse(rig.cal.ready)
        self.assertEqual(rig.cal.state, BiasState.REJECTED)
        self.assertEqual(rig.cal.last_reason, 'bias_out_of_range')

    def test_non_finite_sample_discards_the_window_but_keeps_the_attempt(self):
        rig = Rig()
        rig.arm()
        rig.run(4.0)
        self.assertGreater(rig.cal.samples, 0)
        rig.cal.update(rig.sample(gyro_z=float('nan')))
        self.assertEqual(rig.cal.state, BiasState.WAIT_STILL)
        self.assertEqual(rig.cal.last_reason, 'non_finite')
        self.assertEqual(rig.cal.samples, 0)
        rig.run(7.5)
        self.assertTrue(rig.cal.ready)

    def test_infinite_raw_value_cannot_bypass_validation(self):
        rig = Rig()
        rig.arm()
        rig.cal.update(rig.sample(gyro_z=float('inf')))
        self.assertEqual(rig.cal.samples, 0)
        self.assertFalse(rig.cal.ready)


class T04ClockAndStallTest(unittest.TestCase):
    """T04: stalls, duplicate/backwards/future stamps and the hard budget."""

    def test_stall_without_new_frames_discards_the_window(self):
        rig = Rig()
        rig.arm()
        rig.run(3.0)
        self.assertGreater(rig.cal.samples, 0)
        rig.cal.tick(rig.now + 1.0, data_age=1.0)
        self.assertEqual(rig.cal.state, BiasState.WAIT_STILL)
        self.assertEqual(rig.cal.last_reason, 'data_stalled')
        self.assertEqual(rig.cal.samples, 0)

    def test_duplicate_stamp_is_not_stitched_into_the_window(self):
        rig = Rig()
        rig.arm()
        rig.run(3.0)
        before = rig.cal.samples
        duplicate = rig.sample(stamp=rig.stamp - rig.dt)
        rig.cal.update(duplicate)
        self.assertLessEqual(rig.cal.samples, before)
        self.assertIn(rig.cal.last_reason, ('stamp_not_increasing', ''))

    def test_backwards_stamp_discards(self):
        rig = Rig()
        rig.arm()
        rig.run(3.0)
        rig.cal.update(rig.sample(stamp=rig.stamp - 5.0))
        self.assertEqual(rig.cal.last_reason, 'stamp_not_increasing')
        self.assertEqual(rig.cal.samples, 0)

    def test_future_stamp_discards(self):
        rig = Rig()
        rig.arm()
        rig.run(2.0)
        rig.cal.update(rig.sample(stamp=rig.stamp + 5.0, ros_now=rig.stamp))
        self.assertEqual(rig.cal.last_reason, 'stamp_in_future')
        self.assertEqual(rig.cal.samples, 0)

    def test_total_budget_is_not_extended_by_window_restarts(self):
        config = BiasConfig(warmup_seconds=0.0, quiet_seconds=0.0,
                            attempt_timeout=6.0)
        rig = Rig(config=config)
        rig.arm()
        # Invalid samples keep restarting the window, but time still runs out.
        for _index in range(40):
            rig.cal.update(rig.sample(gyro_z=float('nan')))
            rig.run(0.25)
        rig.cal.tick(rig.now + 1.0, data_age=0.01)
        self.assertEqual(rig.cal.state, BiasState.REJECTED)
        self.assertEqual(rig.cal.last_reason, 'attempt_timeout')

    def test_sample_gap_discards_the_window(self):
        rig = Rig()
        rig.arm()
        rig.run(3.0)
        rig.now += 1.0
        rig.stamp += 1.0
        rig.cal.update(rig.sample())
        self.assertEqual(rig.cal.last_reason, 'sample_gap')
        self.assertEqual(rig.cal.samples, 0)


class T05MotionEvidenceTest(unittest.TestCase):
    """T05: cumulative motion, non-zero cmd, lost grant and cancel."""

    def test_slow_odom_creep_discards_even_when_rate_is_zero(self):
        config = BiasConfig(warmup_seconds=0.0, quiet_seconds=0.0)
        rig = Rig(config=config)
        rig.arm()
        rig.step_motion = 0.0002  # 0.2 mm per sample: creep, not a jump
        rig.run(6.0)
        self.assertFalse(rig.cal.ready)
        self.assertEqual(rig.cal.epoch, 0)
        self.assertGreater(rig.cal.discards, 0,
                           'creep must discard windows instead of completing')

    def test_odom_rotation_discards(self):
        rig = Rig()
        rig.arm()
        rig.step_rotation = 0.0002
        rig.run(6.0)
        self.assertFalse(rig.cal.ready)
        self.assertEqual(rig.cal.epoch, 0)
        self.assertGreater(rig.cal.discards, 0)

    def test_nonzero_cmd_rejects_the_attempt(self):
        rig = Rig()
        rig.arm()
        rig.run(2.0)
        rig.cal.note_cmd_vel(True, rig.now)
        self.assertEqual(rig.cal.state, BiasState.REJECTED)
        self.assertEqual(rig.cal.last_reason, 'cmd_vel_nonzero')
        self.assertFalse(rig.cal.calibrating)

    def test_cmd_in_sample_rejects(self):
        rig = Rig()
        rig.arm()
        rig.cal.update(rig.sample(cmd_nonzero=True))
        self.assertEqual(rig.cal.state, BiasState.REJECTED)
        self.assertEqual(rig.cal.last_reason, 'cmd_vel_nonzero')

    def test_lost_grant_rejects_and_does_not_restart(self):
        rig = Rig()
        rig.arm()
        rig.run(2.0)
        rig.grant_ok = False
        rig.run(0.1)
        self.assertEqual(rig.cal.state, BiasState.REJECTED)
        self.assertEqual(rig.cal.last_reason, 'grant_lost')
        rig.grant_ok = True
        rig.run(5.0)
        self.assertFalse(rig.cal.ready)

    def test_operator_cancel_rejects(self):
        rig = Rig()
        rig.arm()
        rig.run(2.0)
        self.assertTrue(rig.cal.cancel('operator_cancel', rig.now))
        self.assertEqual(rig.cal.state, BiasState.REJECTED)
        self.assertEqual(rig.cal.last_reason, 'operator_cancel')

    def test_late_future_cannot_revive_a_cancelled_attempt(self):
        rig = Rig()
        rig.arm()
        rig.run(2.0)
        rig.cal.cancel('operator_cancel', rig.now)
        rig.run(10.0)
        self.assertFalse(rig.cal.ready)


class T06RecalibrationTest(unittest.TestCase):
    """T06: failed recalibration keeps the old bias; success bumps the epoch."""

    def _ready_rig(self, bias=MEASURED_BIAS):
        rig = Rig(bias=bias)
        rig.arm()
        rig.run(7.2)
        self.assertTrue(rig.cal.ready)
        return rig

    def test_failed_recalibration_keeps_bias_and_epoch(self):
        rig = self._ready_rig()
        bias = rig.cal.bias
        epoch = rig.cal.epoch
        r_gz = rig.cal.r_gz
        rig.arm()
        rig.run(1.0)
        rig.cal.note_cmd_vel(True, rig.now)
        self.assertTrue(rig.cal.ready)
        self.assertEqual(rig.cal.bias, bias)
        self.assertEqual(rig.cal.r_gz, r_gz)
        self.assertEqual(rig.cal.epoch, epoch)
        self.assertEqual(rig.cal.state, BiasState.REJECTED)

    def test_successful_recalibration_bumps_epoch(self):
        rig = self._ready_rig()
        epoch = rig.cal.epoch
        rig.arm()
        rig.run(7.2)
        self.assertEqual(rig.cal.epoch, epoch + 1)
        self.assertAlmostEqual(rig.cal.bias, MEASURED_BIAS, delta=2e-4)

    def test_recalibration_bias_change_is_atomic(self):
        rig = self._ready_rig()
        old = rig.cal.bias
        rig.bias = 0.002
        rig.arm()
        rig.run(7.2)
        self.assertNotEqual(rig.cal.bias, old)
        self.assertAlmostEqual(rig.cal.bias, 0.002, delta=2e-4)


class T07SlowRotationTest(unittest.TestCase):
    """T07: an unobservable constant slow rotation must not be claimed as bias."""

    def test_slow_rotation_without_any_wheel_evidence_is_indistinguishable(self):
        # 0.0069 rad/s is exactly the measured zero-bias case.  With wheels and
        # cmd both silent the algorithm cannot tell the two apart; the test
        # records that limitation instead of asserting a false guarantee.
        rig = Rig(bias=0.0069)
        rig.arm()
        rig.run(7.2)
        self.assertTrue(rig.cal.ready)
        self.assertAlmostEqual(rig.cal.bias, 0.0069, delta=2e-4)

    def test_same_rotation_with_wheel_motion_is_refused(self):
        rig = Rig(bias=0.0069)
        rig.arm()
        rig.step_rotation = 0.0004
        rig.run(7.2)
        self.assertFalse(rig.cal.ready)
        self.assertIn('odom_window_rotation', rig.cal.last_reason)

    def test_large_raw_rate_hits_the_initial_guard(self):
        rig = Rig(bias=0.05)
        rig.arm()
        rig.run(1.0)
        self.assertEqual(rig.cal.last_reason, 'raw_guard')
        self.assertFalse(rig.cal.ready)


class T08MotionPassThroughTest(unittest.TestCase):
    """T08: a real rotation passes through; nothing is clipped or learned."""

    def test_corrected_rate_is_not_clamped(self):
        import types
        message = types.SimpleNamespace(
            header=types.SimpleNamespace(
                stamp=types.SimpleNamespace(sec=1, nanosec=0),
                frame_id='imu_link'),
            orientation=types.SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0),
            angular_velocity=types.SimpleNamespace(x=0.0, y=0.0, z=0.45),
            angular_velocity_covariance=[0.0] * 9)
        corrected = apply_bias_to_imu(message, MEASURED_BIAS, 3e-7)
        self.assertAlmostEqual(corrected.angular_velocity.z,
                               0.45 - MEASURED_BIAS, places=9)

    def test_residual_is_frozen_during_motion_and_keeps_its_value(self):
        tracker = StationaryResidualTracker(tau=1.0, limit=1e-3,
                                            still_streak=0.0)
        for index in range(200):
            tracker.observe(index * 0.05, 2e-4, True)
        learned = tracker.residual
        self.assertGreater(learned, 1e-4)
        tracker.freeze()
        for index in range(100):
            tracker.observe(20.0 + index * 0.05, 0.4, True)
        self.assertEqual(tracker.residual, learned)
        self.assertFalse(tracker.tracking)
        tracker.resume()
        self.assertFalse(tracker.frozen)


class T09LearningWindowTest(unittest.TestCase):
    """T09: no learning during a task; only an explicit still session resumes."""

    def test_policy_disables_learning_until_explicitly_allowed(self):
        tracker = PolicyTracker(ttl=0.6)
        policy = MotionPolicy('s1', 1, 'NAVIGATING', False, False, '', 5.0)
        tracker.observe(policy, 5.0)
        self.assertFalse(tracker.learning_allowed(5.0))

        allow = MotionPolicy('s1', 2, 'IDLE', False, True, '', 5.1)
        tracker.observe(allow, 5.1)
        self.assertTrue(tracker.learning_allowed(5.1))

        # A task start publishes the forbid flag again; learning stops at once.
        forbid = MotionPolicy('s1', 3, 'PREPARING', False, False, '', 5.2)
        tracker.observe(forbid, 5.2)
        self.assertFalse(tracker.learning_allowed(5.2))


class T10PolicyProtocolTest(unittest.TestCase):
    """T10: stale/incorrect/multi-publisher policy must not authorise."""

    def test_stale_policy_expires(self):
        tracker = PolicyTracker(ttl=POLICY_TTL_SECONDS)
        tracker.observe(MotionPolicy('s1', 1, 'IDLE', True, True, 'r1', 10.0),
                        10.0)
        self.assertIsNotNone(tracker.current(10.0))
        self.assertIsNone(tracker.current(10.0 + POLICY_TTL_SECONDS + 0.1))
        self.assertIsNone(tracker.grant(10.0 + POLICY_TTL_SECONDS + 0.1))

    def test_session_change_clears_permission(self):
        tracker = PolicyTracker(ttl=5.0)
        tracker.observe(MotionPolicy('s1', 5, 'IDLE', True, True, 'r1', 10.0),
                        10.0)
        self.assertIsNotNone(tracker.grant(10.0))
        tracker.observe(MotionPolicy('s2', 1, 'IDLE', False, False, '', 10.1),
                        10.1)
        self.assertIsNone(tracker.grant(10.1))

    def test_seq_regression_is_rejected(self):
        tracker = PolicyTracker(ttl=5.0)
        tracker.observe(MotionPolicy('s1', 5, 'IDLE', True, False, 'r', 10.0),
                        10.0)
        accepted = tracker.observe(
            MotionPolicy('s1', 4, 'IDLE', False, False, '', 10.1), 10.1)
        self.assertFalse(accepted)
        self.assertEqual(tracker.fault, 'policy_seq_regressed')
        self.assertTrue(tracker.grant(10.1) is not None)

    def test_two_publishers_invalidate_everything(self):
        tracker = PolicyTracker(ttl=5.0)
        tracker.observe(MotionPolicy('s1', 1, 'IDLE', True, True, 'r', 10.0),
                        10.0)
        tracker.note_publishers(2)
        self.assertIsNone(tracker.grant(10.0))
        self.assertEqual(tracker.fault, 'policy_publisher_conflict')
        tracker.note_publishers(1)
        tracker.observe(MotionPolicy('s1', 2, 'IDLE', True, True, 'r', 10.2),
                        10.2)
        self.assertIsNotNone(tracker.grant(10.2))

    def test_malformed_policy_is_rejected(self):
        for payload in ('', 'not json', '{}',
                        '{"schema":2,"supervisor_session":"s","seq":1,'
                        '"motion_state":"IDLE","allow_calibrate":true,'
                        '"allow_residual":true,"calibration_request_id":""}',
                        '{"schema":1,"supervisor_session":"","seq":1,'
                        '"motion_state":"IDLE","allow_calibrate":true,'
                        '"allow_residual":true,"calibration_request_id":""}'):
            with self.assertRaises(Exception):
                parse_policy(payload, 10.0)

    def test_round_trip_encoding(self):
        policy = MotionPolicy('s1', 7, 'IDLE', True, False, 'req-9', 10.0)
        parsed = parse_policy(policy.to_json(), 11.0)
        self.assertEqual(parsed.session, 's1')
        self.assertEqual(parsed.seq, 7)
        self.assertTrue(parsed.allow_calibrate)
        self.assertFalse(parsed.allow_residual)
        self.assertEqual(parsed.calibration_request_id, 'req-9')
        self.assertFalse(parsed.fresh(12.0, ttl=0.6))


class ConfigMigrationTest(unittest.TestCase):
    """Section 4.2: legacy parameter split with explicit conflict errors."""

    def test_legacy_gate_maps_to_residual_limit_only(self):
        config, notes = config_from_parameters({'gyro_motion_limit': 0.005})
        self.assertEqual(config.residual_still_rate_limit, 0.005)
        self.assertEqual(config.initial_raw_guard, 0.02)
        self.assertTrue(any('gyro_motion_limit' in note for note in notes))

    def test_conflicting_legacy_and_new_value_is_an_error(self):
        with self.assertRaises(ConfigError):
            config_from_parameters({
                'gyro_motion_limit': 0.005,
                'residual_still_rate_limit': 0.004})

    def test_invalid_values_are_rejected(self):
        for kwargs in ({'warmup_seconds': -1.0},
                       {'collection_seconds': 0.0},
                       {'collection_min_samples': 0},
                       {'initial_raw_guard': 0.001},
                       {'mad_limit': float('nan')},
                       {'rgz_floor': 1e-3, 'rgz_ceiling': 1e-4}):
            with self.assertRaises(ConfigError):
                BiasConfig(**kwargs).validate()

    def test_guard_must_cover_the_allowed_bias(self):
        with self.assertRaises(ConfigError):
            BiasConfig(initial_raw_guard=0.005, bias_limit=0.01).validate()


class WarmupTest(unittest.TestCase):
    def test_calibration_waits_for_the_warmup_window(self):
        rig = Rig(warmup=2.0)
        rig.arm()
        rig.run(1.0)
        self.assertEqual(rig.cal.last_reason, 'warmup')
        self.assertEqual(rig.cal.samples, 0)
        self.assertFalse(rig.cal.ready)
        rig.run(9.0)
        self.assertTrue(rig.cal.ready)


try:
    import rclpy  # noqa: F401  (only to decide whether the wiring test can run)
    HAS_RCLPY = True
except Exception:  # noqa: BLE001 - desktop check-outs have no rclpy
    HAS_RCLPY = False


class ResidualLoopConvergenceTest(unittest.TestCase):
    """2026-11-03: the tracker must observe the *published* (corrected) rate.

    Feeding the pre-residual rate turns the loop into an integrator that winds
    up to its clamp and then leaves ``offset - limit`` uncorrected (measured
    1.35e-4 rad/s = 0.46 deg/min with residual pinned at -3e-4).
    """

    DT = 0.05
    SECONDS = 600.0
    OFFSET = 1.2e-4

    def _run(self, closed_loop, offset=None):
        from simple_follower_ros2.imu_bias import StationaryResidualTracker

        offset = self.OFFSET if offset is None else offset
        tracker = StationaryResidualTracker(tau=20.0, limit=3.0e-4,
                                            enabled=True, still_streak=3.0)
        now = 0.0
        residual = 0.0
        for _ in range(int(self.SECONDS / self.DT)):
            now += self.DT
            feed = offset - residual if closed_loop else offset
            residual = tracker.observe(now, feed, True)
        return offset - residual, residual

    def test_closed_loop_removes_the_offset(self):
        remaining, residual = self._run(closed_loop=True)
        self.assertAlmostEqual(remaining, 0.0, delta=1.0e-5)
        self.assertAlmostEqual(residual, self.OFFSET, delta=1.0e-4)

    def test_open_loop_winds_up_to_the_clamp(self):
        remaining, residual = self._run(closed_loop=False)
        self.assertAlmostEqual(residual, 3.0e-4, places=9)
        self.assertAlmostEqual(remaining, self.OFFSET - 3.0e-4, places=9)

    def test_closed_loop_stays_inside_the_clamp_for_small_offsets(self):
        remaining, residual = self._run(closed_loop=True, offset=5.0e-5)
        self.assertAlmostEqual(remaining, 0.0, delta=1.0e-5)
        self.assertLess(abs(residual), 3.0e-4)


class ResidualSaturationTest(unittest.TestCase):
    """Plan 63 B: a clamp that is pinned must be diagnosable, not invisible.

    Field data 2026-11-05: ``residual_z`` was exactly ``+3e-4`` (the limit)
    while the corrected gyro still showed ``+5.2e-4 rad/s``.  That state must be
    reported as ``at_limit``; it is a display hint, not a new start gate.
    """

    def _tracker(self, limit=3.0e-4):
        return StationaryResidualTracker(
            tau=20.0, limit=limit, enabled=True, still_streak=0.0)

    def test_a_fresh_tracker_is_ok(self):
        saturation = self._tracker().saturation()
        self.assertEqual(saturation['state'], 'ok')
        self.assertFalse(saturation['saturated'])
        self.assertEqual(saturation['ratio'], 0.0)

    def test_a_pinned_residual_is_at_limit(self):
        tracker = self._tracker()
        # An offset far above the clamp winds the residual up to the limit.
        for index in range(600):
            tracker.observe(index * 0.05, 2.0e-3, True)
        saturation = tracker.saturation()
        self.assertEqual(saturation['state'], 'at_limit')
        self.assertTrue(saturation['saturated'])
        self.assertAlmostEqual(saturation['ratio'], 1.0, places=3)
        self.assertAlmostEqual(saturation['limit'], 3.0e-4, places=12)

    def test_ninety_five_percent_is_reported_as_near_the_limit(self):
        tracker = self._tracker()
        tracker._residual = 2.9e-4
        self.assertEqual(tracker.saturation()['state'], 'near_limit')
        self.assertFalse(tracker.saturation()['saturated'])

    def test_recalibration_resets_the_residual_and_the_saturation(self):
        tracker = self._tracker()
        for index in range(600):
            tracker.observe(index * 0.05, 2.0e-3, True)
        self.assertTrue(tracker.saturation()['saturated'])
        # The node calls reset() only when the calibrator committed a new bias
        # (``ImuBiasCalibrator.update`` returning a result); the compensation
        # must then start from zero instead of the old clamp.
        tracker.reset()
        saturation = tracker.saturation()
        self.assertEqual(saturation['state'], 'ok')
        self.assertEqual(tracker.residual, 0.0)

    def test_parked_learning_never_absorbs_a_real_rotation(self):
        # Learning allowed (the parked path) is not the same as "still": a real
        # rotation must pass through the corrected stream untouched and must not
        # move the residual.
        tracker = self._tracker()
        for index in range(600):
            tracker.observe(index * 0.05, -5.0e-5, True)
        before = tracker.residual
        self.assertGreater(abs(before), 0.0)
        for index in range(20):
            tracker.observe(30.0 + index * 0.05, 0.4, False)
        self.assertEqual(tracker.residual, before)
        from types import SimpleNamespace
        message = SimpleNamespace(
            header=None,
            angular_velocity=SimpleNamespace(z=0.4),
            angular_velocity_covariance=[0.0] * 9)
        corrected = apply_bias_to_imu(
            message, 0.006927 + tracker.residual, 1.0e-6)
        self.assertAlmostEqual(corrected.angular_velocity.z,
                               0.4 - 0.006927 - tracker.residual, places=9)


try:
    import simple_follower_ros2.imu_bias_filter  # noqa: F401
    HAS_FILTER_NODE = True
except Exception:  # noqa: BLE001 - desktop check-outs lack rclpy/diagnostic_msgs
    HAS_FILTER_NODE = False


@unittest.skipUnless(HAS_FILTER_NODE,
                     'rclpy and diagnostic_msgs are required for the filter node')
class ResidualTrackerWiringTest(unittest.TestCase):
    """2026-11-03: the tracker enable flag must come from the configuration.

    The regression was ``enabled=False`` hard-coded while ``residual_enabled``
    defaulted to True, which left a 1.7e-4 rad/s residual that the EKF turned
    into 0.6 deg/min of heading drift.
    """

    def test_configuration_controls_the_enable_flag(self):
        from types import SimpleNamespace
        from simple_follower_ros2.imu_bias_filter import residual_tracker_enabled

        self.assertTrue(residual_tracker_enabled(None))
        self.assertTrue(residual_tracker_enabled(
            SimpleNamespace(residual_enabled=True)))
        self.assertFalse(residual_tracker_enabled(
            SimpleNamespace(residual_enabled=False)))

    def test_default_parameters_enable_the_tracker(self):
        from simple_follower_ros2.imu_bias_filter import (
            PARAMETER_DEFAULTS, residual_tracker_enabled)
        from simple_follower_ros2.imu_bias import config_from_parameters

        config, _notes = config_from_parameters(dict(PARAMETER_DEFAULTS))
        self.assertTrue(residual_tracker_enabled(config))


if __name__ == '__main__':
    unittest.main()
