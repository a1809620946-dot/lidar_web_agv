"""Pure-logic tests for the V2.1 localization health model.

These cover the deterministic half of the F-matrix (F01, F03-F06, F16).  They
need no ROS: the controller feeds the same object with the values it used for
control, so a unit test here is a real test of the gate.
"""

import unittest

from simple_follower_ros2.localization_health import (
    CLOCK_JUMP,
    EDGE_STALE,
    EDGE_MISSING,
    OK,
    TF_FUTURE,
    TF_INVALID_POSE,
    TF_NO_PROGRESS,
    TF_STALE,
    TF_UNAVAILABLE,
    UNKNOWN,
    LocalizationTracker,
    Thresholds,
    classify_tf_error,
    pose_is_finite,
)

EDGES = (('map', 'odom_combined'), ('odom_combined', 'base_footprint'))


class TrackerCase(unittest.TestCase):
    def setUp(self):
        self.tracker = LocalizationTracker(
            thresholds=Thresholds(), session='boot:1', required_edges=EDGES)
        self.mono = 100.0
        self.ros = 1000.0          # offset 900 s, established on first evaluate

    def feed(self, stamp_offset=-0.05, pose=(1.0, 2.0, 0.3), edges=True,
             mono=None, ros=None):
        mono = self.mono if mono is None else mono
        ros = self.ros if ros is None else ros
        if edges:
            self.tracker.on_edge('map', 'odom_combined', ros + stamp_offset,
                                 mono)
            self.tracker.on_edge('odom_combined', 'base_footprint',
                                 ros + stamp_offset, mono)
        self.tracker.on_query(
            ros, mono, stamp=ros + stamp_offset, pose=pose, ok=True,
            elapsed=0.002)
        return self.tracker.evaluate(ros, mono)

    def assert_code(self, result, code):
        self.assertEqual(result.code, code, result.detail)


class BasicHealthTest(TrackerCase):
    def test_healthy_chain(self):
        result = self.feed()
        self.assertTrue(result.healthy, result.detail)
        self.assert_code(result, OK)
        self.assertAlmostEqual(result.metrics['combined_age_s'], 0.05, places=3)

    def test_unknown_before_first_query(self):
        result = self.tracker.evaluate(self.ros, self.mono)
        self.assertFalse(result.healthy)
        self.assert_code(result, UNKNOWN)

    def test_stale_stamp_is_rejected(self):
        self.feed()                      # establishes the clock baseline
        self.mono += 0.1
        self.ros += 0.1
        result = self.feed(stamp_offset=-1.2)
        self.assertFalse(result.healthy)
        self.assert_code(result, TF_STALE)
        self.assertIn('0.75', result.detail)

    def test_future_stamp_is_rejected(self):
        self.feed()
        self.mono += 0.1
        self.ros += 0.1
        result = self.feed(stamp_offset=0.6)
        self.assertFalse(result.healthy)
        self.assert_code(result, TF_FUTURE)

    def test_non_finite_pose_is_rejected(self):
        result = self.feed(pose=(float('nan'), 0.0, 0.0))
        self.assertFalse(result.healthy)
        self.assert_code(result, TF_INVALID_POSE)

    def test_missing_edge_is_reported(self):
        result = self.feed(edges=False)
        self.assertFalse(result.healthy)
        self.assert_code(result, EDGE_MISSING)


class ProgressTest(TrackerCase):
    def test_repeated_old_frame_does_not_refresh_progress(self):
        """A replayed frame keeps callback_silence small and both ages large.

        The age check fires first, which is correct - the replay IS stale data.
        The progress metric must still show the stall, otherwise a future
        change to the age window could silently accept it.
        """

        self.feed()
        stamp = self.ros - 0.05
        self.mono += 1.0
        self.ros += 1.0
        self.tracker.on_edge('map', 'odom_combined', stamp, self.mono)
        self.tracker.on_edge('odom_combined', 'base_footprint', stamp, self.mono)
        self.tracker.on_query(self.ros, self.mono, stamp=stamp,
                              pose=(1.0, 2.0, 0.3), ok=True)
        result = self.tracker.evaluate(self.ros, self.mono)
        self.assertFalse(result.healthy)
        self.assert_code(result, TF_STALE)
        self.assertGreaterEqual(result.metrics['progress_silence_s'], 1.0)

    def test_progress_guard_survives_an_old_combined_value(self):
        """The progress clock is a separate guard, not a copy of the age.

        A caller that evaluates between queries (readiness path, or a control
        loop that skipped the lookup) must still see the chain as stalled even
        when the last query itself succeeded.
        """

        self.feed()
        self.tracker._last_new_stamp_mono -= 1.0
        result = self.tracker.evaluate(self.ros, self.mono)
        self.assertFalse(result.healthy)
        self.assert_code(result, TF_NO_PROGRESS)

    def test_duplicate_edge_stamp_is_counted(self):
        self.feed()
        stamp = self.tracker.edges[('map', 'odom_combined')].stamp
        self.assertEqual(
            self.tracker.on_edge('map', 'odom_combined', stamp, self.mono),
            'duplicate')
        self.assertEqual(
            self.tracker.edges[('map', 'odom_combined')].duplicate, 1)

    def test_backward_edge_stamp_is_not_progress(self):
        self.feed()
        stamp = self.tracker.edges[('map', 'odom_combined')].stamp
        self.assertEqual(
            self.tracker.on_edge('map', 'odom_combined', stamp - 0.5,
                                 self.mono),
            'backward')
        self.assertEqual(
            self.tracker.edges[('map', 'odom_combined')].backward, 1)

    def test_distinct_stamps_ignore_repeats(self):
        since = self.mono
        for _ in range(4):
            self.feed()
        self.assertEqual(self.tracker.distinct_stamps_since(since), 1)
        for step in range(1, 6):
            self.mono += 0.1
            self.ros += 0.1
            self.feed(stamp_offset=-0.05 * (step + 1))
        self.assertEqual(self.tracker.distinct_stamps_since(since), 6)

    def test_edge_silence_is_detected_even_when_combined_is_fresh(self):
        self.feed()
        # Only the combined query keeps succeeding (interpolation); one
        # publisher has stopped entirely.
        self.mono += 1.0
        self.ros += 1.0
        self.tracker.on_edge('map', 'odom_combined', self.ros, self.mono)
        self.tracker.on_query(self.ros, self.mono, stamp=self.ros - 0.05,
                              pose=(1.0, 2.0, 0.3), ok=True)
        result = self.tracker.evaluate(self.ros, self.mono)
        self.assertFalse(result.healthy)
        self.assert_code(result, EDGE_STALE)
        self.assertIn('odom_combined->base_footprint', result.detail)


class ClockTest(TrackerCase):
    def test_clock_jump_invalidates_the_session(self):
        self.feed()
        self.mono += 0.1
        self.ros += 0.5            # wall clock stepped 0.4 s forward
        result = self.feed(mono=self.mono, ros=self.ros)
        self.assertFalse(result.healthy)
        self.assert_code(result, CLOCK_JUMP)
        # The jump is reported once, then the baseline is re-established.
        self.mono += 0.1
        self.ros += 0.1
        self.assertTrue(self.feed(mono=self.mono, ros=self.ros).healthy)

    def test_query_failure_classification(self):
        self.feed()
        self.mono += 0.1
        self.ros += 0.1
        self.tracker.on_query(
            self.ros, self.mono, ok=False,
            error='Lookup would require extrapolation into the future.')
        result = self.tracker.evaluate(self.ros, self.mono)
        self.assert_code(result, TF_FUTURE)

    def test_missing_frame_is_unavailable(self):
        self.feed()
        self.tracker.on_query(
            self.ros, self.mono, ok=False,
            error='Frame [map] does not exist')
        result = self.tracker.evaluate(self.ros, self.mono)
        self.assert_code(result, TF_UNAVAILABLE)


class HelperTest(unittest.TestCase):
    def test_pose_is_finite(self):
        self.assertTrue(pose_is_finite((0.0, 1.0, -3.0)))
        self.assertFalse(pose_is_finite((float('inf'), 0.0, 0.0)))
        self.assertFalse(pose_is_finite(None))
        self.assertFalse(pose_is_finite(('a', 0.0, 0.0)))

    def test_classify_error_keeps_prose_out_of_codes(self):
        self.assertEqual(classify_tf_error(''), TF_UNAVAILABLE)
        self.assertEqual(
            classify_tf_error('Lookup would require extrapolation into '
                              'the past'), TF_UNAVAILABLE)
        self.assertEqual(
            classify_tf_error('Lookup would require extrapolation into '
                              'the future'), TF_FUTURE)
        self.assertEqual(
            classify_tf_error('Could not find a connection between map and '
                              'base_footprint'), TF_UNAVAILABLE)

    def test_thresholds_report_units(self):
        values = Thresholds().as_dict()
        self.assertEqual(values['combined_max_age_s'], 0.75)
        self.assertEqual(values['prepare_min_new_stamps'], 5)
        self.assertTrue(all(key.endswith(('_s', '_stamps')) for key in values))


if __name__ == '__main__':
    unittest.main()
