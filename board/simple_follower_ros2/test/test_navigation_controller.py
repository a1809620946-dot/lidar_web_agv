"""Tests for the pure navigation_v3 tracking / arrival logic (S2 prep)."""

import math
import unittest

from simple_follower_ros2.navigation_controller import (
    FAIL_BEHIND,
    FAIL_CORRIDOR,
    FAIL_INVALID,
    FAIL_PAST_GOAL,
    ArrivalJudge,
    ArrivalTolerance,
    ProgressWatch,
    SegmentConfig,
    SegmentCommand,
    track_segment,
    wrap_angle,
)


class WrapTest(unittest.TestCase):
    def test_wraps_to_pi(self):
        self.assertAlmostEqual(wrap_angle(3 * math.pi / 2), -math.pi / 2, places=9)
        self.assertAlmostEqual(wrap_angle(-3 * math.pi / 2), math.pi / 2, places=9)


class TrackSignTest(unittest.TestCase):
    """The plan requires proof of the correction direction."""

    def test_left_of_path_steers_right(self):
        # path goes +x; robot at y=+0.05 (left, y is left positive), heading 0
        command = track_segment((0.2, 0.05, 0.0), (0.0, 0.0), (1.0, 0.0))
        self.assertTrue(command.reachable, command.reason)
        self.assertGreater(command.cross_track_m, 0.0)
        self.assertLess(command.angular, 0.0, 'must steer clockwise (right)')

    def test_right_of_path_steers_left(self):
        command = track_segment((0.2, -0.05, 0.0), (0.0, 0.0), (1.0, 0.0))
        self.assertLess(command.cross_track_m, 0.0)
        self.assertGreater(command.angular, 0.0, 'must steer counter-clockwise')

    def test_on_path_and_aligned_drives_straight(self):
        command = track_segment((0.2, 0.0, 0.0), (0.0, 0.0), (1.0, 0.0))
        self.assertGreater(command.linear, 0.0)
        self.assertAlmostEqual(command.angular, 0.0, places=9)

    def test_heading_right_of_the_target_turns_left(self):
        # right of the path and still pointing right of the lookahead point
        command = track_segment((0.5, -0.03, -0.1), (0.0, 0.0), (1.0, 0.0))
        self.assertGreater(command.angular, 0.0)

    def test_heading_left_of_the_target_turns_right(self):
        command = track_segment((0.5, -0.03, 0.3), (0.0, 0.0), (1.0, 0.0))
        self.assertLess(command.angular, 0.0)


class TrackLimitsTest(unittest.TestCase):
    def test_corridor_is_enforced(self):
        command = track_segment((0.2, 0.20, 0.0), (0.0, 0.0), (1.0, 0.0))
        self.assertFalse(command.reachable)
        self.assertEqual(command.reason, FAIL_CORRIDOR)
        self.assertEqual(command.linear, 0.0)

    def test_past_goal_is_refused(self):
        command = track_segment((1.4, 0.0, 0.0), (0.0, 0.0), (1.0, 0.0))
        self.assertFalse(command.reachable)
        self.assertEqual(command.reason, FAIL_PAST_GOAL)

    def test_target_behind_near_goal_is_refused(self):
        # past the goal and facing away from it: driving forward would never
        # reach the goal, so this must be refused rather than spun around.
        command = track_segment((1.05, 0.0, 0.0), (0.0, 0.0), (1.0, 0.0))
        self.assertFalse(command.reachable)
        self.assertEqual(command.reason, FAIL_BEHIND)

    def test_invalid_pose_is_refused(self):
        command = track_segment((float('nan'), 0.0, 0.0), (0.0, 0.0), (1.0, 0.0))
        self.assertFalse(command.reachable)
        self.assertEqual(command.reason, FAIL_INVALID)

    def test_lookahead_is_clipped_to_the_segment(self):
        # Report 39 P2-5: the previous assertion compared a value with itself
        # (``curvature <= abs(curvature) + 1e-9``) and was true for every finite
        # number.  Now the pursuit point itself is observable.
        command = track_segment((0.9, 0.0, 0.0), (0.0, 0.0), (1.0, 0.0),
                                SegmentConfig(lookahead_m=0.5))
        self.assertTrue(command.reachable, command.reason)
        self.assertAlmostEqual(command.lookahead_s, 1.0, places=9)
        self.assertAlmostEqual(command.lookahead_point[0], 1.0, places=9)
        # the unclipped point would have been at s = 0.9 + 0.5 = 1.4
        self.assertLess(command.lookahead_s, 0.9 + 0.5 - 1e-9)

    def test_clipped_lookahead_changes_the_correction(self):
        # Same pose, same 5 cm offset: clipping at the goal makes the pursuit
        # angle (and therefore the curvature command) much sharper than an
        # unclipped point 0.5 m past it.  A tautological assertion cannot pass.
        config = SegmentConfig(lookahead_m=0.5, curvature_limit=100.0)
        clipped = track_segment((0.9, 0.05, 0.0), (0.0, 0.0), (1.0, 0.0), config)
        unclipped = track_segment((0.9, 0.05, 0.0), (0.0, 0.0), (1.4, 0.0), config)
        self.assertTrue(clipped.reachable, clipped.reason)
        self.assertTrue(unclipped.reachable, unclipped.reason)
        self.assertAlmostEqual(clipped.lookahead_s, 1.0, places=9)
        self.assertAlmostEqual(unclipped.lookahead_s, 1.4, places=9)
        self.assertAlmostEqual(clipped.curvature, -8.0, places=6)
        self.assertGreater(abs(clipped.curvature),
                           abs(unclipped.curvature) + 1.0)

    def test_speed_respects_angular_limit(self):
        config = SegmentConfig(max_angular_rad_s=0.15)
        command = track_segment((0.2, 0.10, 0.0), (0.0, 0.0), (1.0, 0.0), config)
        if command.reachable:
            self.assertLessEqual(abs(command.angular), config.max_angular_rad_s + 1e-9)
            self.assertLessEqual(
                command.linear * abs(command.curvature),
                config.max_angular_rad_s + 1e-9)

    def test_approach_radius_slows_down(self):
        fast = track_segment((0.2, 0.0, 0.0), (0.0, 0.0), (1.0, 0.0))
        slow = track_segment((0.85, 0.0, 0.0), (0.0, 0.0), (1.0, 0.0))
        self.assertGreater(fast.linear, slow.linear)

    def test_zero_length_segment_is_refused(self):
        command = track_segment((0.0, 0.0, 0.0), (1.0, 1.0), (1.0, 1.0))
        self.assertFalse(command.reachable)
        self.assertEqual(command.reason, FAIL_INVALID)


class ArrivalTest(unittest.TestCase):
    GOAL = (1.0, 0.0, 0.0)
    UNIT = (1.0, 0.0)

    def _feed(self, judge, pose, start=0.0, steps=8, dt=0.1, stamps=True):
        result = None
        for index in range(steps):
            result = judge.update(start + index * dt, pose, self.GOAL,
                                  self.UNIT,
                                  stamp=None if not stamps else 1000 + index)
        return result

    def test_arrival_needs_the_stable_window(self):
        judge = ArrivalJudge()
        early = judge.update(0.0, (1.0, 0.0, 0.0), self.GOAL, self.UNIT, stamp=1)
        self.assertFalse(early['satisfied'])
        self.assertEqual(early['reason'], 'settling')
        result = self._feed(judge, (1.0, 0.0, 0.0))
        self.assertTrue(result['satisfied'], result)

    def test_six_centimetres_long_is_not_arrived(self):
        judge = ArrivalJudge()
        result = self._feed(judge, (0.94, 0.0, 0.0))
        self.assertFalse(result['satisfied'])
        self.assertEqual(result['reason'], 'outside_tolerance')
        self.assertAlmostEqual(result['e_long'], 0.06, places=6)

    def test_four_centimetres_lateral_passes_but_six_does_not(self):
        judge = ArrivalJudge()
        self.assertTrue(self._feed(judge, (1.0, 0.04, 0.0))['satisfied'])
        judge.reset()
        result = judge.update(0.0, (1.0, 0.06, 0.0), self.GOAL, self.UNIT, stamp=1)
        self.assertFalse(result['satisfied'])
        self.assertAlmostEqual(result['e_lat'], -0.06, places=6)

    def test_yaw_tolerance(self):
        judge = ArrivalJudge(tolerance=ArrivalTolerance(yaw_rad=math.radians(3.0)))
        inside = self._feed(judge, (1.0, 0.0, math.radians(2.0)))
        self.assertTrue(inside['satisfied'])
        judge.reset()
        outside = self._feed(judge, (1.0, 0.0, math.radians(4.0)))
        self.assertFalse(outside['satisfied'])

    def test_distinct_stamp_requirement(self):
        judge = ArrivalJudge()
        result = self._feed(judge, (1.0, 0.0, 0.0), stamps=False, steps=4)
        # no stamps -> the 5-distinct-stamp requirement cannot be met
        self.assertFalse(result['satisfied'])
        self.assertEqual(result['reason'], 'settling')

    def test_errors_are_along_the_approach_axis(self):
        judge = ArrivalJudge()
        result = judge.update(0.0, (0.9, 0.03, 0.0), (1.0, 0.0, 0.0), (1.0, 0.0))
        self.assertAlmostEqual(result['e_long'], 0.10, places=6)
        self.assertAlmostEqual(result['e_lat'], -0.03, places=6)


class ProgressTest(unittest.TestCase):
    def test_stalled_when_commands_continue_without_progress(self):
        watch = ProgressWatch(window_s=3.0, min_progress_m=0.02)
        reported = False
        for index in range(40):
            reported = reported or watch.update(
                index * 0.1, 0.0, commanding=True)['stalled']
        self.assertTrue(reported, 'a 3 s window without progress must report STALLED')

    def test_progress_resets_the_window(self):
        watch = ProgressWatch(window_s=3.0, min_progress_m=0.02)
        reported = False
        for index in range(40):
            reported = reported or watch.update(
                index * 0.1, index * 0.01, commanding=True)['stalled']
        self.assertFalse(reported)

    def test_no_commands_never_reports_stalled(self):
        watch = ProgressWatch(window_s=1.0)
        reported = False
        for index in range(20):
            reported = reported or watch.update(
                index * 0.1, 0.0, commanding=False)['stalled']
        self.assertFalse(reported)


if __name__ == '__main__':
    unittest.main()
