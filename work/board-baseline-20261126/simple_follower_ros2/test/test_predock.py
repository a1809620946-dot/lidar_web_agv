"""Tests for the pre-dock target model (S3 prep, pure logic)."""

import math
import unittest

from simple_follower_ros2.predock import (
    BLOCK_APPROACH_RANGE,
    BLOCK_MISSING_APPROACH,
    BLOCK_MISSING_CALIBRATION,
    BLOCK_MISSING_YAW,
    BLOCK_REVISION_MISMATCH,
    BLOCK_UNKNOWN_CALIBRATION,
    GOAL_WAYPOINT,
    PreDockTarget,
    approach_axis,
    entry_point,
    final_check,
    final_errors,
    requires_spin,
    validate_target,
)


def target(**overrides):
    base = dict(x=1.0, y=0.0, yaw=0.0, goal_semantics='pre_dock',
                approach_length=0.5, calibration_id='cal-1',
                geometry_revision='g1', map_id='m', map_revision=1,
                graph_revision=4)
    base.update(overrides)
    return PreDockTarget(**base)


class ValidationTest(unittest.TestCase):
    CONTEXT = dict(map_id='m', map_revision=1, graph_revision=4,
                   calibrations={'cal-1'})

    def test_a_complete_pre_dock_target_passes(self):
        ok, blockers = validate_target(target(), **self.CONTEXT)
        self.assertTrue(ok, blockers)
        self.assertEqual(blockers, [])

    def test_a_plain_waypoint_keeps_its_old_meaning(self):
        waypoint = PreDockTarget(x=1.0, y=1.0, goal_semantics=GOAL_WAYPOINT)
        ok, blockers = validate_target(waypoint, **self.CONTEXT)
        self.assertTrue(ok, blockers)

    def test_missing_yaw_is_refused(self):
        ok, blockers = validate_target(target(yaw=None), **self.CONTEXT)
        self.assertFalse(ok)
        self.assertIn(BLOCK_MISSING_YAW, blockers)

    def test_missing_approach_is_refused(self):
        ok, blockers = validate_target(target(approach_length=None),
                                       **self.CONTEXT)
        self.assertFalse(ok)
        self.assertIn(BLOCK_MISSING_APPROACH, blockers)

    def test_approach_out_of_range_is_refused(self):
        ok, blockers = validate_target(target(approach_length=5.0),
                                       **self.CONTEXT)
        self.assertFalse(ok)
        self.assertIn(BLOCK_APPROACH_RANGE, blockers)

    def test_missing_calibration_is_refused(self):
        ok, blockers = validate_target(target(calibration_id=None),
                                       **self.CONTEXT)
        self.assertFalse(ok)
        self.assertIn(BLOCK_MISSING_CALIBRATION, blockers)

    def test_unknown_calibration_is_refused(self):
        ok, blockers = validate_target(target(calibration_id='nope'),
                                       **self.CONTEXT)
        self.assertFalse(ok)
        self.assertIn(BLOCK_UNKNOWN_CALIBRATION, blockers)

    def test_revision_mismatch_is_refused(self):
        ok, blockers = validate_target(target(graph_revision=3),
                                       **self.CONTEXT)
        self.assertFalse(ok)
        self.assertIn(BLOCK_REVISION_MISMATCH, blockers)
        self.assertEqual(len(blockers), 1)

    def test_all_blockers_are_reported_together(self):
        ok, blockers = validate_target(
            target(yaw=None, approach_length=None, calibration_id=None),
            **self.CONTEXT)
        self.assertFalse(ok)
        self.assertEqual(set(blockers),
                         {BLOCK_MISSING_YAW, BLOCK_MISSING_APPROACH,
                          BLOCK_MISSING_CALIBRATION})


class GeometryTest(unittest.TestCase):
    def test_entry_point_is_behind_the_goal_along_the_axis(self):
        entry, unit = entry_point(target())
        self.assertAlmostEqual(entry[0], 0.5, places=9)
        self.assertAlmostEqual(entry[1], 0.0, places=9)
        self.assertAlmostEqual(unit[0], 1.0, places=9)

    def test_entry_point_follows_a_ninety_degree_axis(self):
        entry, _unit = entry_point(target(yaw=math.pi / 2))
        self.assertAlmostEqual(entry[0], 1.0, places=9)
        self.assertAlmostEqual(entry[1], -0.5, places=9)

    def test_rear_stance_reverses_the_axis(self):
        front = approach_axis(target(stance='front'))
        rear = approach_axis(target(stance='rear'))
        self.assertAlmostEqual(front[0], -rear[0], places=9)
        self.assertAlmostEqual(front[1], -rear[1], places=9)

    def test_final_errors_are_along_the_approach_axis(self):
        errors = final_errors((0.9, 0.03, 0.0), target())
        self.assertAlmostEqual(errors['e_long_m'], 0.10, places=9)
        self.assertAlmostEqual(errors['e_lat_m'], -0.03, places=9)

    def test_reference_offset_moves_the_measured_point(self):
        # pose reference is C; the target wants B, which sits 0.13 m ahead.
        # C at 0.82 -> B at 0.95 -> 5 cm short of the goal at 1.00 (e_long > 0).
        errors = final_errors((0.82, 0.0, 0.0), target(),
                              reference_offset=(0.13, 0.0))
        self.assertAlmostEqual(errors['e_long_m'], 0.05, places=9)

    def test_tolerances_are_three_simultaneous_conditions(self):
        good = final_check({'e_long_m': 0.04, 'e_lat_m': -0.04,
                            'e_yaw_rad': math.radians(2.0)}, target())
        self.assertTrue(good['inside'])
        bad = final_check({'e_long_m': 0.04, 'e_lat_m': 0.06,
                           'e_yaw_rad': 0.0}, target())
        self.assertFalse(bad['inside'])
        self.assertFalse(bad['lat'])

    def test_spin_requirement_uses_the_yaw_tolerance(self):
        self.assertFalse(requires_spin(target(), math.radians(1.0),
                                       math.radians(3.0)))
        self.assertTrue(requires_spin(target(), math.radians(10.0),
                                      math.radians(3.0)))
        plain = PreDockTarget(x=0.0, y=0.0, goal_semantics=GOAL_WAYPOINT)
        self.assertFalse(requires_spin(plain, 0.0, 0.1))


if __name__ == '__main__':
    unittest.main()
