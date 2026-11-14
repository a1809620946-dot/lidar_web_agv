"""Tests for the navigation_v3 controller wiring (S2).

The pure geometry lives in ``navigation_controller`` and is tested separately.
This file covers the parts report 39 lists as *missing before S2 may publish*:

* the stop contract (zero command inside the tolerance, stability window, and
  an explicit failure when the window cannot be proven);
* acceleration limits at the single exit, with an immediate stop;
* failure codes instead of silent re-alignment;
* the closed loop on a kinematic plant (arrival, overshoot, lateral kick);
* shadow sampling that cannot disturb the pilot that drives.
"""

import math
import unittest

from simple_follower_ros2.navigation_pilot import (
    FAIL_ARRIVAL,
    FAIL_CORRIDOR,
    FAIL_DRIFT,
    FAIL_INVALID,
    FAIL_PAST_GOAL,
    FAIL_ROUTE,
    FAIL_STALLED,
    FAIL_TIMEOUT,
    PILOT_LEGACY,
    PILOT_V3,
    PILOT_V3_ENABLE_ENV,
    PILOT_V3_SHADOW,
    CommandLimiter,
    NavigationPilotV3,
    ShadowComparison,
    ShadowRun,
    V3Limits,
    normalize_pilot_mode,
    percentile,
    pilot_mode_known,
    route_failure_reason_code,
    start_refusal,
)
from simple_follower_ros2.waypoint_pilot import (
    PilotOutput,
    PilotState,
    Pose2D,
    Waypoint,
)


def tick(pilot, pose, now, stamp=None):
    return pilot.update(pose, now, stamp)


def drive_until(pilot, pose, *, dt=0.05, limit=4000, stamps=True,
                integrate=True, kick=None, start=0.05):
    """Integrate a unicycle plant with the pilot's commands.

    Returns ``(last_output, pose, samples)`` where ``samples`` is a list of
    ``(pose, output)`` pairs for invariant checks.
    """

    stamp = 0
    samples = []
    for step in range(limit):
        now = start + step * dt
        if stamps:
            stamp += 1
        geometry = pilot.planned_errors(pose)
        output = pilot.update(pose, now, stamp if stamps else None)
        samples.append((pose, output, geometry))
        if abs(output.linear) > 1e-12 or abs(output.angular) > 1e-12:
            if integrate:
                pose = Pose2D(
                    pose.x + output.linear * math.cos(pose.yaw) * dt,
                    pose.y + output.linear * math.sin(pose.yaw) * dt,
                    pose.yaw + output.angular * dt)
        if kick is not None and step == kick[0]:
            pose = Pose2D(pose.x + kick[1], pose.y + kick[2], pose.yaw + kick[3])
        if output.state in (PilotState.SUCCEEDED, PilotState.FAILED):
            return output, pose, samples
    return samples[-1][1], pose, samples


def driving_pilot(points, pose, limits=None):
    """Put a pilot into the DRIVE state of its last-but-one segment.

    White box on purpose: several invariants (arrival, timeout) need a known
    segment without replaying the whole route in front of them.
    """

    pilot = NavigationPilotV3(points, limits)
    pilot.index = len(points) - 1
    pilot._begin_align(0.0)
    pilot._begin_drive(pose, 0.0)
    return pilot


class ModeTest(unittest.TestCase):
    def test_known_values(self):
        self.assertEqual(normalize_pilot_mode(None), PILOT_LEGACY)
        self.assertEqual(normalize_pilot_mode(''), PILOT_LEGACY)
        self.assertEqual(normalize_pilot_mode('legacy'), PILOT_LEGACY)
        self.assertEqual(normalize_pilot_mode('navigation_v3'), PILOT_V3)
        self.assertEqual(normalize_pilot_mode(' V3 '), PILOT_V3)
        self.assertEqual(normalize_pilot_mode('navigation_v3_shadow'),
                         PILOT_V3_SHADOW)

    def test_unknown_never_enables_the_new_controller(self):
        self.assertEqual(normalize_pilot_mode('navigation_v4'), PILOT_LEGACY)
        self.assertEqual(normalize_pilot_mode(42), PILOT_LEGACY)
        self.assertFalse(pilot_mode_known('navigation_v4'))
        self.assertFalse(pilot_mode_known(42))
        self.assertTrue(pilot_mode_known('navigation_v3'))
        self.assertTrue(pilot_mode_known(None))


class LimiterTest(unittest.TestCase):
    def setUp(self):
        self.limits = V3Limits()
        self.limiter = CommandLimiter(self.limits)

    def test_first_command_waits_for_a_known_dt(self):
        linear, angular, status = self.limiter.apply(0.05, 0.15, 10.0)
        self.assertEqual((linear, angular), (0.0, 0.0))
        self.assertEqual(status, 'stop')

    def test_ramp_is_bounded_by_the_acceleration(self):
        self.limiter.apply(0.0, 0.0, 10.0)
        linear, _angular, _status = self.limiter.apply(0.05, 0.0, 10.05)
        self.assertLessEqual(linear, 0.10 * 0.05 + 1e-12)
        for step in range(1, 40):
            linear, _a, _s = self.limiter.apply(
                0.05, 0.0, 10.05 + step * 0.05)
            self.assertLessEqual(linear, 0.05 + 1e-12)
        self.assertAlmostEqual(linear, 0.05, places=9)

    def test_stop_is_immediate(self):
        self.limiter.apply(0.0, 0.0, 0.0)
        for step in range(20):
            self.limiter.apply(0.05, 0.0, step * 0.05)
        linear, angular, status = self.limiter.apply(0.0, 0.0, 1.0)
        self.assertEqual((linear, angular), (0.0, 0.0))
        self.assertEqual(status, 'stop')

    def test_time_not_advancing_yields_zero_but_keeps_state(self):
        self.limiter.apply(0.0, 0.0, 5.0)
        self.limiter.apply(0.05, 0.0, 5.05)
        before = self.limiter.linear
        self.assertGreater(before, 0.0)
        linear, angular, status = self.limiter.apply(0.05, 0.0, 5.05)
        self.assertEqual((linear, angular), (0.0, 0.0))
        self.assertEqual(status, 'invalid_time')
        self.assertAlmostEqual(self.limiter.linear, before, places=9)

    def test_nan_is_rejected(self):
        linear, angular, status = self.limiter.apply(float('nan'), 0.1, 1.0)
        self.assertEqual((linear, angular), (0.0, 0.0))
        self.assertEqual(status, 'invalid_command')

    def test_large_dt_is_clamped(self):
        self.limiter.apply(0.0, 0.0, 0.0)
        linear, _angular, _status = self.limiter.apply(0.05, 0.0, 100.0)
        self.assertLessEqual(linear, self.limits.max_linear_accel_m_s2
                             * self.limits.max_dt_s + 1e-12)

    def test_angular_acceleration_is_bounded(self):
        self.limiter.apply(0.0, 0.0, 0.0)
        _linear, angular, _status = self.limiter.apply(0.0, 0.15, 0.05)
        self.assertLessEqual(angular, 0.30 * 0.05 + 1e-12)


class RouteValidationTest(unittest.TestCase):
    def test_one_point_route_fails_instead_of_driving(self):
        pilot = NavigationPilotV3([Waypoint(0.0, 0.0)])
        output = pilot.update(Pose2D(0.0, 0.0, 0.0), 0.0, 1)
        self.assertEqual(output.state, PilotState.FAILED)
        self.assertEqual(output.reason, FAIL_ROUTE)
        self.assertEqual(output.linear, 0.0)

    def test_duplicate_points_fail_instead_of_driving(self):
        pilot = NavigationPilotV3(
            [Waypoint(0.0, 0.0), Waypoint(1.0, 0.0), Waypoint(1.0, 0.0)])
        output = pilot.update(Pose2D(0.0, 0.0, 0.0), 0.0, 1)
        self.assertEqual(output.reason, FAIL_ROUTE)


class AlignTest(unittest.TestCase):
    def test_misaligned_start_rotates_in_place_within_limits(self):
        pilot = NavigationPilotV3([Waypoint(0.0, 0.0), Waypoint(2.0, 0.0)])
        pose = Pose2D(0.0, 0.0, math.radians(-90.0))
        first = tick(pilot, pose, 0.0, 1)
        self.assertEqual(first.linear, 0.0)
        second = tick(pilot, pose, 0.05, 2)
        self.assertEqual(second.linear, 0.0)
        self.assertGreater(second.angular, 0.0, 'must turn towards the segment')
        self.assertLessEqual(abs(second.angular), 0.15 + 1e-12)

    def test_start_coincident_with_first_node_aligns_to_the_next_point(self):
        pilot = NavigationPilotV3([Waypoint(0.0, 0.0), Waypoint(2.0, 0.0)])
        pose = Pose2D(0.0, 0.0, math.radians(90.0))
        output = tick(pilot, pose, 0.0, 1)
        # atan2(0, 0) would be 0 and "aligned"; instead it must turn to face +x
        self.assertNotEqual(output.state, PilotState.DRIVE)
        second = tick(pilot, pose, 0.05, 2)
        self.assertLess(second.angular, 0.0)


class ArrivalContractTest(unittest.TestCase):
    def _pilot_at_goal(self, pose, goal=(2.0, 0.0, None), limits=None):
        points = [Waypoint(0.0, 0.0), Waypoint(1.0, 0.0),
                  Waypoint(goal[0], goal[1], goal[2])]
        return driving_pilot(points, Pose2D(1.0, 0.0, 0.0), limits)

    def test_six_centimetres_short_keeps_driving(self):
        pilot = self._pilot_at_goal(None)
        pose = Pose2D(1.94, 0.0, 0.0)
        tick(pilot, pose, 0.05, 1)      # limiter learns the dt first
        output = tick(pilot, pose, 0.10, 2)
        self.assertEqual(output.state, PilotState.DRIVE)
        self.assertGreater(output.linear, 0.0)

    def test_inside_the_stop_band_commands_exactly_zero(self):
        pilot = self._pilot_at_goal(None)
        output = tick(pilot, Pose2D(1.985, 0.0, 0.0), 0.05, 1)
        self.assertEqual(output.state, PilotState.SETTLING)
        self.assertEqual(output.linear, 0.0)
        self.assertEqual(output.angular, 0.0)

    def test_arrival_needs_five_distinct_stamps(self):
        pilot = self._pilot_at_goal(None)
        pose = Pose2D(1.99, 0.0, 0.0)
        output = tick(pilot, pose, 0.05, 100)
        self.assertEqual(output.state, PilotState.SETTLING)
        # four distinct stamps over more than the 0.5 s window: not enough
        for index, stamp in enumerate((101, 102, 103, 104)):
            output = tick(pilot, pose, 0.15 + index * 0.2, stamp)
            self.assertEqual(output.state, PilotState.SETTLING, output.state)
            self.assertEqual(output.linear, 0.0)
        output = tick(pilot, pose, 0.95, 105)
        self.assertEqual(output.state, PilotState.HOLD)

    def test_frozen_pose_stamp_fails_instead_of_driving_on(self):
        pilot = self._pilot_at_goal(None)
        pose = Pose2D(1.99, 0.0, 0.0)
        seen = []
        for step in range(200):
            output = tick(pilot, pose, 0.05 + step * 0.05, 7)
            seen.append((output.state, output.linear, output.angular))
            if output.state in (PilotState.SUCCEEDED, PilotState.FAILED):
                break
        self.assertEqual(output.state, PilotState.FAILED)
        self.assertEqual(output.reason, FAIL_ARRIVAL)
        # every command while settling was zero: no "creep until it looks right"
        self.assertTrue(all(item[1] == 0.0 and item[2] == 0.0
                            for item in seen[1:]))

    def test_last_point_finishes_with_success(self):
        pilot = self._pilot_at_goal(None)
        pose = Pose2D(1.99, 0.0, 0.0)
        output = None
        stamps = 200
        for step in range(60):
            output = tick(pilot, pose, 0.05 + step * 0.1, stamps + step)
            if output.state == PilotState.SUCCEEDED:
                break
        self.assertEqual(output.state, PilotState.SUCCEEDED)
        self.assertEqual(output.linear, 0.0)


class FailureTest(unittest.TestCase):
    def test_corridor_exceeded(self):
        points = [Waypoint(0.0, 0.0), Waypoint(1.0, 0.0), Waypoint(2.0, 0.0)]
        pilot = driving_pilot(points, Pose2D(1.0, 0.0, 0.0))
        output = tick(pilot, Pose2D(1.0, 0.20, 0.0), 0.05, 1)
        self.assertEqual(output.state, PilotState.FAILED)
        self.assertEqual(output.reason, FAIL_CORRIDOR)
        self.assertEqual(output.linear, 0.0)

    def test_past_goal_is_refused(self):
        points = [Waypoint(0.0, 0.0), Waypoint(1.0, 0.0), Waypoint(2.0, 0.0)]
        pilot = driving_pilot(points, Pose2D(1.0, 0.0, 0.0))
        output = tick(pilot, Pose2D(2.30, 0.0, 0.0), 0.05, 1)
        self.assertEqual(output.reason, FAIL_PAST_GOAL)

    def test_stall_is_reported_with_zero_output(self):
        points = [Waypoint(0.0, 0.0), Waypoint(1.0, 0.0), Waypoint(3.0, 0.0)]
        pilot = driving_pilot(points, Pose2D(2.0, 0.0, 0.0))
        pose = Pose2D(2.0, 0.0, 0.0)
        output = None
        for step in range(120):
            output = tick(pilot, pose, 0.05 + step * 0.05, step + 1)
            if output.state == PilotState.FAILED:
                break
        self.assertEqual(output.reason, FAIL_STALLED)
        self.assertEqual(output.linear, 0.0)

    def test_segment_timeout_uses_the_planned_length(self):
        limits = V3Limits(progress_min_m=-1.0)
        points = [Waypoint(0.0, 0.0), Waypoint(1.0, 0.0), Waypoint(1.5, 0.0)]
        pilot = driving_pilot(points, Pose2D(1.0, 0.0, 0.0), limits)
        output = None
        for step in range(2000):
            output = tick(pilot, Pose2D(1.0, 0.0, 0.0), 0.05 + step * 0.05,
                          step + 1)
            if output.state == PilotState.FAILED:
                break
        self.assertEqual(output.reason, FAIL_TIMEOUT)

    def test_nan_pose_is_refused(self):
        pilot = NavigationPilotV3([Waypoint(0.0, 0.0), Waypoint(1.0, 0.0)])
        output = tick(pilot, Pose2D(float('nan'), 0.0, 0.0), 0.0, 1)
        self.assertEqual(output.reason, FAIL_INVALID)

    def test_clock_going_backwards_commands_nothing(self):
        pilot = NavigationPilotV3([Waypoint(0.0, 0.0), Waypoint(2.0, 0.0)])
        pose = Pose2D(0.0, 0.0, 0.0)
        for step in range(20):
            tick(pilot, pose, step * 0.05, step)
        linear, angular = pilot.update(pose, 0.10, 99).linear, None
        backward = pilot.update(pose, 0.05, 100)
        self.assertEqual(backward.linear, 0.0)
        self.assertEqual(backward.angular, 0.0)
        self.assertTrue(math.isfinite(linear))


class TerminalYawTest(unittest.TestCase):
    def test_final_yaw_is_corrected_without_linear_motion(self):
        output, pose, samples = drive_until(
            NavigationPilotV3(
                [Waypoint(0.0, 0.0), Waypoint(1.0, 0.0, math.radians(90.0))]),
            Pose2D(0.0, 0.0, 0.0))
        self.assertEqual(output.state, PilotState.SUCCEEDED)
        self.assertLess(abs(math.degrees(pose.yaw) - 90.0), 3.0)
        turning = [item for item in samples
                   if item[1].state in (PilotState.TERMINAL_ALIGN,)]
        self.assertTrue(turning, 'a 90 deg final yaw must be corrected')
        self.assertTrue(all(item[1].linear == 0.0 for item in turning))
        self.assertTrue(all(abs(item[1].angular) <= 0.15 + 1e-12
                            for item in turning))

    def test_large_final_yaw_is_refused_not_spun(self):
        points = [Waypoint(0.0, 0.0), Waypoint(1.0, 0.0, math.radians(90.0))]
        pilot = driving_pilot(points, Pose2D(0.0, 0.0, 0.0))
        output = tick(pilot, Pose2D(1.0, 0.0, math.radians(-120.0)), 0.05, 1)
        self.assertEqual(output.state, PilotState.FAILED)
        self.assertEqual(output.reason, 'target_behind')
        self.assertEqual(output.linear, 0.0)


class ClosedLoopTest(unittest.TestCase):
    """A kinematic plant is not the vehicle, but it does prove convergence."""

    def _check_invariants(self, samples):
        previous = None
        dt = 0.05
        for _pose, output, _geometry in samples:
            self.assertTrue(math.isfinite(output.linear))
            self.assertTrue(math.isfinite(output.angular))
            self.assertLessEqual(
                abs(output.linear), V3Limits().max_linear_m_s + 1e-9)
            self.assertLessEqual(
                abs(output.angular), V3Limits().max_angular_rad_s + 1e-9)
            if previous is not None:
                if output.linear != 0.0 and previous.linear != 0.0:
                    self.assertLessEqual(
                        abs(output.linear - previous.linear),
                        V3Limits().max_linear_accel_m_s2 * dt + 1e-9)
                if output.angular != 0.0 and previous.angular != 0.0:
                    self.assertLessEqual(
                        abs(output.angular - previous.angular),
                        V3Limits().max_angular_accel_rad_s2 * dt + 1e-9)
            previous = output

    def test_straight_segment_arrives_without_overshoot(self):
        output, pose, samples = drive_until(
            NavigationPilotV3([Waypoint(0.0, 0.0), Waypoint(2.0, 0.0)]),
            Pose2D(0.0, 0.0, 0.0))
        self.assertEqual(output.state, PilotState.SUCCEEDED)
        self._check_invariants(samples)
        self.assertLessEqual(abs(pose.x - 2.0), 0.05 + 1e-9)
        self.assertGreaterEqual(pose.x, 2.0 - 0.05 - 1e-9,
                                'must not stop 6 cm short')
        self.assertLessEqual(abs(pose.y), 0.01)
        self.assertFalse([item for item in samples
                          if item[1].event == 'realign'])

    def test_corner_route_stays_in_the_corridor(self):
        points = [Waypoint(0.0, 0.0), Waypoint(2.0, 0.0), Waypoint(2.0, 2.0)]
        output, pose, samples = drive_until(
            NavigationPilotV3(points), Pose2D(0.0, 0.0, 0.0), limit=8000)
        self.assertEqual(output.state, PilotState.SUCCEEDED)
        self._check_invariants(samples)
        self.assertLessEqual(math.hypot(pose.x - 2.0, pose.y - 2.0), 0.07)
        crosses = [abs(item[2]['cross']) for item in samples
                   if item[1].state == PilotState.DRIVE
                   and item[2].get('cross') is not None]
        self.assertLessEqual(max(crosses), 0.05)

    def test_lateral_kick_is_corrected(self):
        points = [Waypoint(0.0, 0.0), Waypoint(3.0, 0.0)]
        output, pose, samples = drive_until(
            NavigationPilotV3(points), Pose2D(0.0, 0.0, 0.0),
            kick=(200, 0.0, 0.03, 0.0))
        self.assertEqual(output.state, PilotState.SUCCEEDED)
        self._check_invariants(samples)
        self.assertLessEqual(abs(pose.y), 0.02)
        crosses = [abs(item[2]['cross']) for item in samples
                   if item[1].state == PilotState.DRIVE
                   and item[2].get('cross') is not None]
        self.assertLessEqual(max(crosses), 0.04)


class ShadowTest(unittest.TestCase):
    def test_percentile(self):
        self.assertIsNone(percentile([], 0.95))
        values = [0.0, 1.0, 2.0, 3.0, 4.0]
        self.assertAlmostEqual(percentile(values, 0.5), 2.0)
        self.assertAlmostEqual(percentile(values, 1.0), 4.0)
        self.assertAlmostEqual(percentile(values, 0.0), 0.0)

    def test_shadow_publishes_nothing_and_counts_both_sides(self):
        run = ShadowRun([Waypoint(0.0, 0.0), Waypoint(3.0, 0.0)])
        pose = Pose2D(0.0, 0.0, 0.0)
        legacy = PilotOutput(0.12, 0.0, PilotState.DRIVE, 1, 2, 'realign', '')
        for step in range(40):
            output = run.step(pose, step * 0.05, step, legacy)
            self.assertIsInstance(output, PilotOutput)
        summary = run.summary()
        self.assertEqual(summary['samples'], 40)
        self.assertEqual(summary['legacy_realigns'], 40)
        self.assertEqual(summary['v3_failures'], 0)
        self.assertIn('cross_p95_m', summary)
        self.assertIn('note', summary)
        # the driving pilot's command is what the summary reports
        self.assertGreater(summary['legacy_linear_max'], 0.0)

    def test_shadow_failure_is_counted_once(self):
        comparison = ShadowComparison()
        failed = PilotOutput(0.0, 0.0, PilotState.FAILED, 1, 2, '', 'x',
                             FAIL_PAST_GOAL)
        for step in range(3):
            comparison.add(step * 0.05, {'along': 1.0, 'cross': 0.01},
                           failed, PilotOutput(0.0, 0.0, PilotState.DRIVE, 1, 2))
        summary = comparison.summary()
        self.assertEqual(summary['v3_failures'], 3)
        self.assertEqual(summary['v3_first_failure'], FAIL_PAST_GOAL)


class InterlockTest(unittest.TestCase):
    def test_v3_cannot_start_without_the_board_switch(self):
        self.assertIsNone(start_refusal(PILOT_LEGACY, False))
        self.assertIsNone(start_refusal(PILOT_V3_SHADOW, False))
        self.assertIsNone(start_refusal(PILOT_V3, True))
        refusal = start_refusal(PILOT_V3, False)
        self.assertIsNotNone(refusal)
        message, code = refusal
        self.assertEqual(code, 'PILOT_V3_DISABLED')
        self.assertIn(PILOT_V3_ENABLE_ENV, message)

    def test_failure_reason_codes_keep_legacy_wording(self):
        legacy_failed = PilotOutput(0.0, 0.0, PilotState.FAILED, 0, 2)
        self.assertEqual(route_failure_reason_code(legacy_failed),
                         'ROUTE_FAILED')
        canceled = PilotOutput(0.0, 0.0, PilotState.CANCELED, 0, 2)
        self.assertEqual(route_failure_reason_code(canceled),
                         'ROUTE_CANCELED')
        v3_failed = PilotOutput(0.0, 0.0, PilotState.FAILED, 0, 2, '', '',
                                FAIL_CORRIDOR)
        self.assertEqual(route_failure_reason_code(v3_failed),
                         'ROUTE_CORRIDOR_EXCEEDED')


class SnapshotTest(unittest.TestCase):
    def test_snapshot_is_finite_and_names_the_controller(self):
        pilot = NavigationPilotV3([Waypoint(0.0, 0.0), Waypoint(2.0, 0.0)])
        pose = Pose2D(0.0, 0.0, 0.0)
        for step in range(20):
            pilot.update(pose, step * 0.05, step)
        snapshot = pilot.snapshot()
        self.assertEqual(snapshot['pilot'], PILOT_V3)
        self.assertEqual(snapshot['state'], pilot.state.value)
        self.assertIn('cross', snapshot)
        self.assertIn('goal', snapshot)


if __name__ == '__main__':
    unittest.main()
