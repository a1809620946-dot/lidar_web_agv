"""Plan 72 P2: pure tests for the dock-mission orchestration and return law."""

import math
import unittest

from simple_follower_ros2 import dock_mission as dm


def make_profile(**overrides):
    profile = {
        'id': 'dock-c', 'revision': 1, 'source_revision': 16,
        'source_hash': '4e92760e26f62e5d',
        'params': {
            'marker_id': 582, 'marker_size': 0.10, 'target_distance': 0.23,
            'target_gap': 0.0,
        },
        'target_z': 0.23,
        'calibration': {},
    }
    profile.update(overrides)
    return profile


def make_snapshot(**overrides):
    kwargs = {
        'node_id': 'c', 'node_x': 1.2, 'node_y': 0.0,
        'map_id': 'site_1', 'map_revision': 1, 'graph_revision': 3,
        'profile': make_profile(), 'handover_yaw': 0.0,
        'wait_timeout_s': 10.0,
        'return_policy': {
            'mode': 'reverse_only', 'max_distance_m': 2.0,
            'speed_m_s': 0.03, 'tolerance_m': 0.05, 'timeout_s': 120.0,
            'max_lateral_error_m': 0.10,
        },
    }
    kwargs.update(overrides)
    return dm.build_dock_snapshot(**kwargs)


class SnapshotTest(unittest.TestCase):
    def test_hash_ignores_volatile_fields_but_not_execution_data(self):
        first = make_snapshot()
        second = dict(first)
        second['created_at'] = 12345.0
        second['implementation_id'] = 'impl-something'
        self.assertEqual(dm.dock_snapshot_hash(first),
                         dm.dock_snapshot_hash(second))
        changed = dict(first)
        changed['return'] = dict(first['return'], speed_m_s=0.04)
        self.assertNotEqual(dm.dock_snapshot_hash(first),
                            dm.dock_snapshot_hash(changed))

    def test_untaught_handover_is_refused(self):
        with self.assertRaises(dm.DockMissionError):
            make_snapshot(handover_yaw=None)

    def test_non_reverse_return_mode_is_refused(self):
        policy = dict(make_snapshot()['return'], mode='forward')
        with self.assertRaises(dm.DockMissionError):
            make_snapshot(return_policy=policy)

    def test_missing_marker_parameters_are_refused(self):
        profile = make_profile()
        profile['params'] = {'marker_id': 582, 'target_distance': 0.23}
        with self.assertRaises(dm.DockMissionError):
            make_snapshot(profile=profile)

    def test_snapshot_for_another_dock_is_refused(self):
        with self.assertRaises(dm.DockMissionError):
            dm.validate_dock_snapshot(make_snapshot(), node_id='n3')


class ReversePathTest(unittest.TestCase):
    def test_straight_approach_is_detected(self):
        path = dm.ReversePath([(0.0, 0.0), (0.2, 0.0), (0.4, 0.0)])
        self.assertTrue(path.straight)
        self.assertAlmostEqual(path.length, 0.4, places=6)
        self.assertAlmostEqual(path.straight_deviation_m, 0.0, places=6)

    def test_curved_approach_uses_path_following(self):
        path = dm.ReversePath([(0.0, 0.0), (0.2, 0.06), (0.4, 0.06)])
        self.assertFalse(path.straight)
        self.assertGreater(path.straight_deviation_m, 0.02)

    def test_projection_reports_distance_and_signed_lateral(self):
        path = dm.ReversePath([(0.0, 0.0), (0.4, 0.0)])
        s, lateral = path.nearest((0.2, 0.03))
        self.assertAlmostEqual(s, 0.2, places=6)
        self.assertAlmostEqual(lateral, 0.03, places=6)
        s, lateral = path.nearest((0.2, -0.03))
        self.assertAlmostEqual(lateral, -0.03, places=6)

    def test_point_at_interpolates_the_chord(self):
        path = dm.ReversePath([(0.0, 0.0), (0.4, 0.0)])
        x, y = path.point_at(0.1)
        self.assertAlmostEqual(x, 0.1, places=6)
        self.assertAlmostEqual(y, 0.0, places=6)


def make_mission(**snapshot):
    return dm.DockMission(make_snapshot(**snapshot), mission_id='m1')


def start_docking_mission(inbound=((0.0, 0.0), (0.2, 0.0), (0.4, 0.0)),
                          aligned_yaw=0.0, handover_yaw=0.0):
    """A mission past the handover: aligned, refrozen, docked on the path."""

    mission = make_mission(handover_yaw=handover_yaw)
    mission.begin_align((1.2, 0.0, 0.0), (10.0, 5.0, 0.0), 0.0)
    # Plan 72 F3: the return reference is frozen *after* the gate rotation is
    # proven stopped, not from the pre-rotation arrival pose.
    mission.refreeze_handover((1.2, 0.0, 0.0), (10.0, 5.0, aligned_yaw), 1.0)
    mission.begin_wait(1.0)
    mission.begin_docking('dock-run-1', 2.0)
    for x, y in inbound:
        mission.note_inbound((10.0 + x, 5.0 + y, aligned_yaw))
    return mission


class DockMissionTest(unittest.TestCase):
    def make_mission(self, **snapshot):
        return make_mission(**snapshot)

    def start_docking(self, mission, inbound=((0.0, 0.0), (0.2, 0.0),
                                              (0.4, 0.0)),
                      aligned_yaw=0.0):
        mission.begin_align((1.2, 0.0, 0.0), (10.0, 5.0, 0.0), 0.0)
        # Plan 72 F3: the return reference is frozen *after* the gate rotation is
        # proven stopped, not from the pre-rotation arrival pose.
        mission.refreeze_handover((1.2, 0.0, 0.0), (10.0, 5.0, aligned_yaw), 1.0)
        mission.begin_wait(1.0)
        mission.begin_docking('dock-run-1', 2.0)
        for x, y in inbound:
            mission.note_inbound((10.0 + x, 5.0 + y, aligned_yaw))
        return mission

    def test_entry_conditions_name_every_missing_fact(self):
        mission = self.make_mission()
        ok, missing = mission.entry_conditions(
            goal_is_dock=False, stopped=False, mission_kind='NAV_ONLY',
            marker_ok=False)
        self.assertFalse(ok)
        self.assertEqual(set(missing), {
            'goal_not_dock', 'dock_not_stopped', 'mission_kind',
            'marker_not_ready'})
        ok, missing = mission.entry_conditions(
            goal_is_dock=True, stopped=True, mission_kind='NAV_DOCK',
            marker_ok=True)
        self.assertTrue(ok)
        self.assertEqual(missing, [])

    def test_align_turns_toward_the_taught_heading(self):
        mission = self.make_mission(handover_yaw=0.4)
        mission.begin_align((1.2, 0.0, 0.0), (0.0, 0.0, 0.0), 0.0)
        w, done, code = mission.align_step(0.1, 0.0)
        self.assertGreater(w, 0)
        self.assertFalse(done)
        self.assertEqual(code, '')
        w, done, _ = mission.align_step(0.2, 0.4)
        self.assertEqual((w, done), (0.0, True))

    def test_align_timeout_is_reported(self):
        mission = self.make_mission(handover_yaw=1.0)
        mission.begin_align((1.2, 0.0, 0.0), (0.0, 0.0, 0.0), 0.0)
        # 1.0 rad to turn: bound = 15 s + 1.0 / 0.05 rad/s = 35 s.
        w, done, code = mission.align_step(16.0, 0.0)
        self.assertGreater(w, 0.0)
        self.assertEqual(code, '')
        w, done, code = mission.align_step(35.1, 0.0)
        self.assertEqual((w, done, code), (0.0, False, 'DOCK_ALIGN_TIMEOUT'))

    def test_align_bound_scales_with_the_turn_angle(self):
        small = self.make_mission(handover_yaw=0.0)
        small.begin_align((1.2, 0.0, 0.0), (0.0, 0.0, 0.0), 0.0)
        self.assertAlmostEqual(small._align_deadline, 15.0)
        quarter = self.make_mission(handover_yaw=-math.pi / 2)
        quarter.begin_align((1.2, 0.0, math.pi), (0.0, 0.0, 0.0), 0.0)
        self.assertAlmostEqual(quarter._align_deadline,
                               15.0 + (math.pi / 2) / 0.05)

    def test_blocked_align_wait_keeps_zero_and_still_expires(self):
        """Plan 81 P2: the scan gate must not suspend the alignment bound."""

        mission = self.make_mission(handover_yaw=1.0)
        mission.begin_align((1.2, 0.0, 0.0), (0.0, 0.0, 0.0), 0.0)
        first = mission.align_wait(1.0, '周身障碍物影响原地旋转')
        self.assertEqual(first['code'], '')
        self.assertTrue(first['blocked'])
        self.assertEqual(first['w'], 0.0)
        self.assertEqual(mission.phase, 'DOCK_GATE_ALIGN')
        # A real step clears the wait: the rotation space is back.
        w, _done, code = mission.align_step(1.1, 0.0)
        self.assertGreater(w, 0.0)
        self.assertEqual(code, '')
        self.assertIsNone(mission._align_blocked_since)
        # Blocked until the bound: the existing timeout code, no endless wait.
        expired = mission.align_wait(mission._align_deadline + 0.1,
                                     '周身障碍物影响原地旋转')
        self.assertEqual(expired['code'], 'DOCK_ALIGN_TIMEOUT')
        self.assertEqual(mission.phase, 'FAILED')
        self.assertIn('净空', expired['message'])

    def test_blocked_align_wait_needs_the_align_phase(self):
        mission = self.make_mission(handover_yaw=1.0)
        result = mission.align_wait(1.0, '周身障碍物影响原地旋转')
        self.assertEqual(result['code'], 'DOCK_INTERNAL_ERROR')
        self.assertEqual(mission.phase, 'FAILED')

    def test_return_distance_comes_from_the_recorded_path(self):
        mission = self.start_docking(mission=self.make_mission())
        ok, code, _ = mission.begin_return(
            2.0, (1.57, 0.0, 0.0), (10.4, 5.0, 0.0))
        self.assertTrue(ok, code)
        self.assertAlmostEqual(mission.return_path.length, 0.4, places=3)
        # The camera target z=0.23 m is not the return distance.
        self.assertNotAlmostEqual(mission.return_path.length, 0.23, places=2)

    def test_return_commands_are_reverse_only_and_stop_before_rotation(self):
        mission = self.start_docking(mission=self.make_mission())
        mission.begin_return(2.0, (1.57, 0.0, 0.0), (10.4, 5.0, 0.0))
        # Walk the odom pose from the dock back to the handover.
        done = False
        for index in range(1, 9):
            s = 0.4 - index * 0.05
            result = mission.return_step(
                2.0 + index * 0.1, (1.2 + s, 0.0, 0.0), (10.0 + s, 5.0, 0.0))
            self.assertEqual(result['code'], '')
            self.assertLessEqual(result['v'], 0.0)
            if result['v'] == 0.0:
                self.assertEqual(result['w'], 0.0)
            done = result['done']
            if done:
                break
        self.assertTrue(done)
        self.assertEqual(mission.phase, 'RETURN_STOP_CONFIRM')

    def line_return_mission(self, length):
        profile = make_profile(
            params=dict(dm.DOCKING_DEFAULTS, v2_return_speed=0.20))
        mission = self.start_docking(
            self.make_mission(profile=profile, forward_strategy=dm.LINE_STRATEGY),
            inbound=((0.0, 0.0), (length / 2, 0.0), (length, 0.0)))
        ok, code, _ = mission.begin_return(
            2.0, (1.2 + length, 0.0, 0.0), (10.0 + length, 5.0, 0.0))
        self.assertTrue(ok, code)
        return mission

    def test_short_line_return_limits_launch_speed_before_the_near_zone(self):
        # Actual n3 chord length is 0.3338 m, just outside the 0.30 m near zone.
        distance = 0.3338
        mission = self.line_return_mission(distance)
        first = mission.return_step(
            2.0, (1.2 + distance, 0.0, 0.0), (10.0 + distance, 5.0, 0.0),
            measured_vx=0.0)
        commanded = -first['v']
        self.assertGreater(commanded, dm.LINE_RETURN_NEAR_SPEED_M_S)
        self.assertLess(commanded, 0.10)
        extra_braking = (dm.brake_bound(commanded, dm.LINE_BRAKE)
                         - dm.brake_bound(dm.LINE_RETURN_NEAR_SPEED_M_S, dm.LINE_BRAKE))
        self.assertLessEqual(extra_braking, distance - 0.30 + 1e-9)

    def test_long_line_return_can_still_cruise(self):
        # n2 has a longer return that admits the configured cruising speed.
        mission = self.line_return_mission(0.601)
        result = mission.return_step(
            2.0, (1.801, 0.0, 0.0), (10.601, 5.0, 0.0), measured_vx=0.0)
        self.assertAlmostEqual(result['v'], -0.20)
        self.assertFalse(result['done'])

    def test_line_return_braking_at_a_distance_does_not_finish_the_mission(self):
        mission = self.line_return_mission(0.3338)
        result = mission.return_step(
            2.1, (1.495, 0.0, 0.0), (10.295, 5.0, 0.0), measured_vx=-0.23)
        self.assertEqual((result['v'], result['w']), (0.0, 0.0))
        self.assertFalse(result['done'])
        self.assertEqual(mission.phase, 'RETURN_REVERSE')

        # A safer envelope alone does not release a brake while still fast.
        braking = mission.return_step(
            2.2, (1.45, 0.0, 0.0), (10.25, 5.0, 0.0), measured_vx=-0.10)
        self.assertEqual(braking['v'], 0.0)
        self.assertFalse(braking['done'])

        near = mission.return_step(
            2.5, (1.444, 0.0, 0.0), (10.244, 5.0, 0.0), measured_vx=-0.01)
        self.assertAlmostEqual(near['v'], -0.03)
        self.assertFalse(near['done'])

        for remaining in (0.16, 0.08, 0.024):
            result = mission.return_step(
                3.0, (1.2 + remaining, 0.0, 0.0), (10.0 + remaining, 5.0, 0.0),
                measured_vx=-0.03)
        self.assertTrue(result['done'])
        self.assertEqual(mission.phase, 'RETURN_STOP_CONFIRM')
        stopped = mission.verify_return_pose((1.224, 0.0, 0.0), (10.024, 5.0, 0.0))
        self.assertTrue(stopped[0], stopped[2])

    def test_corridor_deviation_stops_the_return(self):
        mission = self.start_docking(mission=self.make_mission())
        mission.begin_return(2.0, (1.57, 0.0, 0.0), (10.4, 5.0, 0.0))
        result = mission.return_step(2.1, (1.4, 0.2, 0.0), (10.2, 5.2, 0.0))
        self.assertEqual(result['code'], 'RETURN_CORRIDOR_DEVIATION')
        self.assertIn('RETURN_CORRIDOR_DEVIATION', dm.FAILURE_CODES)

    def test_odom_jump_stops_the_return(self):
        mission = self.start_docking(mission=self.make_mission())
        mission.begin_return(2.0, (1.57, 0.0, 0.0), (10.4, 5.0, 0.0))
        mission.return_step(2.1, (1.4, 0.0, 0.0), (10.3, 5.0, 0.0))
        result = mission.return_step(2.2, (1.4, 0.0, 0.0), (10.3, 5.6, 0.0))
        self.assertEqual(result['code'], 'RETURN_ODOM_JUMP')

    def test_rear_obstacle_blocks_the_return(self):
        mission = self.start_docking(mission=self.make_mission())
        mission.begin_return(2.0, (1.57, 0.0, 0.0), (10.4, 5.0, 0.0))
        result = mission.return_step(
            2.1, (1.4, 0.0, 0.0), (10.3, 5.0, 0.0), rear_clear=False,
            rear_reason='后方 0.15 m 有障碍')
        self.assertEqual(result['code'], 'RETURN_BLOCKED')
        self.assertIn('0.15', result['message'])

    def test_timeout_stops_the_return(self):
        mission = self.start_docking(
            mission=self.make_mission(
                return_policy={
                    'mode': 'reverse_only', 'max_distance_m': 2.0,
                    'speed_m_s': 0.03, 'tolerance_m': 0.05,
                    'timeout_s': 5.0, 'max_lateral_error_m': 0.10}))
        mission.begin_return(2.0, (1.57, 0.0, 0.0), (10.4, 5.0, 0.0))
        result = mission.return_step(7.1, (1.4, 0.0, 0.0), (10.3, 5.0, 0.0))
        self.assertEqual(result['code'], 'RETURN_TIMEOUT')

    def test_path_longer_than_the_limit_is_refused_before_motion(self):
        mission = self.start_docking(
            mission=self.make_mission(
                return_policy={
                    'mode': 'reverse_only', 'max_distance_m': 0.2,
                    'speed_m_s': 0.03, 'tolerance_m': 0.05,
                    'timeout_s': 120.0, 'max_lateral_error_m': 0.10}))
        ok, code, message = mission.begin_return(
            2.0, (1.57, 0.0, 0.0), (10.4, 5.0, 0.0))
        self.assertFalse(ok)
        self.assertEqual(code, 'RETURN_DISTANCE_LIMIT')
        self.assertIn('0.400', message)
        self.assertEqual(mission.return_starts, 0)

    def test_invalid_pose_stops_the_return(self):
        mission = self.start_docking(mission=self.make_mission())
        mission.begin_return(2.0, (1.57, 0.0, 0.0), (10.4, 5.0, 0.0))
        result = mission.return_step(2.1, None, (10.3, 5.0, 0.0))
        self.assertEqual(result['code'], 'RETURN_POSE_INVALID')
        result = mission.return_step(2.2, (1.4, 0.0, 0.0), None,
                                     odom_fresh=False)
        self.assertEqual(result['code'], 'RETURN_POSE_INVALID')


class RearScanTest(unittest.TestCase):
    def scan(self, rear_distance=6.0, front_distance=6.0, points=360):
        ranges = []
        for index in range(points):
            angle = -math.pi + index * (2 * math.pi / points)
            if abs(dm.wrap_angle(angle - math.pi)) <= math.radians(60):
                ranges.append(rear_distance)
            elif abs(dm.wrap_angle(angle)) <= math.radians(40):
                ranges.append(front_distance)
            else:
                ranges.append(6.0)
        return ranges

    def test_rear_obstacle_is_detected(self):
        blocked, nearest = dm.rear_scan_blocked(
            self.scan(rear_distance=0.15), -math.pi,
            2 * math.pi / 360, 0.05, 8.0)
        self.assertTrue(blocked)
        self.assertAlmostEqual(nearest, 0.15, places=6)

    def test_front_obstacle_does_not_block_a_reverse(self):
        blocked, _ = dm.rear_scan_blocked(
            self.scan(front_distance=0.10), -math.pi,
            2 * math.pi / 360, 0.05, 8.0)
        self.assertFalse(blocked)


class ReverseProjectionTest(unittest.TestCase):
    """Plan 72 F5: progress ``s`` must come from the projected segment."""

    def test_documented_endpoint_progress_is_not_double_counted(self):
        path = dm.ReversePath([(0.0, 0.0), (0.2, 0.0), (0.4, 0.0)])
        self.assertAlmostEqual(path.length, 0.4, places=6)
        for x, expected in ((0.15, 0.15), (0.2, 0.2), (0.40, 0.40)):
            s, lateral = path.nearest((x, 0.0))
            self.assertAlmostEqual(s, expected, places=6,
                                   msg=f'x={x}')
            self.assertAlmostEqual(lateral, 0.0, places=6)
        # Outside the ends the projection clamps to the path, never past it.
        s, _ = path.nearest((-0.2, 0.0))
        self.assertAlmostEqual(s, 0.0, places=6)
        s, _ = path.nearest((0.9, 0.0))
        self.assertAlmostEqual(s, 0.4, places=6)

    def test_polyline_progress_uses_the_measured_segment(self):
        path = dm.ReversePath([(0.0, 0.0), (0.4, 0.0), (0.4, 0.4)])
        self.assertAlmostEqual(path.length, 0.8, places=6)
        s, lateral = path.nearest((0.4, 0.2))
        self.assertAlmostEqual(s, 0.6, places=6)
        self.assertAlmostEqual(lateral, 0.0, places=6)
        s, lateral = path.nearest((0.38, 0.2))
        self.assertAlmostEqual(s, 0.6, places=6)
        self.assertAlmostEqual(lateral, 0.02, places=6)
        s, lateral = path.nearest((0.2, 0.02))
        self.assertAlmostEqual(s, 0.2, places=6)
        self.assertAlmostEqual(lateral, 0.02, places=6)

    def test_corner_projection_does_not_fall_back_to_a_vertex(self):
        path = dm.ReversePath([(0.0, 0.0), (0.4, 0.0), (0.4, 0.4)])
        # Nearest point of this pose is the corner itself; either adjoining
        # segment may report it, but ``s`` must be exactly the corner's arc
        # length (0.4), not "0.4 + something".
        s, _ = path.nearest((0.42, -0.02))
        self.assertAlmostEqual(s, 0.4, places=6)

    def test_degenerate_path_reports_the_start(self):
        path = dm.ReversePath([(1.0, 1.0), (1.0, 1.0)])
        self.assertAlmostEqual(path.length, 0.0, places=9)
        self.assertEqual(path.nearest((1.5, 1.0)), (0.0, 0.0))


class RearCoverageTest(unittest.TestCase):
    """Plan 72 F2: "no observation" must never be reported as "clear"."""

    POINTS = 540
    INCREMENT = 2 * math.pi / 540

    def status(self, ranges, angle_min=-math.pi, increment=INCREMENT):
        return dm.rear_scan_status(ranges, angle_min, increment, 0.15, 50.0)

    def test_front_only_field_of_view_never_proves_a_reverse(self):
        status = self.status([3.0] * 180, angle_min=-math.pi / 2,
                             increment=math.pi / 180)
        self.assertFalse(status['ok'])
        self.assertFalse(status['blocked'])
        self.assertEqual(status['code'], 'RETURN_OBSERVATION_INVALID')
        self.assertIn('覆盖', status['reason'])
        self.assertEqual(status['samples'], 0)

    def test_all_nan_sector_is_not_clear(self):
        status = self.status([float('nan')] * self.POINTS)
        self.assertFalse(status['ok'])
        self.assertEqual(status['code'], 'RETURN_OBSERVATION_INVALID')
        self.assertEqual(status['usable'], 0)

    def test_zero_samples_are_not_clearance(self):
        status = self.status([0.0] * self.POINTS)
        self.assertFalse(status['ok'])
        self.assertEqual(status['usable'], 0)

    def test_no_return_rays_are_clearance_data(self):
        # ``+inf`` / above ``range_max`` means "no return within range", which is
        # what a real 2D lidar reports for a large part of a full turn.
        for value in (float('inf'), 60.0):
            status = self.status([value] * self.POINTS)
            self.assertTrue(status['ok'], status['reason'])
            self.assertFalse(status['blocked'])
            self.assertIsNone(status['nearest'])

    def test_real_density_of_missing_returns_still_passes(self):
        # The board's scan carries roughly half non-finite samples; that must not
        # be confused with "no observation at all".
        ranges = [float('inf')] * self.POINTS
        for index in range(0, self.POINTS, 2):
            angle = -math.pi + index * self.INCREMENT
            if abs(dm.wrap_angle(angle - math.pi)) <= math.radians(60):
                ranges[index] = float('nan')
        status = self.status(ranges)
        self.assertTrue(status['ok'], status['reason'])
        self.assertFalse(status['blocked'])

    def test_obstacle_inside_the_sector_is_blocked(self):
        ranges = [6.0] * self.POINTS
        for index in range(self.POINTS):
            angle = -math.pi + index * self.INCREMENT
            if abs(dm.wrap_angle(angle - math.pi)) <= math.radians(10):
                ranges[index] = 0.2
        status = self.status(ranges)
        self.assertTrue(status['ok'])
        self.assertTrue(status['blocked'])
        self.assertEqual(status['code'], 'RETURN_BLOCKED')
        self.assertAlmostEqual(status['nearest'], 0.2, places=6)

    def test_wrapper_refuses_instead_of_reporting_clear(self):
        blocked, nearest = dm.rear_scan_blocked(
            [3.0] * 180, -math.pi / 2, math.pi / 180, 0.15, 50.0)
        self.assertTrue(blocked)
        self.assertIsNone(nearest)

    def test_rear_edge_slivers_do_not_prove_the_sector(self):
        """Plan-76 recheck R1: a 270 deg FOV only clips the sector edges."""

        ranges = [6.0] * 540
        status = self.status(ranges, angle_min=-math.pi * 3.0 / 4.0,
                             increment=math.radians(0.5))
        # The old ratio rule passed this: every beam the sector contains is
        # usable, even though the straight-back centre has no beams at all.
        self.assertGreaterEqual(status['usable_ratio'], 0.25)
        self.assertFalse(status['ok'])
        self.assertFalse(status['covered'])
        self.assertEqual(status['code'], 'RETURN_OBSERVATION_INVALID')
        self.assertGreater(status['coverage_gap_deg'], 60.0)
        self.assertIn('覆盖', status['reason'])

    def test_central_blind_arc_is_rejected_despite_a_healthy_ratio(self):
        """Plan-76 recheck R1: 360 deg declared, +/-40 deg of NaN in the centre.

        The recheck measured 42/121 usable (34.71%), above the 25% floor, so the
        old rule admitted a reverse through a completely unobserved corridor.
        """

        ranges = []
        for index in range(360):
            angle = -math.pi + index * math.radians(1.0)
            offset = math.degrees(math.atan2(math.sin(angle - math.pi),
                                             math.cos(angle - math.pi)))
            ranges.append(float('nan') if abs(offset) <= 40.0 else 6.0)
        status = self.status(ranges, increment=math.radians(1.0))
        self.assertGreater(status['usable_ratio'], 0.25)
        self.assertTrue(status['covered'])
        self.assertFalse(status['ok'])
        self.assertEqual(status['code'], 'RETURN_OBSERVATION_INVALID')
        self.assertAlmostEqual(status['key_blind_gap_deg'], 60.0, delta=1.0)
        self.assertIn('关键', status['reason'])

    def test_isolated_dropouts_are_not_a_blind_arc(self):
        ranges = [6.0] * self.POINTS
        for index in (0, 1, 2, 539):
            ranges[index] = float('nan')
        status = self.status(ranges)
        self.assertTrue(status['ok'], status['reason'])
        self.assertLess(status['key_blind_gap_deg'], 5.0)
        self.assertLess(status['blind_gap_deg'], 15.0)

    def test_outer_blind_arc_is_bounded(self):
        ranges = []
        for index in range(self.POINTS):
            angle = -math.pi + index * self.INCREMENT
            offset = math.degrees(math.atan2(math.sin(angle - math.pi),
                                             math.cos(angle - math.pi)))
            ranges.append(float('nan') if 35.0 <= abs(offset) <= 55.0 else 6.0)
        status = self.status(ranges)
        self.assertFalse(status['ok'])
        self.assertIn('缺测', status['reason'])
        self.assertGreater(status['blind_gap_deg'], 15.0)
        self.assertEqual(status['key_blind_gap_deg'], 0.0)

    def test_truncated_scan_is_not_coverage(self):
        status = self.status([6.0] * 200)
        self.assertFalse(status['ok'])
        self.assertFalse(status['covered'])
        self.assertIn('覆盖', status['reason'])

    def test_clockwise_scan_uses_the_same_coverage(self):
        # ``angle_increment`` may be negative (clockwise sensor); gaps are
        # measured in absolute angular steps, not by the sign of the step.
        status = self.status(
            [6.0] * 540, angle_min=math.pi, increment=-2 * math.pi / 540)
        self.assertTrue(status['ok'], status['reason'])
        self.assertTrue(status['covered'])


class HandoverRefreezeTest(unittest.TestCase):
    """Plan 72 F3: the return reference is the *post-alignment* pose."""

    def test_return_is_refused_until_the_alignment_is_frozen(self):
        mission = make_mission()
        mission.begin_align((1.2, 0.0, 0.0), (10.0, 5.0, 0.0), 0.0)
        mission.begin_wait(0.5)
        mission.begin_docking('dock-run-1', 1.0)
        mission.note_inbound((10.4, 5.0, 0.0))
        ok, code, message = mission.begin_return(
            2.0, (1.57, 0.0, 0.0), (10.4, 5.0, 0.0))
        self.assertFalse(ok)
        self.assertEqual(code, 'RETURN_POSE_INVALID')
        self.assertIn('未重新冻结', message)
        self.assertEqual(mission.return_starts, 0)

    def test_refreeze_replaces_pose_heading_and_trajectory_start(self):
        mission = make_mission(handover_yaw=math.pi / 2)
        mission.begin_align((1.2, 0.0, 0.0), (10.0, 5.0, 0.0), 0.0)
        ok, code, _ = mission.refreeze_handover(
            (1.2, 0.0, math.pi / 2), (10.0, 5.0, math.pi / 2), 5.0)
        self.assertTrue(ok, code)
        self.assertEqual(mission.handover_source, 'aligned')
        self.assertAlmostEqual(mission.handover_map[2], math.pi / 2, places=9)
        self.assertAlmostEqual(mission.handover_odom[2], math.pi / 2, places=9)
        self.assertEqual(mission.inbound, [(10.0, 5.0)])
        self.assertEqual(mission.snapshot()['handover']['source'], 'aligned')

    def test_refreeze_far_from_the_taught_dock_is_refused(self):
        mission = make_mission()
        mission.begin_align((1.2, 0.0, 0.0), (10.0, 5.0, 0.0), 0.0)
        ok, code, _ = mission.refreeze_handover(
            (1.8, 0.0, 0.0), (10.6, 5.0, 0.0), 1.0)
        self.assertFalse(ok)
        self.assertEqual(code, 'RETURN_POSE_INVALID')
        self.assertEqual(mission.handover_source, 'pre_align')

    def test_turning_in_place_does_not_bend_the_reverse_path(self):
        # Documented reproduction: taught 90°, straight inbound along +Y.  The
        # first reverse command must not carry a heading correction.
        mission = make_mission(handover_yaw=math.pi / 2)
        mission.begin_align((1.2, 0.0, 0.0), (10.0, 5.0, 0.0), 0.0)
        mission.refreeze_handover((1.2, 0.0, math.pi / 2),
                                  (10.0, 5.0, math.pi / 2), 1.0)
        mission.begin_wait(1.0)
        mission.begin_docking('dock-run-1', 2.0)
        for y in (0.0, 0.2, 0.4):
            mission.note_inbound((10.0, 5.0 + y, math.pi / 2))
        ok, code, _ = mission.begin_return(
            3.0, (1.2, 0.4, math.pi / 2), (10.0, 5.4, math.pi / 2))
        self.assertTrue(ok, code)
        self.assertEqual(mission.return_mode, 'straight')
        result = mission.return_step(
            3.1, (1.2, 0.35, math.pi / 2), (10.0, 5.35, math.pi / 2))
        self.assertEqual(result['code'], '')
        self.assertAlmostEqual(result['w'], 0.0, places=6)
        self.assertLess(result['v'], 0.0)


class ReturnPoseVerificationTest(unittest.TestCase):
    """Plan 72 F4: a confirmed stop must be re-checked before success."""

    def test_at_handover_is_accepted(self):
        mission = start_docking_mission()
        mission.begin_return(2.0, (1.57, 0.0, 0.0), (10.4, 5.0, 0.0))
        ok, code, message = mission.verify_return_pose(
            (1.2, 0.0, 0.0), (10.0, 5.0, 0.0))
        self.assertTrue(ok, (code, message))

    def test_displacement_after_the_driving_check_is_rejected(self):
        mission = start_docking_mission()
        mission.begin_return(2.0, (1.57, 0.0, 0.0), (10.4, 5.0, 0.0))
        ok, code, message = mission.verify_return_pose(
            (1.2, 0.40, 0.0), (10.0, 5.40, 0.0))
        self.assertFalse(ok)
        self.assertEqual(code, 'RETURN_POSE_INVALID')
        self.assertIn('0.400', message)
        self.assertEqual(mission.failure['code'], 'RETURN_POSE_INVALID')

    def test_heading_drift_at_rest_is_rejected(self):
        mission = start_docking_mission()
        mission.begin_return(2.0, (1.57, 0.0, 0.0), (10.4, 5.0, 0.0))
        ok, code, message = mission.verify_return_pose(
            (1.2, 0.0, math.radians(20.0)),
            (10.0, 5.0, math.radians(20.0)))
        self.assertFalse(ok)
        self.assertEqual(code, 'RETURN_POSE_INVALID')
        self.assertIn('朝向', message)

    def test_missing_pose_is_rejected(self):
        mission = start_docking_mission()
        mission.begin_return(2.0, (1.57, 0.0, 0.0), (10.4, 5.0, 0.0))
        ok, code, _ = mission.verify_return_pose(None, (10.0, 5.0, 0.0))
        self.assertFalse(ok)
        self.assertEqual(code, 'RETURN_POSE_INVALID')

    def test_driving_arrival_check_uses_the_same_envelope(self):
        mission = start_docking_mission()
        mission.begin_return(2.0, (1.57, 0.0, 0.0), (10.4, 5.0, 0.0))
        # odom says "home" while the map pose is 0.13 m into the workbench: the
        # map frame decides, and both checks share the 0.10 m envelope.
        result = mission.return_step(
            2.1, (1.33, 0.0, 0.0), (10.01, 5.0, 0.0))
        self.assertEqual(result['code'], 'RETURN_POSE_INVALID')
        self.assertIn('0.100', result['message'])


if __name__ == '__main__':
    unittest.main()
