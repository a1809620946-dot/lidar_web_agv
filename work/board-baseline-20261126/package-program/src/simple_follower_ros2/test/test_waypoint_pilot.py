import math
from pathlib import Path
import tempfile
import unittest

from simple_follower_ros2.waypoint_pilot import (
    PilotLimits,
    PilotState,
    Pose2D,
    RouteError,
    Waypoint,
    WaypointPilot,
    load_route,
    resolve_route_file,
    scan_has_obstacle,
    wrap_angle,
)


class WaypointPilotTest(unittest.TestCase):
    def setUp(self):
        self.limits = PilotLimits(
            waypoint_tolerance=0.05,
            align_stable_time=0.2,
            point_hold_time=0.2,
            segment_timeout=5.0,
        )

    def pilot(self, points):
        return WaypointPilot(points, self.limits)

    def test_rotation_precedes_stable_alignment_and_straight_drive(self):
        pilot = self.pilot([Waypoint(1, 0), Waypoint(1, 1)])
        output = pilot.update(Pose2D(0, 0, math.pi / 2), 0.0)
        self.assertEqual(output.state, PilotState.ALIGN)
        self.assertEqual(output.linear, 0.0)
        self.assertLess(output.angular, 0.0)

        aligned = Pose2D(0, 0, 0)
        output = pilot.update(aligned, 0.1)
        self.assertEqual(output.state, PilotState.ALIGN)
        self.assertEqual(output.linear, 0.0)
        output = pilot.update(aligned, 0.2)
        self.assertEqual(output.state, PilotState.ALIGN)
        output = pilot.update(aligned, 0.31)
        self.assertEqual(output.state, PilotState.DRIVE)
        self.assertEqual(output.event, 'segment_aligned')
        self.assertEqual(output.linear, 0.0)

        output = pilot.update(Pose2D(0.2, 0, 0.03), 0.32)
        self.assertEqual(output.state, PilotState.DRIVE)
        self.assertGreater(output.linear, 0.0)
        self.assertEqual(output.angular, 0.0)

    def test_alignment_stability_resets_when_heading_moves(self):
        pilot = self.pilot([Waypoint(1, 0), Waypoint(1, 1)])
        pilot.update(Pose2D(0, 0, 0), 0.0)
        pilot.update(Pose2D(0, 0, 0.4), 0.1)
        pilot.update(Pose2D(0, 0, 0), 0.2)
        output = pilot.update(Pose2D(0, 0, 0), 0.35)
        self.assertEqual(output.state, PilotState.ALIGN)
        output = pilot.update(Pose2D(0, 0, 0), 0.41)
        self.assertEqual(output.state, PilotState.DRIVE)

    def test_intermediate_point_stops_then_rotates_toward_next(self):
        pilot = self.pilot([
            Waypoint(1, 0, yaw=1.4),
            Waypoint(1, 1, yaw=math.pi / 2),
        ])
        pilot.update(Pose2D(0, 0, 0), 0.0)
        pilot.update(Pose2D(0, 0, 0), 0.21)
        output = pilot.update(Pose2D(0.98, 0, 0), 0.3)
        self.assertEqual(output.state, PilotState.HOLD)
        self.assertEqual(output.point_index, 0)
        self.assertEqual(output.event, 'point_reached')
        self.assertEqual(output.linear, 0.0)

        output = pilot.update(Pose2D(0.98, 0, 0), 0.51)
        self.assertEqual(output.state, PilotState.ALIGN)
        self.assertEqual(output.point_index, 1)
        self.assertEqual(output.event, 'next_point')
        self.assertEqual(output.linear, 0.0)
        output = pilot.update(Pose2D(0.98, 0, 0), 0.52)
        self.assertEqual(output.state, PilotState.ALIGN)
        self.assertEqual(output.linear, 0.0)
        self.assertGreater(output.angular, 0.0)

    def test_drive_realigns_instead_of_steering_back_to_line(self):
        pilot = self.pilot([Waypoint(1, 0), Waypoint(1, 1)])
        pilot.update(Pose2D(0, 0, 0), 0.0)
        pilot.update(Pose2D(0, 0, 0), 0.21)
        yaw = math.atan2(-0.15, 0.8)
        output = pilot.update(Pose2D(0.2, 0.15, yaw), 0.3)
        self.assertEqual(output.state, PilotState.ALIGN)
        self.assertEqual(output.event, 'realign')
        self.assertEqual(output.linear, 0.0)

    def test_final_yaw_is_applied_only_after_last_point_hold(self):
        pilot = self.pilot([Waypoint(0, 0), Waypoint(0, 1, math.pi / 2)])
        output = pilot.update(Pose2D(0, 0, 0), 0.0)
        self.assertEqual(output.state, PilotState.HOLD)
        pilot.update(Pose2D(0, 0, 0), 0.21)
        pilot.update(Pose2D(0, 0, math.pi / 2), 0.22)
        output = pilot.update(Pose2D(0, 0, math.pi / 2), 0.43)
        self.assertEqual(output.state, PilotState.DRIVE)
        output = pilot.update(Pose2D(0, 0.98, math.pi / 2), 0.44)
        self.assertEqual(output.state, PilotState.HOLD)
        output = pilot.update(Pose2D(0, 0.98, math.pi / 2), 0.65)
        self.assertEqual(output.state, PilotState.FINAL_ALIGN)
        pilot.update(Pose2D(0, 0.98, math.pi / 2), 0.66)
        output = pilot.update(Pose2D(0, 0.98, math.pi / 2), 0.87)
        self.assertEqual(output.state, PilotState.SUCCEEDED)
        self.assertEqual(output.event, 'route_finished')
        self.assertEqual((output.linear, output.angular), (0.0, 0.0))

    def test_route_without_final_yaw_succeeds_after_hold(self):
        pilot = self.pilot([Waypoint(0, 0), Waypoint(0, 0.2)])
        pilot.update(Pose2D(0, 0, 0), 0.0)
        pilot.update(Pose2D(0, 0, 0), 0.21)
        pilot.update(Pose2D(0, 0, math.pi / 2), 0.22)
        pilot.update(Pose2D(0, 0, math.pi / 2), 0.43)
        pilot.update(Pose2D(0, 0.18, math.pi / 2), 0.44)
        output = pilot.update(Pose2D(0, 0.18, math.pi / 2), 0.65)
        self.assertEqual(output.state, PilotState.SUCCEEDED)

    def test_cancel_timeout_and_invalid_pose_return_zero(self):
        pilot = self.pilot([Waypoint(1, 0), Waypoint(1, 1)])
        output = pilot.cancel()
        self.assertEqual(output.state, PilotState.CANCELED)
        self.assertEqual((output.linear, output.angular), (0.0, 0.0))
        self.assertFalse(pilot.active)

        pilot = self.pilot([Waypoint(1, 0), Waypoint(1, 1)])
        pilot.update(Pose2D(0, 0, 0), 0.0)
        output = pilot.update(Pose2D(0, 0, 0), 5.1)
        self.assertEqual(output.state, PilotState.FAILED)
        self.assertEqual((output.linear, output.angular), (0.0, 0.0))

        pilot = self.pilot([Waypoint(1, 0), Waypoint(1, 1)])
        output = pilot.update(Pose2D(math.nan, 0, 0), 0.0)
        self.assertEqual(output.state, PilotState.FAILED)
        self.assertEqual((output.linear, output.angular), (0.0, 0.0))


class ScanProtectionTest(unittest.TestCase):
    def test_drive_only_checks_forward_sector(self):
        ranges = [0.3, 2.0, 0.3]
        angles = (-math.pi / 2, 0.0, math.pi / 2)
        self.assertTrue(scan_has_obstacle(
            [2.0, 0.3, 2.0], angles[0], math.pi / 2, 0.05, 10.0, True))
        self.assertFalse(scan_has_obstacle(
            ranges, angles[0], math.pi / 2, 0.05, 10.0, True))

    def test_rotation_checks_all_directions_and_invalid_ranges(self):
        self.assertTrue(scan_has_obstacle(
            [0.2, math.nan, math.inf], -1.0, 1.0, 0.05, 10.0, False))
        self.assertFalse(scan_has_obstacle(
            [0.8, math.nan, math.inf], -1.0, 1.0, 0.05, 10.0, False))


class RouteLoadingTest(unittest.TestCase):
    def test_existing_route_format_and_dock_metadata(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'to_a.yaml'
            path.write_text(
                'frame_id: map\n'
                'route: to_a\n'
                'station: a\n'
                'dock: aruco\n'
                'dock_distance: 0.25\n'
                'points:\n'
                '  - {x: 0.5, y: 1.0, yaw: 0.9}\n'
                '  - {x: 1.6, y: 2.4, yaw: 0.86}\n',
                encoding='utf-8',
            )
            route = load_route(str(path))
            self.assertEqual(route.name, 'to_a')
            self.assertEqual(len(route.points), 2)
            self.assertEqual(route.station, 'a')
            self.assertEqual(route.dock, 'aruco')
            self.assertEqual(route.dock_distance, 0.25)

    def test_invalid_routes_are_rejected(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'bad.yaml'
            path.write_text('points: [{x: 0, y: 0}]\n', encoding='utf-8')
            with self.assertRaises(RouteError):
                load_route(str(path))
            with self.assertRaises(RouteError):
                resolve_route_file(directory, '../bad')

    def test_wrap_angle_uses_shortest_rotation(self):
        self.assertAlmostEqual(wrap_angle(3 * math.pi), math.pi)
        self.assertAlmostEqual(wrap_angle(-3 * math.pi), -math.pi)


if __name__ == '__main__':
    unittest.main()
