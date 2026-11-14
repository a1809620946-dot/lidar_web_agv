"""Tests for the S1 timestamp-paired visualization contract."""

import math
import unittest

from simple_follower_ros2.visual_tf import (
    DROP_CLOCK_JUMP,
    DROP_SCAN_STALE,
    DROP_SESSION_CHANGED,
    DROP_TF_MISSING,
    SCHEMA_VERSION,
    VisualPairer,
    map_to_pixel,
    pixel_to_map,
    project_scan,
)

NOW = 100.2


def scan(stamp=100.0, frame_id='laser', seq=7, received_at=NOW, stride=1):
    return {'seq': seq, 'stamp': stamp, 'frame_id': frame_id,
            'received_at': received_at, 'stride': stride,
            'ranges': [1.0, 2.0], 'angle_min': 0.0, 'angle_increment': 0.1,
            'range_min': 0.1, 'range_max': 10.0}


def good_transform(child, stamp):
    return {'x': 1.0, 'y': 2.0, 'yaw': 0.5, 'stamp': stamp}


class PairingTest(unittest.TestCase):
    def _pairer(self, lookup=None, clock=None, calls=None, attempts=3):
        def default_lookup(child, stamp):
            if calls is not None:
                calls.append((child, stamp))
            if lookup is None:
                raise RuntimeError('missing')
            value = lookup(child, stamp)
            if value is None:
                raise RuntimeError('missing')
            return value
        return VisualPairer(default_lookup, clock=clock or (lambda: NOW),
                            retry_delay_s=0.0, attempts=attempts)

    def test_lookup_uses_the_scan_stamp_not_now(self):
        calls = []
        pairer = self._pairer(good_transform, calls=calls)
        payload = pairer.pair(scan(), map_id='m', map_revision=1, session='s')
        self.assertTrue(payload['available'])
        self.assertEqual(payload['schema_version'], SCHEMA_VERSION)
        self.assertEqual([c[1] for c in calls], [100.0, 100.0])
        self.assertEqual(payload['transform']['scan_to_map'],
                         {'x': 1.0, 'y': 2.0, 'yaw': 0.5})
        self.assertAlmostEqual(payload['transform']['age_s'], 0.2, places=6)
        self.assertEqual(payload['pairing'], 'scan_stamp')
        self.assertEqual(payload['tf_status'], 'OK')

    def test_missing_transform_is_a_drop_not_a_fallback(self):
        calls = []
        pairer = self._pairer(None, calls=calls)
        payload = pairer.pair(scan(), map_id='m', map_revision=1, session='s')
        self.assertFalse(payload['available'])
        self.assertEqual(payload['drop_reason'], DROP_TF_MISSING)
        self.assertEqual(payload['tf_status'], 'MISSING')
        self.assertIsNone(payload['transform'])
        self.assertEqual([c[1] for c in calls], [100.0] * 3)

    def test_stale_scan_is_dropped_by_receive_time(self):
        pairer = self._pairer(good_transform)
        payload = pairer.pair(scan(received_at=NOW - 5.0), map_id='m',
                              map_revision=1, session='s')
        self.assertFalse(payload['available'])
        self.assertEqual(payload['drop_reason'], DROP_SCAN_STALE)
        self.assertEqual(payload['tf_status'], 'SCAN_STALE')

    def test_unknown_frame_is_dropped(self):
        pairer = self._pairer(good_transform)
        payload = pairer.pair(scan(frame_id=''), map_id='m', map_revision=1,
                              session='s')
        self.assertFalse(payload['available'])
        self.assertEqual(payload['tf_status'], 'FRAME_UNKNOWN')

    def test_session_or_map_change_clears_the_cache(self):
        pairer = self._pairer(good_transform)
        first = pairer.pair(scan(), map_id='m', map_revision=1, session='s1')
        self.assertTrue(first['available'])
        second = pairer.pair(scan(), map_id='m', map_revision=2, session='s2')
        self.assertFalse(second['available'])
        self.assertEqual(second['drop_reason'], DROP_SESSION_CHANGED)
        self.assertEqual(second['localization_session'], 's2')
        self.assertIsNone(pairer._last_payload)
        third = pairer.pair(scan(), map_id='m', map_revision=2, session='s2')
        self.assertTrue(third['available'])

    def test_body_pose_keeps_its_own_stamp(self):
        def lookup(child, stamp):
            return {'x': 1.0, 'y': 0.0, 'yaw': 0.0, 'stamp': stamp} \
                if child == 'laser' else None

        payload = self._pairer(lookup).pair(
            scan(), map_id='m', map_revision=1, session='s',
            base_pose={'x': 0.5, 'y': 0.5, 'yaw': 0.1, 'stamp': 99.0})
        self.assertTrue(payload['available'])
        self.assertEqual(payload['base']['stamp'], 99.0)
        self.assertAlmostEqual(payload['base']['age_s'], 1.2, places=6)

    def test_missing_body_pose_does_not_block_the_scan(self):
        def lookup(child, stamp):
            return {'x': 1.0, 'y': 0.0, 'yaw': 0.0, 'stamp': stamp} \
                if child == 'laser' else None

        payload = self._pairer(lookup).pair(scan(), map_id='m',
                                            map_revision=1, session='s')
        self.assertTrue(payload['available'])
        self.assertIsNone(payload['base'])


class ProjectionTest(unittest.TestCase):
    def test_projection_rotates_with_the_body(self):
        points = project_scan([1.0], 0.0, 0.0, x=0.0, y=0.0, yaw=math.pi / 2)
        self.assertAlmostEqual(points[0][0], 0.0, places=9)
        self.assertAlmostEqual(points[0][1], 1.0, places=9)

    def test_projection_filters_by_range(self):
        points = project_scan([0.0, 5.0, None, 20.0], 0.0, 0.0, 0.0, 0.0, 0.0,
                              range_min=0.1, range_max=10.0)
        self.assertEqual(len(points), 1)
        self.assertAlmostEqual(points[0][0], 5.0, places=9)

    def test_projection_uses_the_beam_angle(self):
        points = project_scan([5.0], 0.1, 0.1, 0.0, 0.0, 0.0)
        self.assertAlmostEqual(points[0][0], 5.0 * math.cos(0.1), places=9)
        self.assertAlmostEqual(points[0][1], 5.0 * math.sin(0.1), places=9)

    def test_projection_step_skips_beams(self):
        points = project_scan([1.0, 2.0, 3.0, 4.0], 0.0, 0.1, 0.0, 0.0, 0.0,
                              step=2)
        self.assertEqual(len(points), 2)

    def test_map_pixel_round_trip_with_origin_yaw(self):
        args = dict(origin_x=-3.0, origin_y=-2.0, origin_yaw=math.radians(30.0),
                    resolution=0.05)
        column, row = map_to_pixel(1.5, -0.5, **args)
        x, y = pixel_to_map(column, row, **args)
        self.assertAlmostEqual(x, 1.5, places=9)
        self.assertAlmostEqual(y, -0.5, places=9)

    def test_pixel_axes_follow_the_map_frame(self):
        column, row = map_to_pixel(1.0, 0.0, 0.0, 0.0, 0.0, 0.05)
        self.assertAlmostEqual(column, 20.0, places=9)
        self.assertAlmostEqual(row, 0.0, places=9)


class ClockDomainTest(unittest.TestCase):
    """Record 49: a mixed monotonic/ROS subtraction produced negative ages."""

    ROS_NOW = 1_700_000_000.0

    def _pairer(self, ros_clock, clock=None):
        def lookup(child, stamp):
            return {'x': 1.0, 'y': 2.0, 'yaw': 0.0, 'stamp': stamp}
        return VisualPairer(lookup, clock=clock or (lambda: 100.2),
                            ros_clock=ros_clock, retry_delay_s=0.0)

    def test_transform_age_uses_the_ros_clock_not_monotonic(self):
        stamp = self.ROS_NOW - 0.25
        pairer = self._pairer(lambda: self.ROS_NOW)
        payload = pairer.pair(
            {'seq': 1, 'stamp': stamp, 'frame_id': 'laser',
             'received_at': 100.2},
            map_id='m', map_revision=1, session='s')
        self.assertTrue(payload['available'])
        self.assertEqual(payload['transform']['age_domain'], 'ros')
        self.assertAlmostEqual(payload['transform']['age_s'], 0.25, places=6)
        self.assertEqual(payload['scan']['age_domain'], 'monotonic')
        self.assertAlmostEqual(payload['scan']['age_s'], 0.0, places=6)
        self.assertEqual(payload['clock']['age_domain'], 'ros')
        # The old code subtracted a monotonic clock from a ROS stamp here.
        self.assertGreater(payload['transform']['age_s'], 0.0)

    def test_ros_clock_jump_clears_the_session_instead_of_clamping(self):
        now = {'ros': self.ROS_NOW}
        pairer = self._pairer(lambda: now['ros'])
        scan = {'seq': 1, 'stamp': now['ros'], 'frame_id': 'laser',
                'received_at': 100.2}
        first = pairer.pair(scan, map_id='m', map_revision=1, session='s1')
        self.assertTrue(first['available'])
        # A 60 s time-sync step while the monotonic clock barely moved.
        now['ros'] += 60.0
        second = pairer.pair(scan, map_id='m', map_revision=1, session='s1')
        self.assertFalse(second['available'])
        self.assertEqual(second['drop_reason'], DROP_CLOCK_JUMP)
        self.assertEqual(second['tf_status'], 'CLOCK_JUMP')

    def test_body_age_also_uses_the_ros_clock(self):
        pairer = self._pairer(lambda: self.ROS_NOW)
        payload = pairer.pair(
            {'seq': 1, 'stamp': self.ROS_NOW, 'frame_id': 'laser',
             'received_at': 100.2},
            map_id='m', map_revision=1, session='s',
            base_pose={'x': 0.0, 'y': 0.0, 'yaw': 0.0,
                       'stamp': self.ROS_NOW - 0.5})
        self.assertTrue(payload['available'])
        self.assertEqual(payload['base']['age_domain'], 'ros')
        self.assertAlmostEqual(payload['base']['age_s'], 0.5, places=6)

    def test_a_missing_ros_clock_falls_back_but_says_so(self):
        pairer = self._pairer(lambda: float('nan'))
        payload = pairer.pair(
            {'seq': 1, 'stamp': 100.0, 'frame_id': 'laser',
             'received_at': 100.2},
            map_id='m', map_revision=1, session='s')
        self.assertEqual(payload['clock']['age_domain'], 'monotonic')
        self.assertEqual(payload['transform']['age_domain'], 'monotonic')


if __name__ == '__main__':
    unittest.main()
