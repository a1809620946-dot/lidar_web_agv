"""Contract tests for the browser-only visual stream buffers."""

import math
from types import SimpleNamespace
import unittest

from simple_follower_ros2.web_backend.streams import (
    MAX_SCAN_POINTS,
    PoseBuffer,
    ScanBuffer,
)


class _Clock:
    """Deterministic monotonic clock for staleness tests."""

    def __init__(self):
        self.now = 100.0

    def __call__(self):
        return self.now


def _scan(count=540, frame_id='laser'):
    return SimpleNamespace(
        ranges=[2.0] * count,
        range_min=0.05,
        range_max=50.0,
        angle_min=-math.pi,
        angle_increment=2.0 * math.pi / count,
        header=SimpleNamespace(
            frame_id=frame_id,
            stamp=SimpleNamespace(sec=10, nanosec=0),
        ),
    )


def _pose(x=1.0, y=2.0, yaw=0.0, frame_id='map'):
    return SimpleNamespace(
        header=SimpleNamespace(frame_id=frame_id),
        pose=SimpleNamespace(
            pose=SimpleNamespace(
                position=SimpleNamespace(x=x, y=y),
                orientation=SimpleNamespace(
                    x=0.0,
                    y=0.0,
                    z=math.sin(yaw / 2.0),
                    w=math.cos(yaw / 2.0),
                ),
            ),
        ),
    )


class ScanBufferTest(unittest.TestCase):
    """The N10Plus frame must reach the browser without decimation."""

    def test_capacity_covers_the_full_540_point_frame(self):
        self.assertGreaterEqual(MAX_SCAN_POINTS, 540)

    def test_540_points_use_stride_one(self):
        buffer = ScanBuffer()
        buffer.add_client()
        buffer.update(_scan(540))
        frame = buffer.latest()
        self.assertIsNotNone(frame)
        self.assertEqual(frame['stride'], 1)
        self.assertEqual(len(frame['ranges']), 540)

    def test_dense_scan_stays_bounded(self):
        buffer = ScanBuffer()
        buffer.add_client()
        buffer.update(_scan(5000))
        frame = buffer.latest()
        self.assertGreater(frame['stride'], 1)
        self.assertLessEqual(len(frame['ranges']), MAX_SCAN_POINTS)

    def test_invalid_ranges_are_nulled(self):
        scan = _scan(540)
        scan.ranges[0] = float('nan')
        scan.ranges[1] = 0.01
        scan.ranges[2] = 99.0
        buffer = ScanBuffer()
        buffer.add_client()
        buffer.update(scan)
        ranges = buffer.latest()['ranges']
        self.assertIsNone(ranges[0])
        self.assertIsNone(ranges[1])
        self.assertIsNone(ranges[2])
        self.assertEqual(ranges[3], 2.0)

    def test_nobody_attached_means_no_conversion(self):
        buffer = ScanBuffer()
        buffer.update(_scan(540))
        self.assertIsNone(buffer.latest())
        self.assertEqual(buffer.client_count, 0)

    def test_client_count_tracks_attach_and_detach(self):
        buffer = ScanBuffer()
        buffer.add_client()
        buffer.add_client()
        self.assertEqual(buffer.client_count, 2)
        buffer.remove_client()
        self.assertEqual(buffer.client_count, 1)
        buffer.remove_client()
        buffer.remove_client()
        self.assertEqual(buffer.client_count, 0)

    def test_stale_frame_is_not_reported(self):
        clock = _Clock()
        buffer = ScanBuffer(clock=clock)
        buffer.add_client()
        buffer.update(_scan(10))
        clock.now += 2.0
        self.assertIsNone(buffer.latest())


class PoseBufferTest(unittest.TestCase):
    """AMCL yaw extraction and staleness drive the arrow rendering."""

    def test_quaternion_is_converted_to_yaw(self):
        buffer = PoseBuffer()
        buffer.add_client()
        buffer.update(_pose(yaw=math.pi / 2.0))
        pose = buffer.latest()
        self.assertAlmostEqual(pose['yaw'], math.pi / 2.0, places=4)
        self.assertEqual(pose['frame_id'], 'map')
        self.assertFalse(pose['stale'])

    def test_pose_becomes_stale_after_thirty_seconds(self):
        clock = _Clock()
        buffer = PoseBuffer(clock=clock)
        buffer.add_client()
        buffer.update(_pose())
        clock.now += 29.0
        self.assertFalse(buffer.latest()['stale'])
        clock.now += 2.0
        self.assertTrue(buffer.latest()['stale'])

    def test_pose_is_ignored_without_a_client(self):
        buffer = PoseBuffer()
        self.assertFalse(buffer.update(_pose()))
        self.assertIsNone(buffer.latest())


if __name__ == '__main__':
    unittest.main()
