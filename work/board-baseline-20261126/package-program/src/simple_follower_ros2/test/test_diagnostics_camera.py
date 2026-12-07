"""Tests for bounded camera frames and diagnostics parsing."""

import base64
from pathlib import Path
import tempfile
import unittest
from types import SimpleNamespace

from simple_follower_ros2.web_backend.camera import FrameBuffer
from simple_follower_ros2.web_backend.diagnostics import (
    read_loadavg,
    read_meminfo,
    resource_snapshot,
)
from simple_follower_ros2.web_backend.map_image import PNG_SIGNATURE
from simple_follower_ros2.web_backend.streams import MapBuffer


class MapBufferTest(unittest.TestCase):
    def message(self, data=(0, 100), width=2, height=1):
        return SimpleNamespace(
            info=SimpleNamespace(
                width=width,
                height=height,
                resolution=0.05,
                origin=SimpleNamespace(
                    position=SimpleNamespace(x=-1.0, y=-2.0)),
            ),
            data=list(data),
        )

    def test_client_cap_and_occupancy_conversion(self):
        buffer = MapBuffer()
        message = self.message()
        self.assertTrue(buffer.update(message))
        # /map is latched: keep the grid even with no client so a page that
        # opens later still sees the current map.
        self.assertEqual(buffer.snapshot()['shades'], bytes([254, 0]))
        frame = buffer.latest()
        self.assertEqual((frame['width'], frame['height']), (2, 1))
        self.assertEqual((frame['origin_x'], frame['origin_y']), (-1.0, -2.0))
        self.assertEqual(frame['scale'], 1)
        self.assertEqual(base64.b64decode(frame['png'])[:8], PNG_SIGNATURE)
        self.assertNotIn('shades', frame)
        self.assertTrue(buffer.add_client())
        self.assertFalse(buffer.add_client())
        self.assertEqual(buffer.client_count, 1)
        buffer.remove_client()
        self.assertEqual(buffer.client_count, 0)

    def test_late_client_gets_the_latched_map(self):
        buffer = MapBuffer()
        self.assertTrue(buffer.update(self.message(data=(0, 100, 0, 100), width=2, height=2)))
        sequence = buffer.latest()['seq']
        self.assertTrue(buffer.add_client())
        frame = buffer.latest()
        self.assertEqual(frame['seq'], sequence)
        self.assertEqual(base64.b64decode(frame['png'])[:8], PNG_SIGNATURE)
        # Re-encoding is cached per sequence number.
        self.assertEqual(buffer.latest()['png'], frame['png'])
        buffer.remove_client()

    def test_rejects_inconsistent_grid(self):
        buffer = MapBuffer()
        self.assertFalse(buffer.update(self.message(data=(0, 100), width=3, height=1)))
        self.assertIsNone(buffer.snapshot())
        self.assertIsNone(buffer.latest())


class FrameBufferTest(unittest.TestCase):
    def test_client_cap_and_latest_frame(self):
        buffer = FrameBuffer(max_clients=1)
        self.assertFalse(buffer.update(b'ignored-before-client'))
        self.assertTrue(buffer.add_client())
        self.assertFalse(buffer.add_client())
        self.assertTrue(buffer.update(b'jpeg-1'))
        self.assertEqual(buffer.latest()['data'], b'jpeg-1')
        self.assertIsNone(buffer.latest(after_seq=1))
        self.assertTrue(buffer.update(b'jpeg-2'))
        self.assertEqual(buffer.latest(after_seq=1)['seq'], 2)
        buffer.remove_client()
        self.assertFalse(buffer.update(b'jpeg-3'))
        self.assertEqual(buffer.latest()['data'], b'jpeg-2')

    def test_oversized_and_empty_frames_are_dropped(self):
        buffer = FrameBuffer()
        buffer.add_client()
        self.assertFalse(buffer.update(b''))
        self.assertFalse(buffer.update(b'x' * (3 * 1024 * 1024)))


class DiagnosticsTest(unittest.TestCase):
    def test_proc_parsing_and_snapshot(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            (root / 'meminfo').write_text(
                'MemTotal: 1000 kB\nMemAvailable: 400 kB\n'
                'SwapTotal: 0 kB\nSwapFree: 0 kB\n', encoding='utf-8')
            (root / 'loadavg').write_text(
                '0.10 0.20 0.30 1/100 42\n', encoding='utf-8')
            (root / 'uptime').write_text(
                '1234.50 6789.00\n', encoding='utf-8')
            memory = read_meminfo(root)
            self.assertEqual(memory['MemTotal'], 1000 * 1024)
            self.assertAlmostEqual(memory['used_percent'], 60.0)
            load = read_loadavg(root)
            self.assertEqual(load['1m'], 0.10)
            snapshot = resource_snapshot(root, proc_root=root)
            self.assertEqual(snapshot['memory']['MemAvailable'], 400 * 1024)
            self.assertAlmostEqual(snapshot['uptime_seconds'], 1234.5)
            self.assertIn('data_disk', snapshot)


if __name__ == '__main__':
    unittest.main()
