"""Tests for bounded camera frames and diagnostics parsing."""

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
from simple_follower_ros2.web_backend.streams import MapBuffer


class MapBufferTest(unittest.TestCase):
    def test_client_gate_and_occupancy_conversion(self):
        buffer = MapBuffer()
        message = SimpleNamespace(
            info=SimpleNamespace(
                width=2,
                height=1,
                resolution=0.05,
                origin=SimpleNamespace(
                    position=SimpleNamespace(x=-1.0, y=-2.0)),
            ),
            data=[0, 100],
        )
        self.assertFalse(buffer.update(message))
        self.assertTrue(buffer.add_client())
        self.assertFalse(buffer.add_client())
        self.assertTrue(buffer.update(message))
        frame = buffer.latest()
        self.assertEqual(frame['data'], (0, 100))
        self.assertEqual((frame['width'], frame['height']), (2, 1))
        self.assertEqual((frame['origin_x'], frame['origin_y']), (-1.0, -2.0))
        buffer.remove_client()
        self.assertFalse(buffer.update(message))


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
