"""Tests for the bounded evidence writer.

The writer must never block the control thread and must say out loud when it
lost samples (plan 3.4).  A silent gap in the evidence is worse than no
evidence, because it would be read as "nothing happened".
"""

import json
import os
from pathlib import Path
import tempfile
import unittest
from unittest import mock

from simple_follower_ros2 import motion_trace
from simple_follower_ros2.motion_trace import (
    TraceWriter,
    boot_id,
    source_fingerprint,
    system_sample,
)


class TraceWriterTest(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        self.root = Path(self.directory.name)

    def writer(self, **kwargs):
        kwargs.setdefault('run_id', 'run-test')
        kwargs.setdefault('capacity', 100)
        writer = TraceWriter(root=str(self.root), filename='controller.jsonl',
                             **kwargs)
        self.addCleanup(lambda: writer.stop())
        return writer

    def lines(self, name='controller.jsonl'):
        path = self.root / 'run-test' / name
        if not path.exists():
            return []
        return [json.loads(line) for line in
                path.read_text(encoding='utf-8').splitlines() if line]

    def test_samples_are_written_and_counted(self):
        writer = self.writer()
        self.assertTrue(writer.start({'node': 'test'}))
        for index in range(5):
            writer.record('tick', index=index, state='COARSE')
        summary = writer.stop()
        self.assertEqual(summary['samples_written'], 5)
        self.assertEqual(summary['samples_dropped'], 0)
        self.assertFalse(summary['evidence_incomplete'])
        rows = self.lines()
        self.assertEqual([row['index'] for row in rows], [0, 1, 2, 3, 4])
        self.assertEqual(rows[0]['kind'], 'tick')
        self.assertIn('t_mono', rows[0])
        self.assertIn('t_wall', rows[0])

    def test_manifest_records_identity_and_completeness(self):
        writer = self.writer()
        writer.start({'node': 'test', 'session': 'boot:1'})
        writer.stop({'note': 'done'})
        manifest = json.loads(
            (self.root / 'run-test' / 'manifest.json').read_text(
                encoding='utf-8'))
        self.assertEqual(manifest['node'], 'test')
        self.assertEqual(manifest['session'], 'boot:1')
        self.assertEqual(manifest['status'], 'finished')
        self.assertEqual(manifest['boot_id'], boot_id())
        self.assertFalse(manifest['evidence_incomplete'])
        self.assertEqual(manifest['summary'], {'note': 'done'})
        self.assertTrue(manifest['started_at'])
        self.assertTrue(manifest['finished_at'])

    def test_ring_overflow_is_reported_not_hidden(self):
        writer = self.writer(capacity=2)
        writer.start()
        for index in range(6):
            writer.record('tick', index=index)
        summary = writer.stop()
        self.assertTrue(summary['evidence_incomplete'])
        self.assertIn('ring_overflow', summary['incomplete_reasons'])
        self.assertGreater(summary['samples_dropped'], 0)

    def test_low_disk_stops_writing_and_marks_incomplete(self):
        usage = mock.Mock(free=1024, total=10 ** 12, used=10 ** 12 - 1024)
        writer = self.writer()
        with mock.patch.object(motion_trace.shutil, 'disk_usage',
                               return_value=usage):
            writer.start()
            writer.record('tick', index=0)
            summary = writer.stop()
        self.assertTrue(summary['evidence_incomplete'])
        self.assertIn('disk_low_free', summary['incomplete_reasons'])

    def test_unwritable_root_degrades_to_memory_only(self):
        writer = TraceWriter(root=str(self.root / 'missing' / 'nested'),
                             run_id='run-test', filename='x.jsonl',
                             manifest_name='x-manifest.json')
        writer._handle = None
        # Point the writer at a path that cannot be created (a file, not a dir).
        blocker = self.root / 'blocked'
        blocker.write_text('x', encoding='utf-8')
        writer.root = str(blocker)
        self.assertFalse(writer.start())
        writer.record('tick', index=0)
        summary = writer.stop()
        self.assertTrue(summary['evidence_incomplete'])
        self.assertIn('open_failed', ' '.join(summary['incomplete_reasons']))

    def test_enqueue_cost_is_measured(self):
        writer = self.writer()
        writer.start()
        for _ in range(10):
            writer.record('tick', payload='x' * 200)
        summary = writer.stop()
        self.assertGreaterEqual(summary['enqueue_p99_us'], 0.0)
        self.assertLess(summary['enqueue_p99_us'], 5000.0)

    def test_reserved_field_names_never_raise_and_never_lose_the_event(self):
        # 2026-11-02 P0: begin_stop passed kind= while kind was already bound
        # positionally -> TypeError inside the stop path.  kind is now
        # positional-only, so a stale call site degrades to a visible field
        # conflict instead of killing the controller.
        writer = self.writer()
        writer.start()
        self.assertTrue(writer.record('stop_begin', kind='mission', index=1))
        self.assertTrue(writer.record('tick', t_mono=0.0, state='COARSE'))
        summary = writer.stop()
        rows = self.lines()
        self.assertEqual(rows[0]['kind'], 'stop_begin')
        self.assertEqual(rows[0]['conflict_kind'], 'mission')
        self.assertEqual(rows[0]['field_conflicts'], ['kind'])
        self.assertEqual(rows[1]['kind'], 'tick')
        self.assertNotEqual(rows[1]['t_mono'], 0.0)
        self.assertIn('t_mono', rows[1]['field_conflicts'])
        self.assertEqual(list(summary['field_conflicts']),
                         ['kind', 't_mono'])
        self.assertEqual(summary['record_errors'], 0)

    def test_unserialisable_row_is_dropped_and_reported_not_raised(self):
        writer = self.writer()
        writer.start()
        # Enqueue always succeeds; the writer thread is what serialises.
        self.assertTrue(writer.record('tick', payload=object()))
        self.assertTrue(writer.record('tick', index=2))
        summary = writer.stop()
        self.assertTrue(summary['evidence_incomplete'])
        self.assertIn('write_failed', ' '.join(summary['incomplete_reasons']))
        self.assertGreater(summary['samples_dropped'], 0)
        self.assertEqual(summary['record_errors'], 0)


class HelperTest(unittest.TestCase):
    def test_boot_id_is_a_string(self):
        self.assertIsInstance(boot_id(), str)
        self.assertTrue(boot_id())

    def test_system_sample_has_load_and_memory(self):
        sample = system_sample()
        if os.name != 'posix':
            # No /proc off Linux; the writer still has to degrade quietly.
            self.assertEqual(sample, {})
            return
        self.assertIn('load1', sample)
        self.assertIn('mem_total', sample)

    def test_source_fingerprint_of_missing_file(self):
        result = source_fingerprint(['/does/not/exist.py'])
        self.assertIsNone(result['exist.py'])
        self.assertIsNone(result.get('nope.py'))


if __name__ == '__main__':
    unittest.main()
