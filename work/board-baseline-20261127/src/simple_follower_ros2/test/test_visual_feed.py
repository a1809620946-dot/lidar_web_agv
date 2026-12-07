"""V3 S1: the read-only scan-stamp pairing worker.

These tests run without ROS: the worker only needs a scan slot, a pairer and a
clock, which is exactly the contract it must honour on the board.
"""

import math
from types import SimpleNamespace
import time
import unittest

from simple_follower_ros2.web_backend.visual_feed import (
    DEFAULT_INTERVAL_S,
    DROP_PAIR_ERROR,
    DROP_WAITING,
    MIN_INTERVAL_S,
    VisualFeed,
    make_pairing_lookup,
)


class _Clock:
    def __init__(self, now=100.0):
        self.now = now

    def __call__(self):
        return self.now


class _ScanBuffer:
    """Minimal stand-in for streams.ScanBuffer."""

    def __init__(self):
        self.client_count = 0
        self._frame = None

    def push(self, seq, frame_id='laser', stamp=10.0, received_at=99.9):
        self._frame = {
            'seq': seq,
            'frame_id': frame_id,
            'stamp': stamp,
            'received_at': received_at,
            'ranges': (1.0, 1.0),
        }

    def latest(self):
        return dict(self._frame) if self._frame is not None else None


class _Pairer:
    def __init__(self, available=True, reason=None, error=None, result=None):
        self.calls = []
        self.available = available
        self.reason = reason
        self.error = error
        self.result = result

    def pair(self, scan, **kwargs):
        self.calls.append({'seq': scan.get('seq'), **kwargs})
        if self.error is not None:
            raise self.error
        if self.result is not None:
            return dict(self.result)
        payload = {
            'schema_version': 1,
            'available': self.available,
            'drop_reason': (
                None if self.available else (self.reason or 'tf_missing')),
            'tf_status': 'OK' if self.available else 'MISSING',
            'scan': {'seq': scan.get('seq'), 'stamp': scan.get('stamp')},
        }
        if self.available:
            payload['transform'] = {
                'stamp': scan.get('stamp'),
                'age_s': 0.01,
                'scan_to_map': {'x': 1.0, 'y': 2.0, 'yaw': 0.0},
            }
            payload['base'] = {'x': 1.0, 'y': 2.0, 'yaw': 0.0,
                               'stamp': scan.get('stamp'), 'age_s': 0.01}
        return payload


class VisualFeedTest(unittest.TestCase):
    def make(self, pairer=None, context=None):
        self.clock = _Clock()
        self.scans = _ScanBuffer()
        self.scans.client_count = 1
        self.pairer = pairer or _Pairer()
        self.feed = VisualFeed(
            self.scans, self.pairer, context=context, clock=self.clock)
        return self.feed

    def test_pairs_a_new_scan_once(self):
        feed = self.make()
        self.scans.push(1)
        self.assertTrue(feed.step())
        self.assertTrue(feed.latest()['available'])
        self.assertEqual(len(self.pairer.calls), 1)
        # Same seq again: no second TF query, no new payload.
        self.assertFalse(feed.step())
        self.assertEqual(len(self.pairer.calls), 1)

    def test_a_newer_scan_replaces_the_slot(self):
        feed = self.make()
        self.scans.push(1)
        feed.step()
        self.scans.push(2, stamp=10.1)
        feed.step()
        self.assertEqual(feed.latest()['scan']['seq'], 2)
        self.assertEqual(len(self.pairer.calls), 2)

    def test_nobody_watching_means_no_tf_work(self):
        feed = self.make()
        self.scans.client_count = 0
        self.scans.push(1)
        self.assertFalse(feed.step())
        self.assertEqual(self.pairer.calls, [])
        self.assertIsNone(feed.latest())

    def test_no_scan_yet_is_not_an_error(self):
        feed = self.make()
        self.assertFalse(feed.step())
        self.assertIsNone(feed.latest())
        snapshot = feed.snapshot()
        self.assertEqual(snapshot['attempts'], 0)
        self.assertEqual(snapshot['drop_reason'], DROP_WAITING)

    def test_drop_reasons_are_counted(self):
        pairer = _Pairer(available=False, reason='tf_missing')
        feed = self.make(pairer)
        self.scans.push(1)
        feed.step()
        self.scans.push(2)
        feed.step()
        snapshot = feed.snapshot()
        self.assertFalse(snapshot['available'])
        self.assertEqual(snapshot['drops'], {'tf_missing': 2})
        self.assertEqual(snapshot['paired'], 0)
        self.assertEqual(snapshot['attempts'], 2)

    def test_pairer_exception_becomes_a_drop_and_the_worker_survives(self):
        pairer = _Pairer(error=RuntimeError('tf2 raised'))
        feed = self.make(pairer)
        self.scans.push(1)
        self.assertTrue(feed.step())
        payload = feed.latest()
        self.assertFalse(payload['available'])
        self.assertEqual(payload['drop_reason'], DROP_PAIR_ERROR)
        self.assertIsNone(payload['transform'])
        self.assertEqual(feed.snapshot()['errors'], 1)
        # The next scan still goes through: a fault is data, not a dead thread.
        self.scans.push(2)
        self.assertTrue(feed.step())
        self.assertEqual(feed.snapshot()['attempts'], 2)

    def test_non_dict_pairer_output_is_treated_as_an_error(self):
        feed = self.make(_Pairer())
        feed._pairer = type(
            'Bad', (), {'pair': lambda self, scan, **kw: 'nope'})()
        self.scans.push(1)
        feed.step()
        self.assertEqual(feed.latest()['drop_reason'], DROP_PAIR_ERROR)

    def test_map_and_session_context_is_forwarded(self):
        feed = self.make(context=lambda: {
            'map_id': 'site_a', 'map_revision': 3, 'session': 'boot:1'})
        self.scans.push(1)
        feed.step()
        call = self.pairer.calls[0]
        self.assertEqual(call['map_id'], 'site_a')
        self.assertEqual(call['map_revision'], 3)
        self.assertEqual(call['session'], 'boot:1')

    def test_a_broken_context_does_not_break_pairing(self):
        def broken():
            raise RuntimeError('status cache gone')

        feed = self.make(context=broken)
        self.scans.push(1)
        self.assertTrue(feed.step())
        self.assertTrue(feed.latest()['available'])

    def test_latest_reports_payload_age(self):
        feed = self.make()
        self.scans.push(1)
        feed.step()
        self.clock.now += 0.25
        self.assertAlmostEqual(feed.latest()['age_s'], 0.25, places=3)

    def test_a_stale_pair_is_not_presented_as_current(self):
        feed = self.make()
        self.scans.push(1)
        feed.step()
        self.clock.now += feed.max_age_s + 1.0
        self.assertIsNone(feed.latest())
        # The counters still remember it: diagnostics must not lie either way.
        self.assertTrue(feed.snapshot()['available'])

    def test_waiting_payload_is_explicitly_unavailable(self):
        feed = self.make()
        payload = feed.waiting_payload()
        self.assertFalse(payload['available'])
        self.assertEqual(payload['drop_reason'], DROP_WAITING)
        self.assertIsNone(payload['scan'])
        # The frontend keys off this block's presence, not on availability.
        self.assertIn('schema_version', payload)

    def test_snapshot_reports_the_last_verdict(self):
        feed = self.make()
        self.scans.push(1)
        feed.step()
        snapshot = feed.snapshot()
        self.assertTrue(snapshot['available'])
        self.assertEqual(snapshot['tf_status'], 'OK')
        self.assertFalse(snapshot['running'])
        self.assertEqual(snapshot['last_seq'], 1)

    def test_interval_is_clamped(self):
        feed = VisualFeed(_ScanBuffer(), _Pairer(), interval_s=0.0)
        self.assertGreaterEqual(feed.interval_s, MIN_INTERVAL_S)
        self.assertGreater(DEFAULT_INTERVAL_S, 0.0)


class _Time:
    """Stand-in for rclpy.time.Time so the lookup stays ROS-free here."""

    def __init__(self, seconds=0, nanoseconds=0):
        self.seconds = seconds
        self.nanoseconds = nanoseconds
        self.is_latest = (seconds == 0 and nanoseconds == 0)


def _transform(x, y, yaw, stamp=10.25):
    return SimpleNamespace(
        header=SimpleNamespace(
            stamp=SimpleNamespace(sec=int(stamp),
                                  nanosec=int((stamp % 1) * 1e9))),
        transform=SimpleNamespace(
            translation=SimpleNamespace(x=x, y=y, z=0.0),
            rotation=SimpleNamespace(
                x=0.0, y=0.0,
                z=math.sin(yaw / 2.0), w=math.cos(yaw / 2.0)),
        ),
    )


class _TfBuffer:
    """Body (odom) and correction (map<-odom) transforms, recorded."""

    def __init__(self, body=None, correction=None, fail=None,
                 correction_fail_latest=False):
        self.calls = []
        self.body = body if body is not None else _transform(1.5, -2.0, 0.5)
        self.correction = (
            correction if correction is not None else _transform(0.5, 1.0, 0.0))
        self.fail = fail
        self.correction_fail_latest = correction_fail_latest

    def lookup_transform(self, target, source, stamp, timeout=None):
        self.calls.append((target, source, stamp))
        if self.fail is not None:
            raise self.fail
        if (target, source) == ('odom_combined', 'laser'):
            return self.body
        if (target, source) == ('map', 'odom_combined'):
            if getattr(stamp, 'is_latest', False) and \
                    self.correction_fail_latest:
                raise RuntimeError('ExtrapolationException')
            return self.correction
        raise AssertionError(f'unexpected lookup {target}<-{source}')


class PairingLookupTest(unittest.TestCase):
    def make(self, **kwargs):
        buffer = _TfBuffer(**kwargs)
        return buffer, make_pairing_lookup(buffer, time_factory=_Time)

    def test_the_body_pose_is_asked_at_the_scan_stamp(self):
        buffer, lookup = self.make()
        lookup('laser', 10.25)
        odom_call = buffer.calls[0]
        self.assertEqual(odom_call[0], 'odom_combined')
        self.assertEqual(odom_call[1], 'laser')
        self.assertEqual(odom_call[2].seconds, 10)
        self.assertEqual(odom_call[2].nanoseconds, 250000000)

    def test_the_map_correction_is_asked_at_latest_first(self):
        buffer, lookup = self.make()
        lookup('laser', 10.25)
        correction_call = buffer.calls[1]
        self.assertEqual(correction_call[0], 'map')
        self.assertEqual(correction_call[1], 'odom_combined')
        self.assertTrue(correction_call[2].is_latest)

    def test_a_missing_latest_correction_falls_back_to_the_scan_stamp(self):
        buffer, lookup = self.make(correction_fail_latest=True)
        lookup('laser', 10.25)
        self.assertEqual(len(buffer.calls), 3)
        self.assertEqual(buffer.calls[2][0], 'map')
        self.assertEqual(buffer.calls[2][2].seconds, 10)

    def test_the_two_parts_are_composed(self):
        # Correction: +0.5 m in x, rotated 90 degrees.  Body: 1 m ahead in odom.
        buffer, lookup = self.make(
            body=_transform(1.0, 0.0, 0.0),
            correction=_transform(0.5, 1.0, math.pi / 2))
        result = lookup('laser', 10.25)
        self.assertAlmostEqual(result['x'], 0.5, places=6)
        self.assertAlmostEqual(result['y'], 2.0, places=6)
        self.assertAlmostEqual(result['yaw'], math.pi / 2, places=6)
        # The reported stamp belongs to the body part, not to the correction.
        self.assertAlmostEqual(result['stamp'], 10.25, places=6)

    def test_yaw_is_wrapped(self):
        buffer, lookup = self.make(
            body=_transform(0.0, 0.0, math.radians(170)),
            correction=_transform(0.0, 0.0, math.radians(170)))
        result = lookup('laser', 10.25)
        self.assertTrue(-math.pi < result['yaw'] <= math.pi)
        self.assertAlmostEqual(result['yaw'], math.radians(-20), places=6)

    def test_rounding_does_not_produce_a_billion_nanoseconds(self):
        buffer, lookup = self.make()
        lookup('laser', 10.9999999999)
        stamp = buffer.calls[0][2]
        self.assertEqual(stamp.seconds, 11)
        self.assertEqual(stamp.nanoseconds, 0)

    def test_an_invalid_stamp_is_refused_before_touching_tf(self):
        buffer, lookup = self.make()
        for bad in (float('nan'), 0.0, -1.0):
            with self.assertRaises(ValueError):
                lookup('laser', bad)
        self.assertEqual(buffer.calls, [])

    def test_a_tf_failure_propagates_so_the_pairer_can_count_it(self):
        buffer, lookup = self.make(fail=RuntimeError('ExtrapolationException'))
        with self.assertRaises(RuntimeError):
            lookup('laser', 10.0)

    def test_the_composition_is_declared(self):
        _buffer, lookup = self.make()
        self.assertEqual(lookup.composition, 'body_scan_stamp+map_latest')


class VisualFeedThreadTest(unittest.TestCase):
    def test_the_thread_pairs_scans_until_stopped(self):
        clock = _Clock()
        scans = _ScanBuffer()
        scans.client_count = 1
        pairer = _Pairer()
        feed = VisualFeed(scans, pairer, clock=clock, interval_s=0.02)
        self.assertTrue(feed.start())
        self.assertFalse(feed.start())  # idempotent

        scans.push(1)
        deadline = time.monotonic() + 3.0
        while feed.latest() is None and time.monotonic() < deadline:
            time.sleep(0.01)
        self.assertIsNotNone(feed.latest())
        self.assertTrue(feed.stop())
        self.assertFalse(feed.snapshot()['running'])
        self.assertTrue(feed.stop())  # stop is idempotent

    def test_a_failing_worker_keeps_the_thread_alive(self):
        scans = _ScanBuffer()
        scans.client_count = 1
        pairer = _Pairer(error=RuntimeError('boom'))
        feed = VisualFeed(scans, pairer, interval_s=0.02)
        feed.start()
        try:
            scans.push(1)
            deadline = time.monotonic() + 3.0
            while (feed.snapshot()['errors'] == 0
                   and time.monotonic() < deadline):
                time.sleep(0.01)
            self.assertGreaterEqual(feed.snapshot()['errors'], 1)
            self.assertTrue(feed._thread is not None)
            self.assertTrue(feed._thread.is_alive())
        finally:
            feed.stop()

    def test_stop_is_safe_without_start(self):
        scans = _ScanBuffer()
        feed = VisualFeed(scans, _Pairer())
        self.assertTrue(feed.stop())
        self.assertFalse(feed.snapshot()['running'])


if __name__ == '__main__':
    unittest.main()
