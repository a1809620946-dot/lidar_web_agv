#!/usr/bin/env python3
"""Read-only S1 live check: pair each /scan by its own stamp.

Two modes, both read-only (no publisher, no service, no chassis access):

``--mode pairer`` (default) feeds ``/tf``, ``/tf_static`` and ``/scan`` into its
own tf2 buffer and asks for the map-frame pose at each scan's stamp with the
same bounded retry the page uses (``visual_tf.VisualPairer``: 4 x 0.05 s).

``--mode feed`` runs the *production* path around that pairer: the real
``ScanBuffer``/``PoseBuffer`` caches, the real ``VisualFeed`` worker thread and
the composed lookup, then reads ``feed.latest()`` at 10 Hz and reports how often
the page would have a fresh pair.

Why: doc 38 measured that an *immediate* lookup at the scan stamp succeeds
about 1% of the time while a 0.2 s bounded wait reaches 98%.  This check
reproduces that number with the production code path before S1 is switched on.

Usage (on the board):
    source /opt/ros/humble/setup.bash
    python3 s1_live_check.py --seconds 10 --mode feed

Exit code 0 = hit rate at or above the threshold, 1 = below, 2 = setup error.
"""

import argparse
import json
import statistics
import sys
import threading
import time

import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer

from simple_follower_ros2.visual_tf import VisualPairer
from simple_follower_ros2.web_backend.streams import ScanBuffer
from simple_follower_ros2.web_backend.visual_feed import (
    VisualFeed,
    make_pairing_lookup,
)


class Probe(Node):
    def __init__(self, attempts, retry_delay_s, scan_sink=None):
        super().__init__('s1_live_check')
        self.buffer = Buffer()
        self.scan = None
        self.scan_seq = 0
        self._scan_sink = scan_sink
        self.create_subscription(
            TFMessage, '/tf', self._on_tf, QoSProfile(depth=100))
        # /tf_static is latched: a VOLATILE subscriber that starts late never
        # receives base_link -> laser, which breaks the whole map <- laser
        # chain.  That mistake would look exactly like "pairing does not work".
        self.create_subscription(
            TFMessage, '/tf_static', self._on_tf_static, QoSProfile(
                depth=10,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(
            LaserScan, '/scan', self._on_scan,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.lookup = make_pairing_lookup(self.buffer)
        self.pairer = VisualPairer(
            self.lookup,
            scan_stale_s=3600.0,  # staleness is not what this check measures
            attempts=attempts, retry_delay_s=retry_delay_s)

    def _on_tf(self, message):
        for transform in message.transforms:
            try:
                self.buffer.set_transform(transform, 'default_authority')
            except Exception:  # noqa: BLE001 - a torn buffer is just data
                return

    def _on_tf_static(self, message):
        # Static edges must be registered as static: set_transform() stores
        # at t=0 as ordinary data, so any exact-stamp query afterwards raises
        # ExtrapolationException.  That is exactly the chain map <- laser needs
        # (base_link -> laser), so getting this wrong makes S1 look broken.
        for transform in message.transforms:
            try:
                self.buffer.set_transform_static(
                    transform, 'default_authority')
            except Exception:  # noqa: BLE001 - a torn buffer is just data
                return

    def _on_scan(self, message):
        if self._scan_sink is not None:
            self._scan_sink(message)
        stamp = message.header.stamp
        self.scan_seq += 1
        self.scan = {
            'seq': self.scan_seq,
            'received_at': time.monotonic(),
            'stamp': float(stamp.sec) + float(stamp.nanosec) / 1e9,
            'frame_id': message.header.frame_id or '',
            'stride': 1,
            'angle_min': float(message.angle_min),
            'angle_increment': float(message.angle_increment),
            'range_min': float(message.range_min),
            'range_max': float(message.range_max),
            'ranges': (),
        }

    def chain_report(self, stamp):
        """Which edges of map -> laser exist at this stamp (for failures)."""

        from rclpy.time import Time

        seconds = float(stamp)
        whole = int(seconds)
        time_msg = Time(
            seconds=whole,
            nanoseconds=int(round((seconds - whole) * 1e9)))
        report = {}
        for target, source in (
                ('map', 'odom_combined'),
                ('map', 'base_footprint'),
                ('base_footprint', 'laser'),
                ('map', 'laser')):
            key = f'{target}<-{source}'
            try:
                self.buffer.lookup_transform(target, source, time_msg)
            except Exception as error:  # noqa: BLE001 - report only
                report[key] = type(error).__name__
            else:
                report[key] = 'OK'
        return report


def _pairer_mode(node, args):
    samples = []
    latencies = []
    failures = {}
    last_seq = None
    deadline = time.monotonic() + max(1.0, args.seconds)
    while time.monotonic() < deadline and len(samples) < args.max_samples:
        time.sleep(0.02)
        scan = node.scan
        if scan is None or scan['seq'] == last_seq:
            continue
        last_seq = scan['seq']
        started = time.perf_counter()
        payload = node.pairer.pair(scan, now=time.monotonic())
        elapsed = (time.perf_counter() - started) * 1000.0
        latencies.append(elapsed)
        samples.append({
            'seq': scan['seq'],
            'stamp': scan['stamp'],
            'available': bool(payload.get('available')),
            'drop_reason': payload.get('drop_reason'),
            'tf_status': payload.get('tf_status'),
            'ms': round(elapsed, 2),
        })
        if not payload.get('available'):
            reason = payload.get('drop_reason') or 'unknown'
            failures[reason] = failures.get(reason, 0) + 1
    return samples, latencies, failures


def _feed_mode(node, args, scan_buffer):
    """Drive the production worker and read it the way the page does."""

    feed = VisualFeed(
        scan_buffer, node.pairer,
        composition=getattr(node.lookup, 'composition', None))
    feed.start()
    reads = 0
    fresh = 0
    available = 0
    ages = []
    seqs = set()
    deadline = time.monotonic() + max(1.0, args.seconds)
    try:
        while time.monotonic() < deadline:
            time.sleep(0.1)
            reads += 1
            payload = feed.latest()
            if payload is None:
                continue
            fresh += 1
            if payload.get('available'):
                available += 1
                ages.append(float(payload.get('age_s') or 0.0))
                seqs.add((payload.get('scan') or {}).get('seq'))
    finally:
        stopped = feed.stop()
    return {
        'reads': reads,
        'fresh_reads': fresh,
        'available_reads': available,
        'fresh_rate': round(available / reads, 4) if reads else 0.0,
        'distinct_pairs': len(seqs),
        'scans_received': node.scan_seq,
        'age_p50_s': round(statistics.median(ages), 4) if ages else None,
        'age_p95_s': (
            round(statistics.quantiles(ages, n=20)[18], 4)
            if len(ages) >= 20 else (round(max(ages), 4) if ages else None)),
        'worker_stopped': stopped,
        'feed': feed.snapshot(),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--mode', choices=('pairer', 'feed'), default='pairer')
    parser.add_argument('--seconds', type=float, default=8.0)
    parser.add_argument('--min-rate', type=float, default=0.95)
    parser.add_argument('--attempts', type=int, default=4)
    parser.add_argument('--retry-delay', type=float, default=0.05)
    parser.add_argument('--max-samples', type=int, default=60)
    parser.add_argument('--warmup', type=float, default=3.0)
    parser.add_argument('--json-out', default='')
    args = parser.parse_args()

    scan_buffer = None
    sink = None
    if args.mode == 'feed':
        # A browser is attached, otherwise ScanBuffer drops every frame.
        scan_buffer = ScanBuffer()
        scan_buffer.add_client()
        sink = scan_buffer.update

    rclpy.init()
    node = Probe(args.attempts, args.retry_delay, scan_sink=sink)
    # The pairer's bounded retry sleeps on the caller's thread; if that same
    # thread also had to spin the node, /tf would starve and every sample would
    # look like "missing transform".  Production splits it the same way.
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()
    time.sleep(args.warmup)
    try:
        if args.mode == 'feed':
            feed_summary = _feed_mode(node, args, scan_buffer)
            stats = feed_summary['feed']
            passed = bool(
                stats['attempts'] > 0
                and stats['errors'] == 0
                and not stats['drops']
                and stats['paired'] == stats['attempts']
                and feed_summary['available_reads'] > 0)
            summary = {
                'mode': 'feed',
                'passed': passed,
                'composition': getattr(node.lookup, 'composition', None),
                'attempts': args.attempts,
                'retry_delay_s': args.retry_delay,
                'chain_at_last_scan': (
                    node.chain_report(node.scan['stamp'])
                    if node.scan else {}),
                **feed_summary,
            }
        else:
            samples, latencies, failures = _pairer_mode(node, args)
            total = len(samples)
            ok = sum(1 for item in samples if item['available'])
            rate = (ok / total) if total else 0.0
            summary = {
                'mode': 'pairer',
                'samples': total,
                'paired': ok,
                'rate': round(rate, 4),
                'min_rate': args.min_rate,
                'passed': bool(total and rate >= args.min_rate),
                'attempts': args.attempts,
                'retry_delay_s': args.retry_delay,
                'composition': getattr(node.lookup, 'composition', None),
                'p50_ms': (
                    round(statistics.median(latencies), 2)
                    if latencies else None),
                'p95_ms': (
                    round(statistics.quantiles(latencies, n=20)[18], 2)
                    if len(latencies) >= 20 else (
                        round(max(latencies), 2) if latencies else None)),
                'failures': failures,
                'chain_at_last_scan': (
                    node.chain_report(samples[-1]['stamp'])
                    if samples else {}),
                'first_samples': samples[:5],
                'last_samples': samples[-3:],
            }
    finally:
        executor.shutdown()
        spin_thread.join(timeout=2.0)
        node.destroy_node()
        rclpy.shutdown()

    text = json.dumps(summary, ensure_ascii=False, indent=2)
    print(text)
    if args.json_out:
        with open(args.json_out, 'w', encoding='utf-8') as handle:
            handle.write(text + '\n')
    if args.mode == 'feed' and summary['scans_received'] == 0:
        print('S1 CHECK: no scan arrived', file=sys.stderr)
        return 2
    if args.mode == 'pairer' and summary['samples'] == 0:
        print('S1 CHECK: no scan arrived', file=sys.stderr)
        return 2
    return 0 if summary['passed'] else 1


if __name__ == '__main__':
    sys.exit(main())
