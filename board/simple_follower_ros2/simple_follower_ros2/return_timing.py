"""Bounded same-board monotonic timelines for reverse-pose diagnostics."""
from collections import Counter, defaultdict, deque
import json
import os
from pathlib import Path
from queue import Empty, Full, Queue
import re
import threading
import time


STREAMS = ('map->odom_combined', 'odom_combined->base_footprint', '/odom')
SECOND = 1_000_000_000
RUNTIME = Path('/run/s100-return-observer')
SAFE_ID = re.compile(r'[a-zA-Z0-9_-]{1,96}\Z')


def atomic_json(path, value):
    tmp = path.with_suffix('.tmp')
    tmp.write_text(json.dumps(value, separators=(',', ':'), allow_nan=False), encoding='utf8')
    tmp.replace(path)


def stamp_ns(stamp):
    return stamp.sec * SECOND + stamp.nanosec


def join_messages(station, observer):
    """Keep both unmatched sides; duplicated source stamps are ambiguous."""
    by_source = defaultdict(lambda: [[], []])
    for side, rows in enumerate((station, observer)):
        for received, stream, stamp in rows:
            by_source[(stream, stamp)][side].append(received)
    result = []
    counts = {stream: Counter() for stream in STREAMS}
    for (stream, stamp), (local, other) in sorted(by_source.items()):
        if len(local) == len(other) == 1:
            status = 'paired'
        elif not local:
            status = 'observer_only'
        elif not other:
            status = 'station_only'
        else:
            status = 'ambiguous'
        counts[stream][status] += 1
        result.append([stream, stamp, local, other, status])
    return result, counts


def observer_rows(runtime, start, end, boot):
    rows, errors, batches = [], [], []
    for path in runtime.glob('batch-*.json'):
        try:
            data = json.loads(path.read_bytes())
            if data['boot'] != boot or data['end'] < start or data['start'] > end:
                continue
            batches.append([data['pid'], data['start'], data['end'], data['overwritten']])
            rows.extend(row for row in data['rows'] if start <= row[0] <= end)
        except (OSError, ValueError, KeyError) as error:
            errors.append(type(error).__name__)
    return rows, sorted(batches), errors


class ReturnTiming:
    def __init__(self, directory, runtime=RUNTIME):
        self.directory = Path(directory)
        self.runtime = Path(runtime)
        self.boot = Path('/proc/sys/kernel/random/boot_id').read_text().strip()
        self.spans = deque(maxlen=16384)
        self.messages = deque(maxlen=8192)
        self.requests = Queue(maxsize=12)
        self.rejected = 0
        self.write_errors = 0
        self.stop = threading.Event()
        self.thread = threading.Thread(target=self._worker, name='return-timing-write', daemon=True)
        self.thread.start()

    def message(self, stream, stamp):
        self.messages.append((time.monotonic_ns(), stream, stamp_ns(stamp)))

    def trigger(self, summary, age, interval, code):
        reasons = []
        if age is not None and age >= .200:
            reasons.append('age')
        if interval is not None and interval >= 100:
            reasons.append('interval')
        if code:
            reasons.append('fault')
        if not reasons:
            return
        ident, run = summary['mission_id'], summary['return_run_id']
        if not (SAFE_ID.fullmatch(ident) and SAFE_ID.fullmatch(run)):
            return
        refs = summary.setdefault('timing_windows', {})
        new = [reason for reason in reasons if reason not in refs]
        if not new:
            return
        now = time.monotonic_ns()
        name = f'{run}-{now}.json'
        try:
            self.requests.put_nowait((now, ident, name, new))
        except Full:
            self.rejected += 1
            summary['timing_queue_drops'] = self.rejected
            return
        refs.update(dict.fromkeys(new, name))

    def _capture(self, now, ident, name, reasons, health=False):
        start, end = now - 2 * SECOND, now + SECOND
        local = list(self.messages)
        spans = list(self.spans)
        rows, batches, errors = observer_rows(self.runtime, start, end, self.boot)
        selected = [row for row in local if start <= row[0] <= end]
        pairs, counts = join_messages(selected, rows)
        data = dict(boot=self.boot, trigger_mono_ns=now, reasons=reasons,
                    start_ns=start, end_ns=end, station_pid=os.getpid(),
                    receipt_counts=counts, observer_batches=batches, read_errors=errors,
                    queue_drops=self.rejected, write_errors=self.write_errors,
                    messages_truncated=len(local) == self.messages.maxlen and local[0][0] > start,
                    spans_truncated=len(spans) == self.spans.maxlen and spans[0][1] > start)
        if health:
            atomic_json(self.directory / 'health.json', data)
            return
        data.update(mission_id=ident, messages=pairs,
                    spans=[row for row in spans if row[2] >= start and row[1] <= end],
                    message_columns=['stream','source_ros_ns','station_receipts_ns','observer_receipts_ns','status'],
                    span_columns=['name','start_mono_ns','end_mono_ns','thread_cpu_ns'])
        dest = self.directory / ident
        dest.mkdir(exist_ok=True)
        atomic_json(dest / name, data)

    def _worker(self):
        health_at = 0
        while not self.stop.is_set():
            try:
                self.directory.mkdir(parents=True, exist_ok=True)
                try:
                    request = self.requests.get(timeout=.5)
                except Empty:
                    request = None
                now = time.monotonic_ns()
                if request:
                    try:
                        wait = (request[0] + 2 * SECOND - now) / SECOND
                        if wait > 0 and self.stop.wait(wait):
                            return
                        self._capture(*request)
                    finally:
                        self.requests.task_done()
                elif now >= health_at:
                    self._capture(now - 2*SECOND, '', '', [], health=True)
                    health_at = now + 5*SECOND
            except Exception as error:
                self.write_errors += 1
                if self.write_errors <= 2:
                    print(f'return timing writer: {error}', flush=True)
                self.stop.wait(.5)


def attach_windows(evidence, directory, mission_id):
    if not directory or not SAFE_ID.fullmatch(mission_id):
        return evidence
    windows = {}
    for event in evidence.get('events', []):
        if event['kind'] != 'dock_return_pose_summary':
            continue
        for name in event['payload'].get('timing_windows', {}).values():
            if name in windows or not re.fullmatch(r'[\w-]+-\d+\.json', name):
                continue
            try:
                windows[name] = json.loads((Path(directory) / mission_id / name).read_bytes())
            except (OSError, ValueError):
                windows[name] = {'status': 'window_unavailable_or_pending'}
    if windows:
        evidence['return_timing_windows'] = windows
    return evidence
