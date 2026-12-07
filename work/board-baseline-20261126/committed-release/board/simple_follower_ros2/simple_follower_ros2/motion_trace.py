"""Bounded, asynchronous evidence recording for the S100 V2.1 work.

Writing evidence must never delay a zero-velocity command.  ``record()`` only
appends a dict to a bounded ring buffer; a single background thread drains the
ring into JSONL files.  When the disk is slow, full, or the writer exits, the
buffer drops the oldest samples and the run is marked ``evidence_incomplete``
instead of blocking the control thread (plan section 3.4).

Layout::

    ~/s100_data/diagnostics/tf-v21/<run_id>/
        manifest.json     run identity, clock base, completeness
        controller.jsonl  channel A - what the controller itself saw
        observer.jsonl    channel B - the independent probe (written by it)
        system.jsonl      load / memory / disk, 1 Hz

Every line carries ``t_mono`` (``time.monotonic``) and ``t_wall``.  Monotonic
values are only comparable on the same boot; ``manifest.json`` records
``boot_id`` so a mismatch is visible instead of silently mis-correlated.
"""

from __future__ import annotations

from collections import deque
from datetime import datetime, timezone
import hashlib
import json
import os
from pathlib import Path
import shutil
import threading
import time

DEFAULT_ROOT = '~/s100_data/diagnostics/tf-v21'
DEFAULT_CAPACITY = 8000          # ~ 2 minutes at 60 lines/s
DEFAULT_MAX_BYTES = 1 << 30      # 1 GiB per run directory
DEFAULT_MIN_FREE_BYTES = 1 << 30  # do not fill the last GiB of the disk
FLUSH_BATCH = 256

# ``kind`` is the event type and ``t_mono`` / ``t_wall`` are the row's own
# clock.  A caller must never be able to overwrite them through ``**fields``:
# on 2026-11-02 exactly that shape of mistake (keyword ``kind=`` while the same
# argument was passed positionally) raised TypeError inside the stop path and
# killed the controller with the task still active.
RESERVED_SAMPLE_KEYS = ('kind', 't_mono', 't_wall')


def boot_id():
    """Linux boot identity; ``unknown`` off Linux instead of raising."""

    for path in ('/proc/sys/kernel/random/boot_id',):
        try:
            return Path(path).read_text(encoding='utf-8').strip()
        except OSError:
            continue
    return 'unknown'


def run_id_from_now():
    return datetime.now().strftime('%Y%m%d-%H%M%S')


def iso_now(wall=None):
    return datetime.fromtimestamp(
        time.time() if wall is None else wall,
        tz=timezone.utc).astimezone().isoformat(timespec='milliseconds')


def file_sha256(path):
    try:
        digest = hashlib.sha256()
        with open(path, 'rb') as handle:
            for chunk in iter(lambda: handle.read(1 << 16), b''):
                digest.update(chunk)
        return digest.hexdigest()
    except OSError:
        return None


def source_fingerprint(paths):
    """Map ``name -> sha256`` so an evidence run names its exact code."""

    result = {}
    for path in paths:
        path = Path(path)
        result[path.name] = file_sha256(path)
    return result


def system_sample(proc_root='/proc'):
    """One cheap 1 Hz system sample (no psutil dependency)."""

    sample = {}
    try:
        parts = (Path(proc_root) / 'loadavg').read_text(
            encoding='utf-8').split()
        sample['load1'] = float(parts[0])
        sample['load5'] = float(parts[1])
        sample['load15'] = float(parts[2])
    except (OSError, ValueError, IndexError):
        pass
    try:
        values = {}
        for line in (Path(proc_root) / 'meminfo').read_text(
                encoding='utf-8').splitlines():
            key, _, rest = line.partition(':')
            if key in ('MemTotal', 'MemAvailable'):
                values[key] = int(rest.strip().split()[0]) * 1024
        sample['mem_total'] = values.get('MemTotal')
        sample['mem_available'] = values.get('MemAvailable')
    except (OSError, ValueError, IndexError):
        pass
    try:
        sample['threads'] = len(os.listdir(f'{proc_root}/self/task'))
        sample['rss_bytes'] = _rss_bytes(f'{proc_root}/self/statm')
    except OSError:
        pass
    return sample


def _rss_bytes(statm_path):
    try:
        fields = Path(statm_path).read_text(encoding='utf-8').split()
        return int(fields[1]) * os.sysconf('SC_PAGE_SIZE')
    except (OSError, ValueError, IndexError, AttributeError):
        return None


class TraceWriter:
    """Append-only JSONL writer with a bounded queue and a disk guard."""

    def __init__(self, root=None, run_id=None, filename='controller.jsonl',
                 capacity=DEFAULT_CAPACITY, max_bytes=DEFAULT_MAX_BYTES,
                 min_free_bytes=DEFAULT_MIN_FREE_BYTES, clock=time.time,
                 manifest_name='manifest.json'):
        self.root = str(Path(os.path.expanduser(
            root or os.environ.get('S100_TRACE_ROOT') or DEFAULT_ROOT)))
        self.run_id = run_id or run_id_from_now()
        self.filename = filename
        self.manifest_name = manifest_name
        self.capacity = int(capacity)
        self.max_bytes = int(max_bytes)
        self.min_free_bytes = int(min_free_bytes)
        self._clock = clock
        self._buffer = deque(maxlen=self.capacity)
        self._lock = threading.Lock()
        self._wake = threading.Event()
        self._thread = None
        self._handle = None
        self._path = None
        self._written = 0
        self._dropped = 0
        self._incomplete = []
        self._enqueue_us = deque(maxlen=2048)
        self._bytes = 0
        self._checked_at = 0.0
        self._free_bytes = None
        self._status = 'idle'
        self._manifest = {}
        self._started_wall = None
        # A bad field name must be visible in the run summary instead of
        # raising into the caller (2026-11-02 P0).
        self._record_errors = 0
        self._last_record_error = None
        self._field_conflicts = deque(maxlen=16)

    # -- lifecycle -----------------------------------------------------
    def start(self, manifest=None):
        """Create the run directory and the writer thread.  Never raises."""

        manifest = dict(manifest or {})
        self._started_wall = self._clock()
        manifest.setdefault('run_id', self.run_id)
        manifest.setdefault('started_at', iso_now(self._started_wall))
        manifest.setdefault('boot_id', boot_id())
        manifest.setdefault('pid', os.getpid())
        manifest.setdefault('node', 'station_controller')
        manifest.setdefault('doc', '30_瀹氫綅瓒呮椂涓庣湡瀹炴晠闅滈棴鐜痏V2_1')
        manifest.setdefault('schema', 's100.trace/1')
        manifest.setdefault('clock_domain', 'monotonic+wall(boot scoped)')
        self._manifest = manifest
        try:
            directory = Path(self.root) / self.run_id
            directory.mkdir(parents=True, exist_ok=True)
            self._path = directory / self.filename
            self._handle = open(self._path, 'a', encoding='utf-8', buffering=1)
        except OSError as error:
            self.mark_incomplete(f'open_failed: {error}')
            self._write_manifest(status='memory_only')
            self._status = 'memory_only'
            return False
        self._check_disk(force=True)
        self._write_manifest(status='running')
        self._thread = threading.Thread(
            target=self._run, name='s100-trace', daemon=True)
        self._thread.start()
        self._status = 'running'
        return True

    def stop(self, summary=None):
        if self._status == 'idle':
            return self.summary()
        self._status = 'stopping'
        if self._thread is not None:
            self._wake.set()
            self._thread.join(timeout=3.0)
            self._thread = None
        self._drain(force=True)
        if self._handle is not None:
            try:
                self._handle.close()
            except OSError:
                pass
            self._handle = None
        payload = dict(self._manifest)
        payload.update({
            'finished_at': iso_now(),
            'status': 'finished',
            'samples_written': self._written,
            'samples_dropped': self._dropped,
            'bytes_written': self._bytes,
            'evidence_incomplete': bool(self._incomplete),
            'incomplete_reasons': list(self._incomplete),
            'record_errors': self._record_errors,
            'last_record_error': self._last_record_error,
            'field_conflicts': list(self._field_conflicts),
        })
        if summary:
            payload['summary'] = summary
        self._manifest = payload
        self._write_manifest(status='finished')
        self._status = 'finished'
        return self.summary()

    def mark_incomplete(self, reason):
        reason = str(reason)
        if reason and reason not in self._incomplete:
            self._incomplete.append(reason)

    # -- recording -----------------------------------------------------
    def record(self, kind, /, **fields):
        """Append one sample.  Cost is one dict build plus ``deque.append``.

        ``kind`` is positional-only on purpose.  Before 2026-11-02 it was a
        normal positional-or-keyword argument, so a call site that also passed
        ``kind=`` raised ``TypeError: got multiple values for argument 'kind'``
        before this body ran -- inside ``begin_stop`` that killed the
        controller.  A caller that still passes a reserved name now gets the
        value preserved under ``conflict_<name>`` and the row records
        ``field_conflicts``; nothing raises and the event kind is never lost.

        The method never raises.  Evidence is best effort: a recorder fault is
        counted (``record_errors`` / ``last_record_error``) and reported in the
        run summary, but the control and stop paths keep running.
        """

        started = time.perf_counter()
        try:
            conflicts = [key for key in fields if key in RESERVED_SAMPLE_KEYS]
            sample = {
                't_mono': round(time.monotonic(), 6),
                't_wall': round(self._clock(), 3),
                'kind': kind,
            }
            for key in conflicts:
                sample[f'conflict_{key}'] = fields.pop(key)
            sample.update(fields)
            if conflicts:
                sample['field_conflicts'] = conflicts
                for key in conflicts:
                    self._field_conflicts.append(key)
            with self._lock:
                if len(self._buffer) == self.capacity:
                    self._dropped += 1
                    self.mark_incomplete('ring_overflow')
                self._buffer.append(sample)
            self._enqueue_us.append((time.perf_counter() - started) * 1e6)
            self._wake.set()
            return True
        except Exception as error:  # noqa: BLE001 - evidence must never raise
            self._record_errors += 1
            self._last_record_error = f'{type(error).__name__}: {error}'
            return False

    def _run(self):
        while True:
            self._wake.wait(0.2)
            self._wake.clear()
            if self._status == 'stopping':
                break
            self._drain()
            self._check_disk()
        self._drain(force=True)

    def _drain(self, force=False):
        if self._handle is None:
            return
        if self._status == 'stopping' and not force:
            return
        lines = []
        with self._lock:
            while self._buffer and len(lines) < FLUSH_BATCH:
                lines.append(self._buffer.popleft())
        if not lines:
            return
        try:
            text = '\n'.join(json.dumps(item, ensure_ascii=False)
                             for item in lines) + '\n'
            self._handle.write(text)
            self._handle.flush()
            self._bytes += len(text.encode('utf-8'))
            self._written += len(lines)
        except Exception as error:  # noqa: BLE001 - keep the writer alive
            self._dropped += len(lines)
            self.mark_incomplete(f'write_failed: {error}')
            self._handle = None

    def _check_disk(self, force=False):
        now = time.monotonic()
        if not force and now - self._checked_at < 5.0:
            return
        self._checked_at = now
        directory = Path(self.root) / self.run_id
        try:
            usage = shutil.disk_usage(str(directory))
        except OSError:
            return
        self._free_bytes = usage.free
        if usage.free < self.min_free_bytes:
            self.mark_incomplete('disk_low_free')
        if self._bytes > self.max_bytes:
            self.mark_incomplete('run_size_cap')
        if ('disk_low_free' in self._incomplete
                or 'run_size_cap' in self._incomplete):
            # Keep the process alive but stop appending: an evidence run that
            # fills the boot disk would create the fault it is measuring.
            if self._handle is not None:
                try:
                    self._handle.close()
                except OSError:
                    pass
                self._handle = None

    def _write_manifest(self, status):
        payload = dict(self._manifest)
        payload.update({
            'status': status,
            'samples_written': self._written,
            'samples_dropped': self._dropped,
            'bytes_written': self._bytes,
            'evidence_incomplete': bool(self._incomplete),
            'incomplete_reasons': list(self._incomplete),
            'record_errors': self._record_errors,
            'last_record_error': self._last_record_error,
            'field_conflicts': list(self._field_conflicts),
        })
        directory = Path(self.root) / self.run_id
        try:
            directory.mkdir(parents=True, exist_ok=True)
            temporary = directory / f'.{self.manifest_name}.tmp'
            temporary.write_text(
                json.dumps(payload, indent=2, ensure_ascii=False) + '\n',
                encoding='utf-8')
            os.replace(temporary, directory / self.manifest_name)
        except OSError:
            pass

    # -- reporting -----------------------------------------------------
    def counters(self):
        """Cheap counters for a periodic evidence row (no sort, no dict scan).

        ``summary()`` sorts the enqueue latencies, which is fine once per run but
        not at 10 Hz from the control thread.  This accessor is O(1).
        """

        return {
            'written': self._written,
            'dropped': self._dropped,
            'record_errors': self._record_errors,
            'field_conflicts': len(self._field_conflicts),
        }

    def summary(self):
        values = sorted(self._enqueue_us)
        p99 = values[int(len(values) * 0.99)] if values else 0.0
        return {
            'run_id': self.run_id,
            'directory': str(Path(self.root) / self.run_id),
            'status': self._status,
            'samples_written': self._written,
            'samples_dropped': self._dropped,
            'bytes_written': self._bytes,
            'free_bytes': self._free_bytes,
            'enqueue_p99_us': round(p99, 3),
            'enqueue_max_us': round(max(values), 3) if values else 0.0,
            'evidence_incomplete': bool(self._incomplete),
            'incomplete_reasons': list(self._incomplete),
            'record_errors': self._record_errors,
            'last_record_error': self._last_record_error,
            'field_conflicts': list(self._field_conflicts),
        }


def write_json(path, payload):
    """Atomic JSON write used by the probe's final report."""

    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_name(f'.{path.name}.tmp')
    temporary.write_text(
        json.dumps(payload, indent=2, ensure_ascii=False) + '\n',
        encoding='utf-8')
    os.replace(temporary, path)
