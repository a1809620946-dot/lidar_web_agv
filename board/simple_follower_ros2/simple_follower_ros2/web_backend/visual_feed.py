"""Read-only scan-stamp pairing worker for the calibration overlay (V3 S1).

Why this exists
---------------
The page used to draw the newest scan with the newest ``/amcl_pose``.  AMCL
only publishes when it updates the filter, so a parked robot keeps an
arbitrarily old pose while fresh scans keep arriving (measured 2026-11-03: pose
latched at 10:36:55, scan at 10:40:45).  The cloud then "drifts off the map"
while the vehicle has not moved at all, and the operator cannot tell that from
a real localisation fault.

This worker asks TF for ``map <- scan.frame_id`` **at the scan stamp** on a
private thread and stores at most one payload in a single slot.  When the
lookup fails the payload says so; it never falls back to "newest TF", because a
wrong cloud is worse than no cloud.

Constraints (plan section 5.1 / 5.1.1)
-------------------------------------
* the control thread is never blocked: the worker only *reads* the scan slot;
  the 0.2 s bounded retry lives on this thread, not on the executor;
* every rejection is data: a stable ``drop_reason`` plus a counter, so the page
  can say "not paired" instead of drawing a plausible lie;
* one scan per tick, newest wins: a slow lookup drops frames instead of
  building a backlog;
* a pairer exception is counted and the thread keeps running.
"""

import math
import threading
import time

# Stable drop reason for "the pairer itself raised".  The other reasons come
# from ``visual_tf`` so the contract stays in one place.
DROP_PAIR_ERROR = 'pair_error'
# Stable drop reason used before the first attempt has finished.
DROP_WAITING = 'waiting'

DEFAULT_INTERVAL_S = 0.1
MIN_INTERVAL_S = 0.02
# A payload older than this is not "current": the page must say "not paired"
# instead of drawing a transform from a session that already ended.
DEFAULT_MAX_AGE_S = 2.0


def make_pairing_lookup(tf_buffer, time_factory=None):
    """Return ``lookup(child_frame, stamp)`` giving ``map <- child``.

    The transform is composed from two parts, on purpose:

    * ``odom_combined <- child`` is asked **at the scan stamp**.  This is the
      time-critical part: it is what makes the cloud land where the robot
      actually was when the laser fired, from the 10-20 Hz EKF chain.
    * ``map <- odom_combined`` is AMCL's correction, asked at **latest**.  It is
      stamped up to ``transform_tolerance`` (1 s) into the future and can be
      sparse while the robot is parked, so asking for it at the scan stamp
      raises ``ExtrapolationException`` for reasons that have nothing to do
      with this scan.  Measured on the board 2026-11-03: with a 3 s warm-up the
      edge is missing entirely, with 9 s it resolves at every past stamp.

    The result is the best estimate of the map-frame pose at the scan instant:
    a fresh body pose with the current localisation correction.

    ``rclpy.time.Time`` is imported lazily so this module (and its tests) stay
    ROS-free off the board; ``time_factory`` exists only for those tests.
    """

    if time_factory is None:
        from rclpy.time import Time as time_factory  # noqa: N813

    def _stamp_to_time(seconds):
        whole = int(math.floor(seconds))
        nanosec = int(round((seconds - whole) * 1e9))
        if nanosec >= 1000000000:
            whole += 1
            nanosec -= 1000000000
        return time_factory(seconds=whole, nanoseconds=nanosec)

    def _yaw_of(rotation):
        return math.atan2(
            2.0 * (rotation.w * rotation.z + rotation.x * rotation.y),
            1.0 - 2.0 * (rotation.y ** 2 + rotation.z ** 2))

    def lookup(child_frame, stamp):
        seconds = float(stamp)
        if not math.isfinite(seconds) or seconds <= 0.0:
            raise ValueError('invalid scan stamp')
        at_scan = _stamp_to_time(seconds)
        body = tf_buffer.lookup_transform(
            'odom_combined', child_frame, at_scan)
        try:
            correction = tf_buffer.lookup_transform(
                'map', 'odom_combined', time_factory())
        except Exception:  # noqa: BLE001 - some setups stamp the edge at now
            correction = tf_buffer.lookup_transform(
                'map', 'odom_combined', at_scan)

        body_x = float(body.transform.translation.x)
        body_y = float(body.transform.translation.y)
        body_yaw = _yaw_of(body.transform.rotation)
        corr_x = float(correction.transform.translation.x)
        corr_y = float(correction.transform.translation.y)
        corr_yaw = _yaw_of(correction.transform.rotation)
        cos_yaw = math.cos(corr_yaw)
        sin_yaw = math.sin(corr_yaw)
        yaw = math.atan2(
            math.sin(corr_yaw + body_yaw), math.cos(corr_yaw + body_yaw))
        header = body.header.stamp
        map_stamp = correction.header.stamp
        return {
            'x': corr_x + cos_yaw * body_x - sin_yaw * body_y,
            'y': corr_y + sin_yaw * body_x + cos_yaw * body_y,
            'yaw': yaw,
            'stamp': float(header.sec) + float(header.nanosec) / 1e9,
            'correction_stamp': float(map_stamp.sec) + float(map_stamp.nanosec) / 1e9,
        }

    #: Recorded in the payload so the page (and the evidence) can tell a plain
    #: scan-stamped lookup from this two-part composition.
    lookup.composition = 'body_scan_stamp+map_latest'
    return lookup


class VisualFeed:
    """One background thread turning (scan, TF) into a versioned payload."""

    def __init__(self, scan_buffer, pairer, context=None, clock=None,
                 interval_s=DEFAULT_INTERVAL_S, composition=None,
                 max_age_s=DEFAULT_MAX_AGE_S):
        self._scan_buffer = scan_buffer
        self._pairer = pairer
        self._context = context or (lambda: {})
        self._clock = clock or time.monotonic
        self.composition = composition
        self.max_age_s = max(0.1, float(max_age_s))
        self.interval_s = max(MIN_INTERVAL_S, float(interval_s))
        self._lock = threading.Lock()
        self._payload = None
        self._payload_at = None
        self._last_seq = None
        self._attempts = 0
        self._paired = 0
        self._errors = 0
        self._drops = {}
        self._thread = None
        self._stop = threading.Event()
        self._wake = threading.Event()

    # -- one tick ------------------------------------------------------
    def step(self, now=None):
        """Consume at most one new scan; True when a payload was stored."""

        now = self._clock() if now is None else float(now)
        if getattr(self._scan_buffer, 'client_count', 0) == 0:
            # Nobody is watching: spend no TF budget at all, and forget the
            # last seq so a page that opens later pairs the current frame.
            with self._lock:
                self._last_seq = None
            return False
        scan = self._scan_buffer.latest()
        if scan is None:
            return False
        seq = scan.get('seq')
        with self._lock:
            if seq == self._last_seq:
                return False
            self._last_seq = seq
            self._attempts += 1

        try:
            context = dict(self._context() or {})
        except Exception:  # noqa: BLE001 - context is best effort
            context = {}

        try:
            payload = self._pairer.pair(scan, now=now, **context)
            if not isinstance(payload, dict):
                raise TypeError('pairer must return a dict')
        except Exception:  # noqa: BLE001 - count it, never kill the worker
            payload = self._error_payload(scan, now)
            with self._lock:
                self._errors += 1
        else:
            if payload.get('available'):
                with self._lock:
                    self._paired += 1
            else:
                reason = payload.get('drop_reason') or 'unknown'
                with self._lock:
                    self._drops[reason] = self._drops.get(reason, 0) + 1
            if self.composition and 'composition' not in payload:
                payload['composition'] = self.composition
        with self._lock:
            self._payload = payload
            self._payload_at = now
        return True

    def _error_payload(self, scan, now):
        received_at = scan.get('received_at')
        age = None
        if received_at is not None:
            age = round(max(0.0, now - float(received_at)), 4)
        return {
            'schema_version': 1,
            'available': False,
            'drop_reason': DROP_PAIR_ERROR,
            'tf_status': 'ERROR',
            'pairing': 'scan_stamp',
            'scan': {
                'seq': scan.get('seq'),
                'stamp': scan.get('stamp'),
                'frame_id': scan.get('frame_id'),
                'age_s': age,
            },
            'transform': None,
            'base': None,
        }

    # -- readers -------------------------------------------------------
    def latest(self, now=None):
        """Newest payload plus how long ago it was produced, or None."""

        with self._lock:
            stored = self._payload
            produced_at = self._payload_at
        payload = dict(stored) if stored is not None else None
        if payload is None:
            return None
        now = self._clock() if now is None else float(now)
        age = max(0.0, now - produced_at)
        if age > self.max_age_s:
            # Do not present a stale pair as the current view.
            return None
        payload['age_s'] = round(age, 4)
        return payload

    def waiting_payload(self):
        """Stub used before the first attempt, so the page never falls back."""

        return {
            'schema_version': 1,
            'available': False,
            'drop_reason': DROP_WAITING,
            'tf_status': 'WAITING',
            'pairing': 'scan_stamp',
            'scan': None,
            'transform': None,
            'base': None,
            'age_s': None,
        }

    def snapshot(self, now=None):
        """Diagnostics: counters plus the last payload's verdict."""

        with self._lock:
            drops = dict(self._drops)
            stored = self._payload
            produced_at = self._payload_at
            stats = {
                'attempts': self._attempts,
                'paired': self._paired,
                'errors': self._errors,
                'drops': drops,
                'last_seq': self._last_seq,
                'running': self._thread is not None,
            }
        now = self._clock() if now is None else float(now)
        payload = dict(stored) if stored is not None else None
        if payload is not None and produced_at is not None:
            stats['age_s'] = round(max(0.0, now - produced_at), 4)
            stats['available'] = bool(payload.get('available'))
            stats['drop_reason'] = payload.get('drop_reason')
            stats['tf_status'] = payload.get('tf_status')
        else:
            stats['age_s'] = None
            stats['available'] = False
            stats['drop_reason'] = DROP_WAITING
            stats['tf_status'] = 'WAITING'
        return stats

    # -- lifecycle -----------------------------------------------------
    def start(self):
        if self._thread is not None:
            return False
        self._stop.clear()
        self._wake.clear()
        thread = threading.Thread(
            target=self._run, name='visual-feed', daemon=True)
        self._thread = thread
        thread.start()
        return True

    def stop(self, timeout=1.0):
        self._stop.set()
        self._wake.set()
        thread = self._thread
        self._thread = None
        if thread is not None:
            thread.join(timeout)
            return not thread.is_alive()
        return True

    def _run(self):
        while not self._stop.is_set():
            try:
                self.step()
            except Exception:  # noqa: BLE001 - the page must survive any fault
                with self._lock:
                    self._errors += 1
            self._wake.wait(self.interval_s)
            self._wake.clear()
