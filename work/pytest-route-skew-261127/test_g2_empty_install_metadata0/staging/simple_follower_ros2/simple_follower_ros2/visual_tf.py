"""Timestamp-paired visualization contract (V3 S1, read-only).

The browser currently draws the newest scan with the newest ``/amcl_pose``
value.  AMCL only publishes a pose when it updates the filter, so a parked
robot keeps an arbitrarily old pose while fresh scans keep arriving (measured
2026-11-03: pose latched at 10:36:55, scan at 10:40:45).  This module replaces
that pairing with: "take the scan stamp, ask TF for ``map <- scan.frame_id``
*at that stamp*, and report the transform age next to it".

Rules that the tests pin down:

* the lookup is always called with the scan stamp, never with ``Time(0)`` /
  ``None`` and never with "now";
* a failed lookup is reported as ``available: False`` with a reason.  There is
  no fallback draw: a wrong cloud is worse than no cloud;
* scan staleness is judged on receive time, not on the message stamp, so a
  frozen publisher cannot look fresh;
* a map/revision/session change clears the cache so a stale pair is never
  reused across sessions;
* the body arrow keeps its own stamp and age, and is never used to transform a
  scan;
* **clock domains are never mixed** (record 49): receive/cache ages use
  ``time.monotonic``, while ages of ROS header stamps use the ROS clock.  The
  two were previously subtracted from each other, which produced the large
  *negative* transform age the operator saw.  A jump of the ROS clock clears
  the session instead of being hidden behind ``max(0, age)``.
"""
import math
import time

SCHEMA_VERSION = 2
DROP_SCAN_STALE = 'scan_stale'
DROP_TF_MISSING = 'tf_missing'
DROP_FRAME_UNKNOWN = 'frame_unknown'
DROP_NO_SCAN = 'no_scan'
DROP_SESSION_CHANGED = 'session_changed'
DROP_CLOCK_JUMP = 'clock_jump'
#: A ROS clock that moved differently from the monotonic clock by more than this
#: (s) is a jump (NTP step, board time sync), not scheduling jitter.
DEFAULT_CLOCK_JUMP_S = 2.0


class VisualPairer:
    """Build one versioned visualization payload from a scan and TF."""

    def __init__(self, lookup, clock=None, scan_stale_s=1.0, attempts=4,
                 retry_delay_s=0.05, sleep=None, ros_clock=None,
                 clock_jump_s=DEFAULT_CLOCK_JUMP_S):
        if not callable(lookup):
            raise TypeError('lookup must be callable')
        self._lookup = lookup
        self._clock = clock or time.monotonic
        #: Current ROS time in seconds.  When absent, ages of ROS stamps fall
        #: back to the injected clock (the pre-plan-50 behaviour, kept so the
        #: existing unit tests stay meaningful); production always passes it.
        self._ros_clock = ros_clock
        self._sleep = sleep or time.sleep
        self.scan_stale_s = float(scan_stale_s)
        self.attempts = max(1, int(attempts))
        self.retry_delay_s = max(0.0, float(retry_delay_s))
        self.clock_jump_s = max(0.0, float(clock_jump_s))
        self.map_id = None
        self.map_revision = None
        self.session = None
        self._context_ready = False
        self._last_seq = None
        self._last_payload = None
        self._last_ros_now = None
        self._last_mono = None

    # -- clocks ---------------------------------------------------------
    def _ros_now(self):
        if self._ros_clock is None:
            return None
        try:
            value = float(self._ros_clock())
        except Exception:  # noqa: BLE001 - a missing clock is data
            return None
        if not math.isfinite(value) or value <= 0.0:
            return None
        return value

    def _clock_jumped(self, now, now_ros):
        """True when ROS time moved differently from the monotonic clock."""

        if now_ros is None:
            return False
        jumped = False
        if self._last_ros_now is not None and self._last_mono is not None:
            ros_delta = now_ros - self._last_ros_now
            mono_delta = now - self._last_mono
            jumped = abs(ros_delta - mono_delta) > self.clock_jump_s
        self._last_ros_now = now_ros
        self._last_mono = now
        return jumped

    def _stamp_age(self, stamp, now, now_ros):
        """``(age, domain)`` for one ROS header stamp; never a mixed clock."""

        if stamp is None:
            return None, 'unknown'
        try:
            value = float(stamp)
        except (TypeError, ValueError):
            return None, 'unknown'
        if not math.isfinite(value):
            return None, 'unknown'
        if now_ros is not None:
            return now_ros - value, 'ros'
        return now - value, 'monotonic'


    # -- session bookkeeping ------------------------------------------
    def reset(self, map_id=None, map_revision=None, session=None):
        """Drop the cached pair; used on map switch, reload and session change."""

        self.map_id = map_id
        self.map_revision = map_revision
        self.session = session
        self._context_ready = False
        self._last_seq = None
        self._last_payload = None

    def _context_changed(self, map_id, map_revision, session):
        return (map_id != self.map_id
                or map_revision != self.map_revision
                or session != self.session)

    # -- the pairing ---------------------------------------------------
    def pair(self, scan, map_id=None, map_revision=None, session=None,
             base_pose=None, now=None):
        """Return the payload dict; never raises for a missing transform."""

        now = self._clock() if now is None else float(now)
        now_ros = self._ros_now()
        payload = {
            'schema_version': SCHEMA_VERSION,
            'available': False,
            'drop_reason': None,
            'map_id': map_id,
            'map_revision': map_revision,
            'localization_session': session,
            'pairing': 'scan_stamp',
            'scan': None,
            'transform': None,
            'base': None,
            'tf_status': 'UNKNOWN',
            'clock': {
                'age_domain': 'ros' if now_ros is not None else 'monotonic',
                'ros_now': None if now_ros is None else round(now_ros, 6),
                'monotonic_now': round(now, 6),
            },
        }
        jumped = self._clock_jumped(now, now_ros)
        if jumped:
            # A clock step makes every cached stamp incomparable: drop the
            # session instead of drawing a wrong cloud or clamping the age.
            self.reset(map_id, map_revision, session)
            self._context_ready = True
            payload['drop_reason'] = DROP_CLOCK_JUMP
            payload['tf_status'] = 'CLOCK_JUMP'
            return payload
        changed = (self._context_ready
                   and self._context_changed(map_id, map_revision, session))
        if changed:
            self.reset(map_id, map_revision, session)
        elif not self._context_ready:
            self.reset(map_id, map_revision, session)
        self._context_ready = True
        if changed:
            payload['drop_reason'] = DROP_SESSION_CHANGED
            payload['tf_status'] = 'SESSION_CHANGED'
            return payload

        if scan is None:
            payload['drop_reason'] = payload['drop_reason'] or DROP_NO_SCAN
            return payload

        frame_id = scan.get('frame_id') or ''
        stamp = scan.get('stamp')
        received_at = scan.get('received_at')
        age = (now - received_at) if received_at is not None else None
        stamp_age, stamp_domain = self._stamp_age(stamp, now, now_ros)
        payload['scan'] = {
            'seq': scan.get('seq'),
            'stamp': stamp,
            'frame_id': frame_id,
            'age_s': None if age is None else round(float(age), 4),
            'ros_age_s': None if stamp_age is None else round(
                float(stamp_age), 4),
            'age_domain': 'monotonic',
            'stamp_age_domain': stamp_domain,
            'stride': scan.get('stride'),
        }
        if not frame_id or stamp is None:
            payload['drop_reason'] = payload['drop_reason'] or DROP_FRAME_UNKNOWN
            payload['tf_status'] = 'FRAME_UNKNOWN'
            return payload
        if age is not None and age > self.scan_stale_s:
            payload['drop_reason'] = DROP_SCAN_STALE
            payload['tf_status'] = 'SCAN_STALE'
            return payload

        transform = self._lookup_with_retry(frame_id, float(stamp))
        if transform is None:
            payload['drop_reason'] = payload['drop_reason'] or DROP_TF_MISSING
            payload['tf_status'] = 'MISSING'
            return payload

        transform_age, transform_domain = self._stamp_age(
            transform['stamp'], now, now_ros)
        payload['transform'] = {
            'stamp': transform['stamp'],
            'age_s': (None if transform_age is None
                      else round(float(transform_age), 4)),
            'age_domain': transform_domain,
            'scan_to_map': {'x': transform['x'], 'y': transform['y'],
                            'yaw': transform['yaw']},
        }
        payload['tf_status'] = 'OK'

        body = base_pose if base_pose is not None else self._lookup_block('base_footprint', float(stamp))
        if body is not None:
            body_age, body_domain = self._stamp_age(
                body.get('stamp'), now, now_ros)
            payload['base'] = {
                'x': body['x'], 'y': body['y'], 'yaw': body['yaw'],
                'stamp': body.get('stamp'),
                'age_s': (None if body_age is None
                          else round(float(body_age), 4)),
                'age_domain': body_domain,
            }

        payload['available'] = True
        self._last_seq = scan.get('seq')
        self._last_payload = payload
        return payload

    def _lookup_block(self, child, stamp):
        try:
            result = self._lookup(child, stamp)
        except Exception:  # noqa: BLE001 - a lookup failure is data, not a crash
            return None
        if not isinstance(result, dict):
            return None
        if 'stamp' not in result or 'yaw' not in result:
            return None
        return result

    def _lookup_with_retry(self, child, stamp):
        for attempt in range(self.attempts):
            result = self._lookup_block(child, stamp)
            if result is not None:
                return result
            if attempt + 1 < self.attempts and self.retry_delay_s:
                self._sleep(self.retry_delay_s)
        return None


def project_scan(ranges, angle_min, angle_increment, x, y, yaw,
                 range_min=0.0, range_max=float('inf'), step=1):
    """Project scan ranges into the map frame using the paired transform."""

    cos_yaw = math.cos(yaw)
    sin_yaw = math.sin(yaw)
    points = []
    index = 0
    for distance in ranges:
        if index % max(1, int(step)) == 0 and distance is not None:
            value = float(distance)
            if math.isfinite(value) and range_min <= value <= range_max:
                angle = angle_min + index * angle_increment
                lx = value * math.cos(angle)
                ly = value * math.sin(angle)
                points.append((x + cos_yaw * lx - sin_yaw * ly,
                               y + sin_yaw * lx + cos_yaw * ly))
        index += 1
    return points


def map_to_pixel(x, y, origin_x, origin_y, origin_yaw, resolution):
    """Map metres -> PGM pixel (column, row with row 0 at the bottom)."""

    dx = x - origin_x
    dy = y - origin_y
    cos_yaw = math.cos(-origin_yaw)
    sin_yaw = math.sin(-origin_yaw)
    local_x = cos_yaw * dx - sin_yaw * dy
    local_y = sin_yaw * dx + cos_yaw * dy
    column = local_x / resolution
    row = local_y / resolution
    return column, row


def pixel_to_map(column, row, origin_x, origin_y, origin_yaw, resolution):
    """PGM pixel (column, row from the bottom) -> map metres."""

    local_x = column * resolution
    local_y = row * resolution
    cos_yaw = math.cos(origin_yaw)
    sin_yaw = math.sin(origin_yaw)
    return (origin_x + cos_yaw * local_x - sin_yaw * local_y,
            origin_y + sin_yaw * local_x + cos_yaw * local_y)
