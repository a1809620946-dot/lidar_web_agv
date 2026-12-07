"""Fresh-localization gate after map activation.

A stale AMCL pose must not unlock motion.  The gate is satisfied only by an
``/amcl_pose`` update that arrives after both the map activation and the new
``/initialpose`` command.
"""

import threading
import time


class PoseGate:
    def __init__(self, clock=None, freshness_seconds=2.0):
        self._clock = clock or time.monotonic
        self._freshness = float(freshness_seconds)
        self._lock = threading.Lock()
        self._required = False
        self._confirmed = False
        self._map_id = None
        self._map_revision = None
        self._required_at = 0.0
        self._sent_at = 0.0

    def require(self, map_id, map_revision, now=None):
        timestamp = self._clock() if now is None else float(now)
        with self._lock:
            self._required = True
            self._confirmed = False
            self._map_id = map_id
            self._map_revision = int(map_revision)
            self._required_at = timestamp
            self._sent_at = 0.0

    def mark_sent(self, now=None):
        timestamp = self._clock() if now is None else float(now)
        with self._lock:
            self._sent_at = timestamp
            self._confirmed = False

    def observe(self, amcl_fresh, now=None):
        with self._lock:
            if (self._required and not self._confirmed
                    and amcl_fresh
                    and self._sent_at >= self._required_at):
                self._confirmed = True
            return self._confirmed

    def clear(self):
        with self._lock:
            self._required = False
            self._confirmed = False
            self._map_id = None
            self._map_revision = None
            self._required_at = 0.0
            self._sent_at = 0.0

    @property
    def confirmed(self):
        with self._lock:
            return self._confirmed

    @property
    def required(self):
        with self._lock:
            return self._required

    def snapshot(self):
        with self._lock:
            return {
                'pose_required': self._required,
                'pose_confirmed': self._confirmed,
                'pose_map_id': self._map_id,
                'pose_map_revision': self._map_revision,
                'pose_required_at': self._required_at,
                'pose_sent_at': self._sent_at,
            }
