"""Bounded latest-frame cache for the optional camera stream service."""

import threading
import time


MAX_FRAME_BYTES = 2 * 1024 * 1024


class FrameBuffer:
    def __init__(self, max_clients=2, clock=None):
        self._lock = threading.Lock()
        self._max_clients = int(max_clients)
        self._clients = 0
        self._seq = 0
        self._frame = None
        self._clock = clock or time.monotonic

    def add_client(self):
        with self._lock:
            if self._clients >= self._max_clients:
                return False
            self._clients += 1
            return True

    def remove_client(self):
        with self._lock:
            self._clients = max(0, self._clients - 1)

    def update(self, data):
        if not isinstance(data, (bytes, bytearray)) or not data:
            return False
        if len(data) > MAX_FRAME_BYTES:
            return False
        with self._lock:
            if self._clients == 0:
                return False
            self._seq += 1
            self._frame = {
                'seq': self._seq,
                'data': bytes(data),
                'received_at': self._clock(),
            }
            return True

    def latest(self, after_seq=None):
        with self._lock:
            if self._frame is None:
                return None
            if after_seq is not None and self._seq <= after_seq:
                return None
            return dict(self._frame)

    @property
    def clients(self):
        with self._lock:
            return self._clients

    @property
    def seq(self):
        with self._lock:
            return self._seq
