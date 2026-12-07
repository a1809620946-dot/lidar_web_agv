"""Generation guard for asynchronous navigation callbacks."""

import threading


class GenerationCounter:
    """Issue monotonically increasing tokens and reject stale callbacks."""

    def __init__(self):
        self._lock = threading.Lock()
        self._value = 0

    @property
    def value(self):
        with self._lock:
            return self._value

    def issue(self):
        with self._lock:
            self._value += 1
            return self._value

    def invalidate(self):
        return self.issue()

    def is_current(self, generation):
        if isinstance(generation, bool) or not isinstance(generation, int):
            return False
        with self._lock:
            return generation == self._value

// plan54 identity probe
