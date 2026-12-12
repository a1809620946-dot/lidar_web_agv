"""Time the existing Humble single-threaded dispatch without replacing its handler."""
import time
from rclpy.executors import SingleThreadedExecutor


class TimedExecutor(SingleThreadedExecutor):
    def __init__(self, timing):
        super().__init__()
        self.selected = None
        self.names = {}
        self.set_timing(timing)

    def set_timing(self, timing):
        # Keep the node, wait set and pending ROS futures on the same executor.
        self.timing = timing
        self.names.clear()
        self.selected = None
        if timing is None:
            self.spin_once = super().spin_once
            self.wait_for_ready_callbacks = super().wait_for_ready_callbacks
        else:
            self.__dict__.pop('spin_once', None)
            self.__dict__.pop('wait_for_ready_callbacks', None)

    def wait_for_ready_callbacks(self, *args, **kwargs):
        ready = super().wait_for_ready_callbacks(*args, **kwargs)
        handler, entity, _ = ready
        start, cpu = time.monotonic_ns(), time.thread_time_ns()
        name = self.names.get(entity)
        if name is None:
            callback = getattr(entity, 'callback', None)
            name = (getattr(entity, 'topic_name', None) or getattr(entity, 'srv_name', None)
                    or getattr(callback, '__qualname__', None) or type(entity).__name__)
            if entity is not None and len(self.names) < 256:
                self.names[entity] = name
        self.selected = (name, start, cpu)
        return ready

    def spin_once(self, timeout_sec=None):
        self.selected = None
        start, cpu = time.monotonic_ns(), time.thread_time_ns()
        try:
            super().spin_once(timeout_sec=timeout_sec)
        finally:
            end, end_cpu = time.monotonic_ns(), time.thread_time_ns()
            if self.selected:
                name, dispatched, dispatch_cpu = self.selected
                self.timing.spans.append(('executor_select', start, dispatched, dispatch_cpu-cpu))
                self.timing.spans.append((name, dispatched, end, end_cpu-dispatch_cpu))
            self.timing.spans.append(('spin_once', start, end, end_cpu-cpu))
