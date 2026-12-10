"""Read-only ROS witness, isolated from the station's interpreter and executor."""
from collections import deque
import os
from pathlib import Path
import time

from .return_timing import atomic_json, RUNTIME, STREAMS, stamp_ns


def main():
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from nav_msgs.msg import Odometry
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from tf2_msgs.msg import TFMessage

    rclpy.init()
    runtime = Path(os.environ.get('S100_OBSERVER_RUNTIME', RUNTIME))
    node = rclpy.create_node('s100_return_timing_observer', enable_rosout=False,
                             start_parameter_services=False)
    rows = deque(maxlen=4096)
    boot = Path('/proc/sys/kernel/random/boot_id').read_text().strip()
    seq, overwritten = 0, 0
    start = time.monotonic_ns()

    def add(received, stream, stamp):
        nonlocal overwritten
        overwritten += len(rows) == rows.maxlen
        rows.append((received, stream, stamp_ns(stamp)))

    def tf(msg):
        received = time.monotonic_ns()
        for t in msg.transforms:
            edge = t.header.frame_id.lstrip('/') + '->' + t.child_frame_id.lstrip('/')
            if edge in STREAMS[:2]:
                add(received, edge, t.header.stamp)

    def odom(msg):
        add(time.monotonic_ns(), '/odom', msg.header.stamp)

    def flush():
        nonlocal seq, start, overwritten
        end = time.monotonic_ns()
        atomic_json(runtime / f'batch-{seq % 40:02d}.json',
                    dict(boot=boot, pid=os.getpid(), start=start, end=end,
                         overwritten=overwritten, rows=list(rows)))
        rows.clear()
        start, overwritten, seq = end, 0, seq + 1

    node.create_subscription(TFMessage, '/tf', tf,
                             QoSProfile(depth=24, reliability=ReliabilityPolicy.BEST_EFFORT))
    node.create_subscription(Odometry, '/odom', odom, QoSProfile(depth=10))
    node.create_timer(.5, flush)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
