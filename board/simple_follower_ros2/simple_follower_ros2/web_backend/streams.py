"""Bounded, client-gated caches for the browser-only visual stream."""

import math
import threading
import time


# LSLidar N10Plus publishes 540 points per frame.  560 keeps stride=1 for the
# whole frame (ceil(540 / 560) == 1) and only decimates a denser sensor.
MAX_SCAN_POINTS = 560
SCAN_STALE_SECONDS = 1.0
# Nav2 AMCL only publishes /amcl_pose when the robot moves past its update
# thresholds (update_min_d / update_min_a).  A parked robot can therefore go
# quiet for a long time while its pose stays valid; 30 s keeps the last pose
# usable for calibration without hiding a genuinely lost filter.
POSE_STALE_SECONDS = 30.0


class ScanBuffer:
    """Thread-safe, single-frame scan cache for the browser-only data path."""

    def __init__(self, clock=None):
        self._clock = clock or time.monotonic
        self._lock = threading.Lock()
        self._clients = 0
        self._seq = 0
        self._frame = None

    def add_client(self):
        with self._lock:
            self._clients += 1

    def remove_client(self):
        with self._lock:
            self._clients = max(0, self._clients - 1)

    @property
    def client_count(self):
        with self._lock:
            return self._clients

    def update(self, message):
        with self._lock:
            if self._clients == 0:
                return

        source_count = len(message.ranges)
        stride = max(1, math.ceil(source_count / MAX_SCAN_POINTS))
        filtered_ranges = []
        for index in range(0, source_count, stride):
            distance = message.ranges[index]
            if (not math.isfinite(distance) or distance < message.range_min
                    or distance > message.range_max):
                filtered_ranges.append(None)
            else:
                filtered_ranges.append(round(float(distance), 4))

        stamp = message.header.stamp
        with self._lock:
            self._seq += 1
            self._frame = {
                'seq': self._seq,
                'received_at': self._clock(),
                'stamp': stamp.sec + stamp.nanosec / 1e9,
                'frame_id': message.header.frame_id or 'laser',
                'angle_min': float(message.angle_min),
                'angle_increment': float(message.angle_increment),
                'stride': stride,
                'range_min': float(message.range_min),
                'range_max': float(message.range_max),
                'ranges': tuple(filtered_ranges),
            }

    def latest(self):
        with self._lock:
            if (self._frame is None
                    or self._clock() - self._frame['received_at']
                    > SCAN_STALE_SECONDS):
                return None
            return dict(self._frame)


class PoseBuffer:
    """Latest AMCL pose only; no TF graph, history, or transform forwarding."""

    def __init__(self, clock=None):
        self._clock = clock or time.monotonic
        self._lock = threading.Lock()
        self._clients = 0
        self._seq = 0
        self._pose = None

    def add_client(self):
        with self._lock:
            self._clients += 1

    def remove_client(self):
        with self._lock:
            self._clients = max(0, self._clients - 1)

    @property
    def client_count(self):
        with self._lock:
            return self._clients

    def update(self, message):
        with self._lock:
            if self._clients == 0:
                return False
        orientation = message.pose.pose.orientation
        yaw = math.atan2(
            2.0 * (orientation.w * orientation.z
                   + orientation.x * orientation.y),
            1.0 - 2.0 * (orientation.y ** 2 + orientation.z ** 2),
        )
        position = message.pose.pose.position
        with self._lock:
            self._seq += 1
            self._pose = {
                'seq': self._seq,
                'received_at': self._clock(),
                'frame_id': message.header.frame_id or 'map',
                'x': round(float(position.x), 4),
                'y': round(float(position.y), 4),
                'yaw': round(yaw, 5),
            }
        return True

    def latest(self):
        with self._lock:
            if self._pose is None:
                return None
            pose = dict(self._pose)
        pose['stale'] = (
            self._clock() - pose['received_at'] > POSE_STALE_SECONDS)
        return pose


class MapBuffer:
    """Latest /map frame, serialized once and only while a client is attached."""

    def __init__(self):
        self._lock = threading.Lock()
        self._clients = 0
        self._seq = 0
        self._frame = None

    def add_client(self):
        with self._lock:
            if self._clients >= 1:
                return False
            self._clients += 1
            return True

    def remove_client(self):
        with self._lock:
            self._clients = max(0, self._clients - 1)

    def update(self, message):
        with self._lock:
            if self._clients == 0:
                return False
        data = getattr(message, 'data', None)
        if data is None:
            return False
        values = tuple(
            100 if int(value) > 50 else (0 if int(value) == 0 else -1)
            for value in data
        )
        with self._lock:
            self._seq += 1
            self._frame = {
                'seq': self._seq,
                'width': int(message.info.width),
                'height': int(message.info.height),
                'resolution': float(message.info.resolution),
                'origin_x': float(message.info.origin.position.x),
                'origin_y': float(message.info.origin.position.y),
                'data': values,
            }
        return True

    def latest(self):
        with self._lock:
            return dict(self._frame) if self._frame is not None else None
