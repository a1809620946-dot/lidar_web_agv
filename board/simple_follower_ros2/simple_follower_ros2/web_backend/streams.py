"""Bounded, client-gated caches for the browser-only visual stream."""

import math
import threading
import time

from simple_follower_ros2.web_backend.map_image import shades_png_base64


# LSLidar N10Plus publishes 540 points per frame.  560 keeps stride=1 for the
# whole frame (ceil(540 / 560) == 1) and only decimates a denser sensor.
MAX_SCAN_POINTS = 560
SCAN_STALE_SECONDS = 1.0
# Nav2 AMCL only publishes /amcl_pose when the robot moves past its update
# thresholds (update_min_d / update_min_a).  A parked robot can therefore go
# quiet for a long time while its pose stays valid; 30 s keeps the last pose
# usable for calibration without hiding a genuinely lost filter.
POSE_STALE_SECONDS = 30.0


def quaternion_yaw(orientation):
    """Yaw of a ROS quaternion, or 0.0 when the message has no orientation."""

    if orientation is None:
        return 0.0
    x = float(getattr(orientation, 'x', 0.0))
    y = float(getattr(orientation, 'y', 0.0))
    z = float(getattr(orientation, 'z', 0.0))
    w = float(getattr(orientation, 'w', 1.0))
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y ** 2 + z ** 2))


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
        yaw = quaternion_yaw(orientation)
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
        # ``age_s`` is what the pairing overlay shows next to the cloud: the
        # page must be able to say "this pose is 41 s old" instead of drawing
        # it as if it were current.
        age = self._clock() - pose['received_at']
        pose['age_s'] = round(max(0.0, age), 4)
        pose['stale'] = age > POSE_STALE_SECONDS
        return pose


class MapBuffer:
    """Latest /map grid, encoded to PNG lazily for the one allowed client.

    The grid is kept even with no client attached: /map is a latched
    (transient-local) topic, so a page that opens later would otherwise never
    see the current map until the next map update.  Only the PNG encode is
    gated by the client count and cached per sequence number.
    """

    def __init__(self):
        self._lock = threading.Lock()
        self._clients = 0
        self._seq = 0
        self._grid = None
        self._png_seq = 0
        self._png = ''
        self._png_scale = 1

    def add_client(self):
        with self._lock:
            if self._clients >= 1:
                return False
            self._clients += 1
            return True

    def remove_client(self):
        with self._lock:
            self._clients = max(0, self._clients - 1)

    @property
    def client_count(self):
        with self._lock:
            return self._clients

    def update(self, message):
        data = getattr(message, 'data', None)
        if data is None:
            return False
        width = int(message.info.width)
        height = int(message.info.height)
        if width <= 0 or height <= 0 or len(data) != width * height:
            return False
        shades = bytearray(len(data))
        for index, value in enumerate(data):
            number = int(value)
            if number > 50:
                shades[index] = 0
            elif number == 0:
                shades[index] = 254
            else:
                shades[index] = 205
        with self._lock:
            self._seq += 1
            self._grid = {
                'seq': self._seq,
                'width': width,
                'height': height,
                'resolution': float(message.info.resolution),
                'origin_x': float(message.info.origin.position.x),
                'origin_y': float(message.info.origin.position.y),
                # The map frame itself can be rotated against the image axes
                # (``origin.orientation``); the paired projection needs it, so
                # it is published next to origin_x/origin_y instead of being
                # assumed to be zero.
                'origin_yaw': quaternion_yaw(
                    getattr(message.info.origin, 'orientation', None)),
                'shades': bytes(shades),
            }
            self._png_seq = 0
        return True

    def snapshot(self):
        """Metadata plus the raw shade rows, for tests and diagnostics."""
        with self._lock:
            return dict(self._grid) if self._grid is not None else None

    def latest(self):
        """Metadata plus a PNG (base64) of the newest grid, encoded on demand."""
        with self._lock:
            grid = dict(self._grid) if self._grid is not None else None
            if grid is None:
                return None
            if self._png_seq == grid['seq']:
                grid['png'] = self._png
                grid['scale'] = self._png_scale
                grid.pop('shades', None)
                return grid
            png_seq = grid['seq']
        try:
            png, scale = shades_png_base64(
                grid.pop('shades'), grid['width'], grid['height'])
        except Exception:
            png, scale = '', 1
        with self._lock:
            if self._png_seq != png_seq:
                self._png = png
                self._png_scale = scale
                self._png_seq = png_seq
        grid['png'] = png
        grid['scale'] = scale
        return grid
