"""Revisioned business status shared by the ROS and HTTP threads.

``server_time`` is a transport detail and must not force a WebSocket
broadcast.  The revision changes only when a business field changes, so the
status socket can push on revision and use a separate 1 Hz heartbeat.
"""

import math
import threading
import time


DEFAULT_STATUS = {
    'state': 'STARTING',
    'target_station': None,
    'marker_distance': 0.0,
    'marker_offset': 0.0,
    'marker_visible': False,
    'fine_marker_seen': False,
    'dock_stable_count': 0,
    'estop_active': False,
    'nav_available': False,
    'base_available': False,
    'lidar_available': False,
    'camera_available': False,
    'aruco_available': False,
    'imu_bias_ready': False,
    'imu_bias_fresh': False,
    'imu_data_fresh': False,
    'imu_freeze_ok': False,
    'imu_bias_state': None,
    'imu_bias_epoch': None,
    'mission_id': None,
    'map_available': False,
    'amcl_available': False,
    'cmd_vel_publishers': 0,
    'mode': 'IDLE',
    'profile': None,
    'profile_ready': False,
    'control_owner': None,
    'active_map_id': None,
    'active_map_revision': None,
    'pose_required': False,
    'pose_confirmed': False,
    'auth_enabled': False,
    'route_name': None,
    'route_phase': None,
    'route_index': 0,
    'route_point_count': 0,
    'route_active': False,
    'route_blocked': False,
    # S2: which route controller is active and what it last saw.
    'pilot': None,
    'map_save_state': 'idle',
    'map_save_name': None,
    'map_save_message': '',
    'map_saved_map_id': None,
    'map_saved_map_revision': None,
    'map_saved_at': 0.0,
    'slam_pose': None,
    'last_message': '服务启动中',
}

RESERVED_STATUS_KEYS = frozenset(('revision', 'server_time', 'battery_voltage_v'))
# The chassis publishes about every 0.6 s. Offline readings expire even if
# the controller stops updating the rest of the status.
BATTERY_MAX_AGE_S = 3.0


class SharedStatus:
    """Thread-safe status store with a monotonic business revision."""

    def __init__(self, initial=None, clock=None):
        self._clock = clock or time.time
        self._lock = threading.Lock()
        data = dict(DEFAULT_STATUS)
        if initial:
            data.update(self._business_fields(initial))
        self._data = data
        self._revision = 1
        self._battery_voltage = None
        self._battery_received = 0.0

    @staticmethod
    def _business_fields(data):
        if not isinstance(data, dict):
            raise TypeError('status update must be a dict')
        return {
            key: value
            for key, value in data.items()
            if key not in RESERVED_STATUS_KEYS
        }

    def update(self, data):
        """Merge business fields; return True only when the revision moved."""

        business = self._business_fields(data)
        with self._lock:
            merged = dict(self._data)
            merged.update(business)
            if merged == self._data:
                return False
            self._data = merged
            self._revision += 1
            return True

    def get(self):
        """Return a copy with the current revision and a fresh transport time."""

        with self._lock:
            if (self._battery_voltage is not None
                    and time.monotonic() - self._battery_received > BATTERY_MAX_AGE_S):
                self._battery_voltage = None
                self._revision += 1
            snapshot = dict(self._data)
            snapshot['battery_voltage_v'] = self._battery_voltage
            revision = self._revision
        snapshot['revision'] = revision
        snapshot['server_time'] = self._clock()
        return snapshot

    def update_battery_voltage(self, volts):
        value = round(volts, 3) if math.isfinite(volts) and volts > 0 else None
        with self._lock:
            if self._battery_voltage != value:
                self._battery_voltage = value
                self._revision += 1
            self._battery_received = time.monotonic()

    @property
    def revision(self):
        with self._lock:
            return self._revision
