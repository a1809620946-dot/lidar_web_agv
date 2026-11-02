"""Validated, persistent settings and forward-only commissioning controller.

No ROS dependency: geometry, timing, and configuration are tested offline.
These settings apply only to the workbench's explicit debug docking action.
"""

import json
import math
import os
from pathlib import Path
import tempfile
import threading
import time


# default, minimum, maximum, UI step, label
FIELDS = {
    'marker_id': (582, 0, 1023, 1, '标签 ID（Original 字典）'),
    'marker_size': (.10, .03, .30, .001, '黑色外边长 m'),
    'target_distance': (.40, .15, 1.50, .005, '目标相机到标签距离 m'),
    'target_lateral': (0., -.15, .15, .001, '目标横向位置 m（右为正）'),
    'target_yaw_deg': (0., -20., 20., .5, '目标标签法线角度 °'),
    'distance_tolerance': (.02, .003, .08, .001, '距离容差 m'),
    'lateral_tolerance': (.02, .003, .08, .001, '横向容差 m'),
    'yaw_tolerance_deg': (3., .5, 10., .5, '角度容差 °'),
    'linear_gain': (.30, .05, 1., .05, '距离控制增益 1/s'),
    'angular_gain': (.50, .05, 3., .05, '横向转向增益 rad/(m·s)'),
    'max_linear': (.04, .005, .10, .005, '最大前进速度 m/s'),
    'max_angular': (.15, .02, .30, .01, '最大角速度 rad/s'),
    'stable_seconds': (1., .3, 5., .1, '达标保持时间 s'),
    'lost_timeout': (.30, .1, .5, .05, '标签失效停车时间 s'),
    'abort_timeout': (5., 1., 15., 1., '连续丢标退出时间 s'),
    'max_duration': (30., 5., 120., 1., '单次精停最长时间 s'),
    'front_stop_distance': (.30, .15, .60, .01, '雷达前方停车距离 m'),
}
DEFAULTS = {key: spec[0] for key, spec in FIELDS.items()}


def validate_config(value):
    if not isinstance(value, dict) or set(value) != set(FIELDS):
        raise ValueError('必须提交完整参数，且不能包含未知字段')
    result = {}
    for key, (_, minimum, maximum, _, label) in FIELDS.items():
        item = value[key]
        if (isinstance(item, bool) or not isinstance(item, (int, float))
                or not math.isfinite(item) or not minimum <= item <= maximum):
            raise ValueError(f'{label} 必须在 {minimum}～{maximum} 之间')
        if key == 'marker_id' and int(item) != item:
            raise ValueError('标签 ID 必须为整数')
        result[key] = int(item) if key == 'marker_id' else float(item)
    return result


class DockingSettings:
    def __init__(self, path=None):
        self.path = Path(path or Path.home() / 's100_data/docking_debug.json')
        self._lock = threading.Lock()
        self.config = dict(DEFAULTS)
        self.revision = 0
        self.error = ''
        self.last_request = ''
        if self.path.exists():
            try:
                self.config = validate_config(json.loads(self.path.read_text('utf-8')))
                self.revision = 1
            except (OSError, ValueError) as error:
                self.error = f'参数文件无效，请重新保存：{error}'

    def snapshot(self):
        with self._lock:
            return {'config': dict(self.config), 'revision': self.revision,
                    'error': self.error, 'last_request': self.last_request}

    def reject(self, request_id, message):
        with self._lock:
            self.last_request, self.error = request_id, message

    def save(self, config, request_id):
        config = validate_config(config)
        self.path.parent.mkdir(parents=True, exist_ok=True)
        temp_path = None
        try:
            with tempfile.NamedTemporaryFile(mode='w', encoding='utf-8',
                                             dir=self.path.parent, delete=False) as stream:
                temp_path = stream.name
                json.dump(config, stream, ensure_ascii=False, indent=2, allow_nan=False)
                stream.flush()
                os.fsync(stream.fileno())
            os.replace(temp_path, self.path)
        finally:
            if temp_path and os.path.exists(temp_path):
                os.unlink(temp_path)
        with self._lock:
            self.config = config
            self.revision += 1
            self.last_request, self.error = request_id, ''


def approach(config, distance, lateral, yaw):
    """Return (result, forward m/s, turn rad/s); never rotate at standstill.

    This is the existing lateral servo with bounded speed and stricter arrival
    checks, not a general trajectory planner. Yaw is an acceptance gate.
    """
    if not all(math.isfinite(v) for v in (distance, lateral, yaw)) or distance <= 0:
        return 'invalid', 0., 0.
    dz = distance - config['target_distance']
    dx = lateral - config['target_lateral']
    dyaw = (yaw - config['target_yaw_deg'] + 180.) % 360. - 180.
    if dz < -config['distance_tolerance']:
        return 'too_close', 0., 0.
    if (abs(dz) <= config['distance_tolerance']
            and abs(dx) <= config['lateral_tolerance']
            and abs(dyaw) <= config['yaw_tolerance_deg']):
        return 'settling', 0., 0.
    if dz <= config['distance_tolerance']:
        return 'alignment_required', 0., 0.
    if abs(dx) > .20 or abs(dyaw) > 25.:
        return 'outside_entry', 0., 0.
    v = min(config['max_linear'], config['linear_gain'] * dz)
    w = max(-config['max_angular'], min(config['max_angular'],
                                       -config['angular_gain'] * dx))
    return 'approaching', v, w


class DockingRun:
    """One run; only distinct fresh camera timestamps count toward arrival."""
    def __init__(self, config, now):
        self.config = dict(config)
        self.started = now
        self.last_valid = now
        self.last_stamp = None
        self.stable_since = None
        self.stable_frames = 0

    def step(self, sample, now, ready=True):
        c = self.config
        if now - self.last_valid > c['lost_timeout']:
            self.stable_since, self.stable_frames = None, 0
        if now - self.started > c['max_duration']:
            return 'timeout', 0., 0.
        if not ready or not sample or sample.get('age', float('inf')) > c['lost_timeout']:
            self.stable_since, self.stable_frames = None, 0
            return ('lost' if now - self.last_valid > c['abort_timeout']
                    else 'waiting'), 0., 0.
        result, v, w = approach(c, sample['distance'], sample['lateral'], sample['yaw_deg'])
        if result == 'invalid':
            self.stable_since, self.stable_frames = None, 0
            return ('lost' if now - self.last_valid > c['abort_timeout']
                    else 'waiting'), 0., 0.
        if sample['stamp'] != self.last_stamp:
            self.last_stamp = sample['stamp']
            self.last_valid = now
            if result == 'settling':
                if self.stable_since is None:
                    self.stable_since = now
                self.stable_frames += 1
                if self.stable_frames >= 3 and now - self.stable_since >= c['stable_seconds']:
                    return 'docked', 0., 0.
        if result != 'settling':
            self.stable_since, self.stable_frames = None, 0
        return result, v, w


class CameraPreview:
    """One bounded JPEG; requests lease capture for two seconds, no disk I/O."""
    def __init__(self, clock=time.monotonic):
        self.clock = clock
        self.lock = threading.Lock()
        self.until = 0.
        self.frame = None

    def update(self, data, source_age=0.):
        with self.lock:
            now = self.clock()
            if now > self.until or not 0 <= source_age <= 1.:
                return
            if 0 < len(data) <= 2 * 1024 * 1024:
                data = bytes(data)
                if data.startswith(b'\xff\xd8'):
                    self.frame = (data, now - source_age)

    def latest(self):
        with self.lock:
            now = self.clock()
            self.until = now + 2.
            if self.frame and now - self.frame[1] <= 1.:
                return self.frame[0]
        return None
