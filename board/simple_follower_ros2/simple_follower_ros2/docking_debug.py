"""Validated, persistent settings and forward-only commissioning controller.

No ROS dependency: geometry, timing, configuration and the entry evaluation
are tested offline.  These settings apply only to the workbench's explicit
debug docking action; nothing here publishes a velocity.

Schema 2 splits the old single set of thresholds into five groups:

* marker  - tag identity/size and the measured camera mounting offset;
* entry   - the 1 m start range, lateral/yaw admission and stability time;
* approach- speed, gains, near-end speed and final zone;
* final   - target pose, arrival tolerance and hold time;
* safety  - stale/abort timeouts, radar distance and field-of-view margin.

The 17-field schema-1 file is migrated on load, never silently clamped: a
value that is now out of range is kept verbatim and blocks motion until a
human re-saves it (plan 3.3).
"""

import hashlib
import json
import math
import os
import statistics
from collections import deque
from pathlib import Path
import tempfile
import threading
import time
from typing import NamedTuple

from simple_follower_ros2 import docking_geometry as geometry
from simple_follower_ros2 import docking_legacy_servo
from simple_follower_ros2 import docking_pose_control
from simple_follower_ros2.navigation_controller import (
    FAIL_BEHIND, FAIL_CORRIDOR, FAIL_INVALID, FAIL_PAST_GOAL, SegmentConfig, track_segment,
)
from simple_follower_ros2.path_guidance import GuidanceParams


SCHEMA_VERSION = 2
MIN_STABLE_FRAMES = 5
UNVALIDATED_MIN_Z = 0.15
PROGRESS_WINDOW_SECONDS = 3.0
DISTINCT_FRAMES_FOR_ARRIVAL = 3
ORIENTATION_HOLD_SECONDS = .20
ORIENTATION_HOLD_COOLDOWN = .30
ORIENTATION_HOLD_MAX_JUMP_DEG = 6.
ORIENTATION_HOLD_MAX_POSITION_SHIFT = .01
LINE_REACQUIRE_WINDOW_S = .6
STOPPED_RANGE_WINDOW = 5
STOPPED_RANGE_JITTER = .001
APPROACH_DECELERATION_ZONE = .10

#: Plan 2026-11-16 limited rollback: the forward-approach strategy identity is
#: fixed when the run is created and never switched while a run is active.
#: Production uses the restored early proportional servo.  The cubic
#: terminal-pose controller (``terminal_pose_cubic_v1``) stays in this module
#: unchanged as the source of the undo candidate and is only reachable by an
#: explicit construction argument, never by a saved setting, a task field or a
#: running-run failover.
FORWARD_STRATEGY = docking_legacy_servo.POLICY
LINE_STRATEGY = 'line_v2'
LINE_MAX_ENTRY_OFFSET = .05
LINE_MAX_ENTRY_ANGLE = math.radians(10.)
LINE_CORRIDOR_M = .05
LINE_OVERRUN_M = .03
LINE_BRAKE = GuidanceParams()


def _guard_distance(sample):
    """A positive tape correction must never extend braking or travel limits."""
    return min(sample['distance'], sample.get('raw_distance', sample['distance']))


def line_entry_metrics(sample, config):
    """The two checks for creating a V2 approach line from this observation."""
    lateral = sample['lateral'] - config['target_lateral']
    remaining = sample['distance'] - config['target_distance']
    correction = math.atan2(-lateral, remaining)
    lateral_limit = float(config.get(
        'line_entry_lateral_limit_m', LINE_MAX_ENTRY_OFFSET))
    return {
        'lateral_error_m': lateral, 'lateral_limit_m': lateral_limit,
        'correction_rad': correction, 'correction_limit_rad': LINE_MAX_ENTRY_ANGLE,
        'lateral_exceeded': abs(lateral) > lateral_limit,
        'correction_exceeded': abs(correction) > LINE_MAX_ENTRY_ANGLE,
    }


def _line_limit_detail(label, measured, limit, scale, unit):
    return (f'{label} {abs(measured) * scale:.2f} {unit}'
            f'（上限 {limit * scale:.2f} {unit}）')

#: Plan 112 S2+S3 (plan 111 section 3.5 / H03): a planning failure before the
#: target distance band first stops the chassis and re-evaluates while stopped
#: instead of ending the run on one frame.  These are provisional experiment
#: bounds, not field measurements: 2 windows, <= 2.0 s of cumulative
#: re-evaluation, resumable expanded-search slices, and only with valid fresh
#: stationary odometry (H04: missing motion feedback is never treated as
#: "stopped").  Every window counts against the unchanged task
#: ``max_duration`` / ``lost_timeout`` / ``abort_timeout``.
REVALIDATE_BUDGET_SECONDS = 2.0
REVALIDATE_MAX_WINDOWS = 2
REVALIDATE_MOTION_MAX_AGE = 0.1
REVALIDATE_LINEAR_LIMIT = 0.001
REVALIDATE_ANGULAR_LIMIT = 0.003
#: One control tick may spend at most this much on the resumable expanded
#: search while stopped (plan 112 G2: a 231-candidate layer costs ~60 ms on the
#: RDK X5, so the search is sliced instead of blocking the 50 ms tick).
REVALIDATE_SEARCH_SLICE_SECONDS = 0.004

GROUPS = (
    ('marker', '标签与标定'),
    ('entry', '启动范围'),
    ('approach', '接近控制'),
    ('line_v2', '精停 V2 动力控制'),
    ('final', '最终停靠'),
    ('safety', '保护与停止'),
)


class FieldSpec(NamedTuple):
    default: float
    minimum: float
    maximum: float
    step: float
    label: str
    group: str
    unit: str


# default, minimum, maximum, UI step, label, group, unit
FIELDS = {
    'marker_id': FieldSpec(
        582, 0, 1023, 1, '标签 ID（Original 字典）', 'marker', ''),
    'marker_size': FieldSpec(
        .10, .03, .30, .001, '黑色外边长', 'marker', 'm'),
    'camera_offset_x': FieldSpec(
        0., -.30, .30, .005, '相机相对车体轴线右偏', 'marker', 'm'),
    'camera_offset_yaw_deg': FieldSpec(
        0., -15., 15., .5, '相机轴线相对车体右偏', 'marker', '°'),

    'entry_max_range': FieldSpec(
        1.00, .20, 1.20, .01, '最远启动距离 ρ（相机→标签）', 'entry', 'm'),
    'entry_max_lateral': FieldSpec(
        .20, .02, .30, .005, '最大入口横向偏差', 'entry', 'm'),
    'entry_max_yaw_deg': FieldSpec(
        25., 5., 30., .5, '最大入口姿态偏差', 'entry', '°'),
    'entry_stable_seconds': FieldSpec(
        .5, .3, 2., .1, '入口稳定时长', 'entry', 's'),

    'linear_gain': FieldSpec(
        .30, .05, 1., .05, '距离控制增益', 'approach', '1/s'),
    'angular_gain': FieldSpec(
        .50, .05, 3., .05, '横向转向增益', 'approach', 'rad/(m·s)'),
    'max_linear': FieldSpec(
        .04, .005, .04, .005, '接近最高速度', 'approach', 'm/s'),
    'max_angular': FieldSpec(
        .15, .02, .15, .01, '最高角速度', 'approach', 'rad/s'),
    'final_max_linear': FieldSpec(
        .01, .005, .02, .001, '近端最高速度', 'approach', 'm/s'),
    'min_linear': FieldSpec(
        .005, .005, .02, .001, '最低有效前进速度', 'approach', 'm/s'),
    'final_zone': FieldSpec(
        .15, .05, .30, .01, '近端范围', 'approach', 'm'),
    'v2_far_speed': FieldSpec(
        .04, .005, .20, .005, 'V2 远段限速', 'line_v2', 'm/s'),
    'v2_near_speed': FieldSpec(
        .01, .005, .04, .001, 'V2 近段限速', 'line_v2', 'm/s'),
    'v2_near_distance': FieldSpec(
        .20, .05, .60, .01, '距目标剩余多少时进入近段', 'line_v2', 'm'),
    'v2_return_speed': FieldSpec(
        .03, .005, .20, .005, 'V2 直线返航速度', 'line_v2', 'm/s'),
    'line_entry_lateral_limit_m': FieldSpec(
        .05, .03, .10, .005, '精停直线入口最大横差', 'line_v2', 'm'),

    'target_distance': FieldSpec(
        .40, .05, .90, .001, '最终轴向距离 z（相机→标签平面）', 'final', 'm'),
    'target_lateral': FieldSpec(
        0., -.15, .15, .0001, '目标横向位置（右为正）', 'final', 'm'),
    'target_yaw_deg': FieldSpec(
        0., -20., 20., .5, '目标标签法线角度', 'final', '°'),
    'target_gap': FieldSpec(
        0., 0., .30, .005, '目标传送带间隙（0=按距离）', 'final', 'm'),
    'distance_tolerance': FieldSpec(
        .02, .003, .08, .001, '距离容差', 'final', 'm'),
    'lateral_tolerance': FieldSpec(
        .02, .003, .08, .001, '横向容差', 'final', 'm'),
    'yaw_tolerance_deg': FieldSpec(
        3., .5, 10., .5, '角度容差', 'final', '°'),
    'stable_seconds': FieldSpec(
        1., .3, 5., .1, '达标保持时间', 'final', 's'),

    'lost_timeout': FieldSpec(
        .30, .10, .30, .05, '观测过期停车', 'safety', 's'),
    'abort_timeout': FieldSpec(
        5., 1., 15., 1., '连续丢标退出', 'safety', 's'),
    'max_duration': FieldSpec(
        30., 5., 120., 1., '单次精停最长时间', 'safety', 's'),
    'front_stop_distance': FieldSpec(
        .30, .15, .60, .01, '雷达前方停车距离', 'safety', 'm'),
    'fov_margin': FieldSpec(
        .05, .03, .15, .005, '标签四角距画面边缘', 'safety', '比例'),
    'centering_band': FieldSpec(
        .05, .02, .10, .005, '水平居中带', 'safety', '比例'),
}
DEFAULTS = {key: spec.default for key, spec in FIELDS.items()}
LINE_FIELDS = frozenset(
    key for key, spec in FIELDS.items() if spec.group == 'line_v2')

LEGACY_KEYS = frozenset((
    'marker_id', 'marker_size', 'target_distance', 'target_lateral',
    'target_yaw_deg', 'distance_tolerance', 'lateral_tolerance',
    'yaw_tolerance_deg', 'linear_gain', 'angular_gain', 'max_linear',
    'max_angular', 'stable_seconds', 'lost_timeout', 'abort_timeout',
    'max_duration', 'front_stop_distance',
))

ENTRY_CODES = frozenset((
    'CONFIG_INVALID', 'TARGET_NOT_SEEN', 'OBSERVATION_STALE',
    'ENTRY_RANGE_EXCEEDED', 'ENTRY_LATERAL_EXCEEDED',
    'ENTRY_YAW_EXCEEDED', 'ENTRY_FOV_MARGIN', 'ENTRY_UNSTABLE',
    'TARGET_NEAR_UNVALIDATED', 'TARGET_GAP_UNCALIBRATED',
))


def validate_entry_yaw_limit(value):
    spec = FIELDS['entry_max_yaw_deg']
    if (type(value) not in (float, int) or not math.isfinite(value)
            or not spec.minimum <= value <= spec.maximum):
        raise ValueError(f'正式任务入口姿态门限必须在 {spec.minimum:g}–{spec.maximum:g}°')


def config_hash(config):
    """Stable identity of the saved parameters used by a run."""
    payload = json.dumps(config, sort_keys=True, separators=(',', ':'),
                         allow_nan=False)
    return hashlib.sha256(payload.encode('utf-8')).hexdigest()[:16]


def calibration_config_hash(config):
    return config_hash({key: value for key, value in config.items()
                        if key not in LINE_FIELDS})


def migrate_config(value):
    """Return ``(config, migrated)`` for a schema-1 or schema-2 payload.

    Schema-1 submissions only get the new fields filled with explicit
    defaults; every supplied legacy value is preserved as-is.  Range and
    cross-field validation happens separately so a migrated out-of-range
    value can be reported instead of silently clamped.
    """

    if not isinstance(value, dict):
        raise ValueError('参数必须为对象')
    keys = set(value)
    if keys in (set(FIELDS) - {'v2_return_speed'},
                set(FIELDS) - {'line_entry_lateral_limit_m'},
                set(FIELDS) - {'v2_return_speed', 'min_linear'},
                set(FIELDS) - {'v2_return_speed',
                               'line_entry_lateral_limit_m'},
                set(FIELDS) - {'v2_return_speed',
                               'line_entry_lateral_limit_m', 'min_linear'}):
        migrated = dict(value)
        migrated.setdefault('v2_return_speed', DEFAULTS['v2_return_speed'])
        migrated.setdefault(
            'line_entry_lateral_limit_m',
            DEFAULTS['line_entry_lateral_limit_m'])
        config, _ = migrate_config(migrated)
        return config, True
    if keys in (set(FIELDS) - LINE_FIELDS,
                set(FIELDS) - LINE_FIELDS - {'min_linear'},
                (set(FIELDS) - LINE_FIELDS)
                | {'line_entry_lateral_limit_m'},
                (set(FIELDS) - LINE_FIELDS - {'min_linear'})
                | {'line_entry_lateral_limit_m'},
                set(FIELDS) - LINE_FIELDS - {'line_entry_lateral_limit_m'},
                set(FIELDS) - LINE_FIELDS - {'line_entry_lateral_limit_m',
                                             'min_linear'}):
        value = {**value, 'v2_far_speed': value['max_linear'],
                 'v2_near_speed': value['final_max_linear'], 'v2_near_distance': .20,
                 'v2_return_speed': DEFAULTS['v2_return_speed'],
                 'line_entry_lateral_limit_m': DEFAULTS[
                     'line_entry_lateral_limit_m']}
        config, _migrated = migrate_config(value)
        return config, True
    if keys == set(FIELDS):
        return {key: value[key] for key in FIELDS}, False
    if keys == set(FIELDS) - {'min_linear'}:
        return {**value, 'min_linear': .005}, True
    if keys == set(FIELDS) - {'line_entry_lateral_limit_m', 'min_linear'}:
        return {**value,
                'line_entry_lateral_limit_m': DEFAULTS[
                    'line_entry_lateral_limit_m'],
                'min_linear': .005}, True
    if keys == LEGACY_KEYS:
        merged = dict(DEFAULTS)
        merged.update({key: value[key] for key in LEGACY_KEYS})
        merged['final_max_linear'] = min(
            merged['final_max_linear'], merged['max_linear'])
        return merged, True
    unknown = sorted(keys - set(FIELDS))
    missing = sorted(set(FIELDS) - keys)
    raise ValueError(
        '必须提交完整参数，且不能包含未知字段'
        + (f'；未知: {", ".join(unknown)}' if unknown else '')
        + (f'；缺少: {", ".join(missing)}' if missing else ''))


def range_problems(config):
    """Every out-of-range/non-finite field, without modifying the value."""

    problems = []
    if not isinstance(config, dict):
        return [{'field': '', 'message': '参数必须为对象'}]
    for key, spec in FIELDS.items():
        if key not in config:
            problems.append({'field': key, 'message': f'缺少 {spec.label}'})
            continue
        item = config[key]
        if (isinstance(item, bool) or not isinstance(item, (int, float))
                or not math.isfinite(item)):
            problems.append({'field': key,
                             'message': f'{spec.label} 必须是有限数值'})
            continue
        if not spec.minimum <= item <= spec.maximum:
            problems.append({
                'field': key,
                'message': (f'{spec.label} = {item:g} 超出当前允许范围 '
                            f'{spec.minimum:g}～{spec.maximum:g} '
                            f'{spec.unit}')})
        if key == 'marker_id' and int(item) != item:
            problems.append({'field': key,
                             'message': '标签 ID 必须为整数'})
    return problems


def _relationships(config):
    problems = []
    target_range = geometry.range_of(config['target_distance'],
                                     config['target_lateral'])
    if target_range >= config['entry_max_range']:
        problems.append({
            'field': 'target_distance',
            'message': (f'目标姿态距离 ρ={target_range:.3f} m 必须小于启动'
                        f'距离 {config["entry_max_range"]:.2f} m')})
    if abs(config['target_lateral']) > config['entry_max_lateral']:
        problems.append({
            'field': 'target_lateral',
            'message': '目标横向位置超出最大入口横向偏差'})
    if abs(config['target_yaw_deg']) > config['entry_max_yaw_deg']:
        problems.append({
            'field': 'target_yaw_deg',
            'message': '目标姿态角度超出最大入口姿态偏差'})
    if config['final_max_linear'] > config['max_linear']:
        problems.append({
            'field': 'final_max_linear',
            'message': '近端最高速度不能大于接近最高速度'})
    if config['v2_near_speed'] > config['v2_far_speed']:
        problems.append({'field': 'v2_near_speed',
                         'message': 'V2 近段限速不能大于远段限速'})
    if config['min_linear'] > min(config['max_linear'], config['final_max_linear']):
        problems.append({'field': 'min_linear',
                         'message': '最低有效前进速度不能超过接近或近端最高速度'})
    if config['final_zone'] > config['target_distance']:
        problems.append({
            'field': 'final_zone',
            'message': '近端范围不能大于目标轴向距离'})
    if config['distance_tolerance'] >= config['target_distance']:
        problems.append({
            'field': 'distance_tolerance',
            'message': '距离容差必须小于目标轴向距离'})
    if config['target_gap'] > 0 and config['target_gap'] < .005:
        problems.append({
            'field': 'target_gap',
            'message': '目标间隙为 0 表示按距离控制，或至少填写 5 mm'})
    return problems


def config_problems(config):
    """All blocking configuration problems (range first, then relations)."""

    problems = range_problems(config)
    if problems:
        return problems
    return _relationships(config)


def validate_config(value):
    """Strict schema-2 validation; raises ``ValueError`` on any problem."""

    config, _migrated = migrate_config(value)
    problems = config_problems(config)
    if problems:
        raise ValueError(problems[0]['message'])
    result = {}
    for key in FIELDS:
        result[key] = (int(config[key]) if key == 'marker_id'
                       else float(config[key]))
    return result


def _blocker(code, message, field='', measured=None, limit=None, unit='',
             excess=None):
    entry = {'code': code, 'field': field, 'message': message}
    if measured is not None:
        entry['measured'] = round(float(measured), 4)
    if limit is not None:
        entry['limit'] = round(float(limit), 4)
    if excess is not None:
        entry['excess'] = round(float(excess), 4)
    if unit:
        entry['unit'] = unit
    return entry


def _wrap_deg(value):
    return (value + 180.) % 360. - 180.


def manual_near_entry(evaluation):
    blockers = evaluation.get('blockers', ())
    if (len(blockers) != 1 or blockers[0].get('code') != 'TARGET_NEAR_UNVALIDATED'
            or blockers[0].get('manual_near_override') is not True):
        return evaluation
    warning = {**blockers[0], 'code': 'MANUAL_NEAR_OVERRIDE',
               'message': '本次手动调试允许未标定的近距目标'}
    return {**evaluation, 'can_start': True, 'code': 'READY', 'blockers': [],
            'warnings': [*evaluation.get('warnings', ()), warning]}


def evaluate_docking_entry(config, observation=None, health=None,
                           geometry_info=None, stable=True, revision=0,
                           now=None, *, require_entry_yaw=True, entry_yaw_limit_deg=None):
    """One verdict shared by the web page, the API and the control thread.

    ``health`` supplies equipment blockers the pure geometry cannot see::

        {'blockers': [{'code': ..., 'field': ..., 'message': ...}],
         'warnings': [{'code': ..., 'message': ...}]}

    ``geometry_info`` optionally carries the resolved target and calibration::

        {'target_z': ..., 'validated_min_z': ..., 'calibration_valid': bool,
         'intrinsics': {...}, 'width': ..., 'height': ...}

    The page may only *display* this result; the control thread re-evaluates
    with the observation that exists when the first non-zero command is due
    (plan 4, V05).
    """

    geometry_info = geometry_info or {}
    health = health or {}
    blockers = []
    warnings = []
    checks = []

    problems = config_problems(config)
    normalized = dict(DEFAULTS)
    if isinstance(config, dict):
        for key in FIELDS:
            value = config.get(key)
            if (not isinstance(value, bool)
                    and isinstance(value, (int, float))
                    and math.isfinite(value)):
                normalized[key] = value
    if problems:
        message = problems[0]['message']
        blockers.append(_blocker('CONFIG_INVALID', message,
                                 problems[0].get('field', 'config')))
        checks.append({'code': 'CONFIG_INVALID', 'ok': False,
                       'message': message})
    config_ok = not problems

    blockers.extend(health.get('blockers') or ())
    warnings.extend(health.get('warnings') or ())

    observation_stamp = ''
    observed_at = None
    if not observation:
        blockers.append(_blocker(
            'TARGET_NOT_SEEN', '未看到新鲜的目标标签', 'marker_id'))
        checks.append({'code': 'TARGET_NOT_SEEN', 'ok': False,
                       'message': '未看到新鲜的目标标签'})
    else:
        observed_at = observation.get('received')
        observation_stamp = str(observation.get('stamp', ''))
        age = float(observation.get('age', float('inf')))
        if age > normalized['lost_timeout']:
            blockers.append(_blocker(
                'OBSERVATION_STALE',
                f'标签观测已过期 {age * 1000:.0f} ms，'
                f'超过 {normalized["lost_timeout"] * 1000:.0f} ms',
                'lost_timeout', measured=age,
                limit=normalized['lost_timeout'], unit='s'))
        else:
            checks.append({'code': 'OBSERVATION_FRESH', 'ok': True,
                           'message': f'观测新鲜 {age * 1000:.0f} ms'})
            # The formal mission override applies only to the relative-yaw entry check.
            if entry_yaw_limit_deg is not None:
                normalized['entry_max_yaw_deg'] = entry_yaw_limit_deg
            _entry_checks(normalized, observation, geometry_info,
                          blockers, warnings, checks, require_entry_yaw)

    if stable:
        checks.append({'code': 'ENTRY_STABLE', 'ok': True,
                       'message': '入口保持稳定'})
    elif observation:
        blockers.append(_blocker(
            'ENTRY_UNSTABLE',
            f'需要连续稳定观测 {normalized["entry_stable_seconds"]:.1f} s '
            f'且至少 {MIN_STABLE_FRAMES} 个不同时间戳',
            'entry_stable_seconds'))
        checks.append({'code': 'ENTRY_UNSTABLE', 'ok': False,
                       'message': '入口观测尚不稳定'})

    if config_ok:
        _target_checks(normalized, geometry_info, blockers, warnings, checks)

    can_start = not blockers
    if can_start:
        code = 'READY'
    elif blockers:
        code = blockers[0]['code']
    else:  # pragma: no cover - defensive, can_start implies no blockers
        code = 'NOT_READY'
    return {
        'can_start': can_start,
        'code': code,
        'blockers': blockers,
        'warnings': warnings,
        'checks': checks,
        'config_revision': revision,
        'observed_at_mono': observed_at,
        'observation_stamp': observation_stamp,
        'evaluated_at': time.time() if now is None else now,
    }


def _entry_checks(config, observation, geometry_info, blockers, warnings,
                  checks, require_entry_yaw):
    distance = float(observation.get('distance', 0.0))
    lateral = float(observation.get('lateral', 0.0))
    yaw = float(observation.get('yaw_deg', 0.0))
    rho = geometry.range_of(distance, lateral)
    if not math.isfinite(rho):
        blockers.append(_blocker('OBSERVATION_INVALID', '观测数值无效',
                                 'distance'))
        return
    if rho > config['entry_max_range']:
        blockers.append(_blocker(
            'ENTRY_RANGE_EXCEEDED',
            f'启动距离 ρ={rho:.3f} m 超过 {config["entry_max_range"]:.2f} m',
            'entry_max_range', measured=rho,
            limit=config['entry_max_range'], unit='m',
            excess=rho - config['entry_max_range']))
    else:
        checks.append({'code': 'ENTRY_RANGE', 'ok': True,
                       'message': f'ρ={rho:.3f} m ≤ '
                                  f'{config["entry_max_range"]:.2f} m'})
    if abs(lateral) > config['entry_max_lateral']:
        blockers.append(_blocker(
            'ENTRY_LATERAL_EXCEEDED',
            f'横向偏差 {lateral:+.3f} m 超出 ±'
            f'{config["entry_max_lateral"]:.3f} m',
            'entry_max_lateral', measured=lateral,
            limit=config['entry_max_lateral'], unit='m',
            excess=abs(lateral) - config['entry_max_lateral']))
    else:
        checks.append({'code': 'ENTRY_LATERAL', 'ok': True,
                       'message': f'横向 {lateral:+.3f} m'})
    yaw = _wrap_deg(yaw - config['target_yaw_deg'])
    if abs(yaw) > config['entry_max_yaw_deg']:
        issues = blockers if require_entry_yaw else warnings
        issues.append(_blocker(
            'ENTRY_YAW_EXCEEDED' if require_entry_yaw else 'DEBUG_ENTRY_YAW',
            f'相对目标姿态偏差 {yaw:+.1f}°，超过正式任务入口限制 ±'
            f'{config["entry_max_yaw_deg"]:.1f}°',
            'entry_max_yaw_deg', measured=yaw,
            limit=config['entry_max_yaw_deg'], unit='°',
            excess=abs(yaw) - config['entry_max_yaw_deg']))
    else:
        checks.append({'code': 'ENTRY_YAW', 'ok': True,
                       'message': f'相对目标姿态偏差 {yaw:+.1f}°'})

    corners = observation.get('corners')
    margin = observation.get('margin')
    if margin is None and corners:
        width = geometry_info.get('width')
        height = geometry_info.get('height')
        margin = geometry.fov_margin(corners, width, height)
    if margin is None:
        warnings.append({'code': 'NO_CORNERS',
                         'message': '缺少角点/内参，无法叠加与检查视野余量'})
    elif margin < config['fov_margin']:
        blockers.append(_blocker(
            'ENTRY_FOV_MARGIN',
            f'标签四角距画面边缘仅 {margin * 100:.1f}%，'
            f'低于 {config["fov_margin"] * 100:.0f}%',
            'fov_margin', measured=margin,
            limit=config['fov_margin'], unit='比例'))
    else:
        checks.append({'code': 'ENTRY_FOV', 'ok': True,
                       'message': f'视野余量 {margin * 100:.1f}%'})


def _target_checks(config, geometry_info, blockers, warnings, checks):
    calibration_valid = bool(geometry_info.get('calibration_valid'))
    target_z = geometry_info.get('target_z')
    if target_z is None:
        if config['target_gap'] > 0:
            blockers.append(_blocker(
                'TARGET_GAP_UNCALIBRATED',
                '目标间隙模式需要先完成静态标定', 'target_gap'))
            return
        target_z = config['target_distance']
    validated_min = geometry_info.get('validated_min_z')
    if not calibration_valid or validated_min is None:
        validated_min = UNVALIDATED_MIN_Z
    use_direct_target = (geometry_info.get('frozen_direct_distance') is True
                         and not calibration_valid and config['target_gap'] == 0)
    if float(target_z) < float(validated_min) - 1e-9:
        blocker = _blocker(
            'TARGET_NEAR_UNVALIDATED',
            f'目标轴向距离 {float(target_z):.3f} m 低于已验证下限 '
            f'{float(validated_min):.3f} m；0.15 m 以下必须先做近距标定',
            'target_distance', measured=float(target_z),
            limit=float(validated_min), unit='m')
        if not calibration_valid and config['target_gap'] == 0:
            blocker['manual_near_override'] = True
        if use_direct_target:
            warnings.append({**blocker, 'code': 'MISSION_NEAR_DIRECT_DISTANCE',
                             'message': f'任务使用码头绑定的直接距离 {float(target_z):.3f} m'})
        else:
            blockers.append(blocker)
    else:
        checks.append({'code': 'TARGET_REACHABLE', 'ok': True,
                       'message': f'目标 z={float(target_z):.3f} m '
                                  f'≥ 已验证下限 {float(validated_min):.3f} m'})
    if abs(config['camera_offset_x']) < 1e-9 \
            and abs(config['camera_offset_yaw_deg']) < 1e-9:
        warnings.append({
            'code': 'CAMERA_OFFSET_DEFAULT',
            'message': '相机安装偏置仍为 0：居中目标按相机轴线计算，'
                       '若机械轴线不同需先量取并填写'})
    if (not use_direct_target and config['target_gap'] <= 0
            and config['target_distance'] < UNVALIDATED_MIN_Z):
        warnings.append({
            'code': 'DISTANCE_BELOW_UNVALIDATED',
            'message': '目标距离低于 0.15 m，仅在近距标定有效后可运行'})


class EntryTracker:
    """Distinct, fresh, continuously valid observations at the start pose."""

    def __init__(self):
        self._samples = []

    def reset(self):
        self._samples = []

    def observe(self, stamp, ok, now):
        self._samples.append({'stamp': stamp, 'ok': bool(ok), 'mono': now})
        if len(self._samples) > 200:
            self._samples = self._samples[-200:]

    def stable(self, config, now, lost_timeout=None):
        timeout = config['lost_timeout'] if lost_timeout is None else lost_timeout
        window = max(2.0, config['entry_stable_seconds'] * 2.0)
        recent = [s for s in self._samples if now - s['mono'] <= window]
        if not recent:
            return False
        if not all(s['ok'] for s in recent):
            return False
        if now - recent[-1]['mono'] > timeout:
            return False
        stamps = {s['stamp'] for s in recent if s['stamp'] is not None}
        if len(stamps) < MIN_STABLE_FRAMES:
            return False
        return now - recent[0]['mono'] >= config['entry_stable_seconds']


def camera_readiness(camera, camera_time, now, *, max_age=2.0):
    """Shared camera prerequisite check (plan 111 section 4.1 / plan 112 S4).

    Returns ``(ok, code, detail)``.  The same rule is used before the handover
    reference is frozen and before a NAV_DOCK mission departs, so a camera that
    is not running or whose CameraInfo is stale is reported as
    ``CAMERA_NOT_READY`` itself instead of surfacing later as a misleading
    outer failure (the two field tasks in the plan-110 report).
    """

    if not camera or not camera.get('calibrated'):
        return False, 'CAMERA_NOT_READY', '相机未启动或内参未标定'
    if (not isinstance(camera_time, (int, float))
            or not math.isfinite(camera_time)
            or now-camera_time > max_age):
        return (False, 'CAMERA_NOT_READY',
                f'相机内参未就绪或已过期（超过 {max_age:.1f} s 未更新）')
    return True, '', ''


def approach(config, distance, lateral, yaw, *, view=None, detail=None,
             previous=None, endpoint=None, search_budget=None):
    """Return (phase, forward m/s, turn rad/s); never rotate at standstill.

    The full optical terminal pose enters a bounded forward path. The saved
    target and all three acceptance gates retain their original meaning.
    ``previous`` is the last accepted endpoint; the planner re-validates it on
    the current observation before switching (endpoint hysteresis).
    ``endpoint`` evaluates exactly one endpoint selected by the bounded
    stop-and-revalidate search; ``search_budget`` can disable the synchronous
    expansion in the live control loop (the resumable search does that work
    while stopped instead).
    """

    if (not all(math.isfinite(v) for v in (distance, lateral, yaw))
            or distance <= 0):
        return 'invalid', 0., 0.
    dz = distance - config['target_distance']
    dx = lateral - config['target_lateral']
    dyaw = _wrap_deg(yaw - config['target_yaw_deg'])
    if dz < -config['distance_tolerance']:
        return 'too_close', 0., 0.
    if (abs(dz) <= config['distance_tolerance']
            and abs(dx) <= config['lateral_tolerance']
            and abs(dyaw) <= config['yaw_tolerance_deg']):
        return 'settling', 0., 0.
    if dz <= config['distance_tolerance']:
        return 'alignment_required', 0., 0.
    if (abs(dx) > config['entry_max_lateral']
            or abs(dyaw) > config['entry_max_yaw_deg']
            or geometry.range_of(distance, lateral)
            > config['entry_max_range']):
        return 'outside_entry', 0., 0.
    plan = docking_pose_control.plan(config, distance, lateral, yaw, view=view,
                                     previous=previous, endpoint=endpoint,
                                     budget=search_budget)
    if detail is not None:
        detail.update(plan)
    if not plan['solution']:
        return 'alignment_required', 0., 0.
    return 'approaching', plan['v'], plan['w']


def teach_mechanical_target(record, *, mechanical_confirmed=False):
    """Derive a target from the terminal stationary suffix of a finished run.

    A stall is never evidence of contact by itself. This helper requires the
    operator's mechanical-position confirmation and multiple fresh, stationary
    frames; it returns a proposal and provenance, without saving or moving.
    It teaches an observed pose, not a camera-gap scale model.
    """
    if mechanical_confirmed is not True or not record.get('finished_at'):
        raise ValueError('需要已结束记录及操作员确认机械到位')
    selected = []
    seen = set()
    for event in reversed(record.get('events') or []):
        if event.get('kind') != 'progress':
            continue
        obs, odom = event.get('observation') or {}, event.get('odom') or {}
        vals = [obs.get(k) for k in ('distance', 'lateral', 'yaw_deg', 'age')]
        vals += [odom.get(k) for k in ('linear_m_s', 'angular_rad_s', 'age')]
        if (not all(isinstance(v, (int, float)) and math.isfinite(v) for v in vals)
                or not 0 <= obs['age'] <= .30 or not 0 <= odom['age'] <= .10
                or abs(odom['linear_m_s']) > .001 or abs(odom['angular_rad_s']) > .003):
            break
        stamp = obs.get('stamp_str')
        if not stamp or stamp in seen:
            break
        if selected and not 0 < selected[-1]['at']-event['at'] <= .75:
            break
        seen.add(stamp)
        selected.append(event)
    if len(selected) < 5 or selected[0]['at']-selected[-1]['at'] < 2.0:
        raise ValueError('机械到位示教需要至少5个不同新鲜帧及2秒连续静止记录')
    columns = {key: [e['observation'][key] for e in selected]
               for key in ('distance', 'lateral', 'yaw_deg')}
    spreads = {key: max(values)-min(values) for key, values in columns.items()}
    if spreads['distance'] > .005 or spreads['lateral'] > .005 or spreads['yaw_deg'] > 1.0:
        raise ValueError('机械到位观测不稳定，不能自动生成目标')
    target = {'target_distance': round(statistics.median(columns['distance']), 3),
              'target_lateral': round(statistics.median(columns['lateral']), 4),
              'target_yaw_deg': round(statistics.median(columns['yaw_deg']), 1),
              'target_gap': 0.0}
    return {'target': target, 'run_id': record.get('run_id'),
            'operation_id': record.get('operation_id'), 'mechanical_confirmed': True,
            'samples': len(selected), 'span_s': selected[0]['at']-selected[-1]['at'],
            'start_at': selected[-1]['at'], 'end_at': selected[0]['at'],
            'spread': spreads, 'stamps': sorted(seen)}


class DockingRun:
    """One run; only distinct fresh camera timestamps count toward arrival."""

    def __init__(self, config, now, run_id='', strategy=FORWARD_STRATEGY,
                 *, require_entry_yaw=True):
        self.require_entry_yaw = require_entry_yaw
        self.run_id = run_id
        self.config = dict(config)
        if strategy == LINE_STRATEGY:
            self.config, _ = migrate_config(config)
        self.strategy = strategy
        self._line_segment = None
        self.started = now
        self.last_valid = now
        self.last_stamp = None
        self.stable_since = None
        self.stable_frames = 0
        self.commanded = False
        self.moved = False
        self.entry = EntryTracker()
        self.best_error = None
        self.best_at = None
        self._endpoint_since = None
        self._stopped_ranges = deque(maxlen=STOPPED_RANGE_WINDOW)
        self.control = {}
        self._quality_reference = None
        self._quality_pending = None
        self._line_reacquire_samples = deque(maxlen=64)
        self._quality_count = 0
        self._quality_hold = None
        self._quality_hold_count = 0
        self._quality_retry_at = now
        self._command_at = None
        #: Plan 112 S2/S3: last accepted endpoint (hysteresis input) and the
        #: bounded stop-and-revalidate window after a planning failure.
        self._planned_target = None
        self._revalidate = None
        self._expanded_search = None
        self._endpoint_override = None
        self.revalidations = 0
        self.revalidate_seconds = 0.
        self.last = {'phase': 'waiting', 'blockers': [], 'warnings': [],
                     'command': (0., 0.), 'detail': ''}

    def _set(self, phase, detail='', blockers=None, warnings=None):
        self.last = {'phase': phase, 'detail': detail,
                     'blockers': list(blockers or ()),
                     'warnings': list(warnings or ()),
                     'command': (0., 0.)}
        return phase

    def _reset_stability(self):
        self.stable_since, self.stable_frames = None, 0

    def _stopped_range_consistent(self, sample, fresh_stamp, motion, result):
        """Recognize small range oscillations after the forward command is latched off."""
        c = self.config
        upper = c['target_distance'] + c['distance_tolerance']
        if (self._stationary_feedback(motion) is not True
                or result not in ('approaching', 'settling')
                or sample['distance'] > upper + STOPPED_RANGE_JITTER):
            self._stopped_ranges.clear()
            return False
        if fresh_stamp:
            self._stopped_ranges.append(sample['distance'])
        if len(self._stopped_ranges) < STOPPED_RANGE_WINDOW:
            return False
        phase, _, _ = docking_legacy_servo.approach(
            c, statistics.mean(self._stopped_ranges), sample['lateral'],
            sample['yaw_deg'], require_entry_yaw=self.require_entry_yaw)
        return phase == 'settling'

    def _progress_metric(self, dz):
        c = self.config
        # During forward approach, progress means closing the optical range.
        # Adding alignment errors lets yaw fluctuations hide forward motion, or
        # lets improving alignment hide a chassis that has stopped advancing.
        # All geometry bounds and final three-axis acceptance remain enforced
        # by approach(); they are not relaxed by this watchdog.
        return max(0., dz / c['distance_tolerance'] - 1.)

    def _visual_quality(self, sample, now, motion, *, may_hold,
                        check_orientation=True):
        """Hold the previous command briefly on one suspect orientation frame.

        Repeated frames add no evidence. Reacquisition has no independent
        renewable timer: last_valid/abort_timeout and the run budget bound it.
        """
        ref = self._quality_reference
        pending = self._quality_pending
        if ref is None:
            self._quality_reference = (dict(sample), now)
            return 'accepted'
        if sample['stamp'] == ref[0]['stamp'] and pending is None:
            return 'accepted'
        elapsed = max(0., now-ref[1])
        limit = 2.0+math.degrees(self.config['max_angular'])*elapsed
        held = self._quality_hold
        if held is not None:
            # The tolerance cannot grow until a rejected frame becomes valid
            # simply because that frame was returned on more control ticks.
            limit = held[1]
        jump = abs(_wrap_deg(sample['yaw_deg']-ref[0]['yaw_deg']))
        position_shift = math.hypot(sample['lateral']-ref[0]['lateral'],
                                    sample['distance']-ref[0]['distance'])
        if check_orientation:
            continuous = jump <= limit
        else:
            speed_key = 'v2_far_speed' if self.strategy == LINE_STRATEGY else 'max_linear'
            continuous = (position_shift <= ORIENTATION_HOLD_MAX_POSITION_SHIFT
                          + self.config[speed_key] * min(elapsed, self.config['lost_timeout']))
        repeated_hold = held is not None and sample['stamp'] == held[0]
        if pending is None and not repeated_hold and continuous:
            self._quality_reference = (dict(sample), now)
            self._quality_hold = None
            return 'accepted'
        hold_age_limit = min(ORIENTATION_HOLD_SECONDS, self.config['lost_timeout'])
        if (pending is None and may_hold
                and (repeated_hold or (held is None and now >= self._quality_retry_at))
                and 0 <= sample['age'] <= hold_age_limit
                and 0 <= elapsed + ref[0]['age'] <= hold_age_limit
                and jump <= ORIENTATION_HOLD_MAX_JUMP_DEG
                and position_shift <= ORIENTATION_HOLD_MAX_POSITION_SHIFT
                and self._stationary_feedback(motion) is False
                and motion['vx'] > REVALIDATE_LINEAR_LIMIT):
            if held is None:
                self._quality_hold = (sample['stamp'], limit)
                self._quality_hold_count += 1
                self._quality_retry_at = now + ORIENTATION_HOLD_COOLDOWN
            return 'orientation_jump_hold'
        self._quality_hold = None
        if pending is None:
            pending = self._quality_pending = {'sample': dict(sample), 'since': now,
                                               'stamp': sample['stamp'], 'frames': 1}
            self._quality_count += 1
        elif sample['stamp'] != pending['stamp']:
            anchor = pending['sample']
            stable = (math.hypot(sample['lateral']-anchor['lateral'],
                                 sample['distance']-anchor['distance'])
                      <= ORIENTATION_HOLD_MAX_POSITION_SHIFT
                      and (not check_orientation or abs(_wrap_deg(
                          sample['yaw_deg']-anchor['yaw_deg'])) <= 2.))
            if stable:
                pending['frames'] += 1
                pending['stamp'] = sample['stamp']
            else:
                pending.update(sample=dict(sample), since=now, stamp=sample['stamp'], frames=1)
        stationary = (motion is None or (
            all(isinstance(motion.get(k), (int, float)) and math.isfinite(motion[k])
                for k in ('vx', 'wz', 'age')) and 0 <= motion['age'] <= .1
            and abs(motion['vx']) <= .001 and abs(motion['wz']) <= .003))
        stable = pending['frames'] >= 3 and now-pending['since'] >= .2 and stationary
        near_limit = self.config['target_distance'] + self.config['v2_near_distance']
        if (not check_orientation and self.strategy == LINE_STRATEGY
                and _guard_distance(sample) > near_limit
                and _guard_distance(ref[0]) > near_limit):
            stable = self._line_position_reacquired(sample, now, motion)
        else:
            self._line_reacquire_samples.clear()
        if stable:
            self._quality_reference = (dict(sample), now)
            self._quality_pending = None
            self._line_reacquire_samples.clear()
            return 'accepted'
        return 'orientation_jump_wait' if check_orientation else 'position_jump_wait'

    def _line_position_reacquired(self, sample, now, motion):
        """Confirm fresh far-range samples while stopped, ignoring outliers."""
        samples = self._line_reacquire_samples
        if self._stationary_feedback(motion) is not True:
            samples.clear()
            return False
        while samples and now - samples[0][0] > LINE_REACQUIRE_WINDOW_S:
            samples.popleft()
        if samples and sample['stamp'] <= samples[-1][1]['stamp']:
            return False
        samples.append((now, sample))
        matching = [at for at, candidate in samples
                    if math.hypot(sample['lateral'] - candidate['lateral'],
                                  sample['distance'] - candidate['distance'])
                    <= ORIENTATION_HOLD_MAX_POSITION_SHIFT]
        return len(matching) >= 3 and now - matching[0] >= .2

    @staticmethod
    def _stationary_feedback(motion):
        """``True`` stopped / ``False`` moving / ``None`` unusable feedback (H04).

        ``None`` (no motion sample, stale or invalid odometry) is *not*
        "stopped": production re-validation must not re-anchor or resume on
        missing odometry.  The offline closed-loop tests that pass no motion
        keep the pre-112 immediate-exit behaviour, while a still-moving chassis
        is given the bounded window to actually stop.
        """

        if motion is None:
            return None
        try:
            values = (motion.get('vx'), motion.get('wz'), motion.get('age'))
        except AttributeError:
            return None
        if not all(isinstance(value, (int, float))
                   and not isinstance(value, bool)
                   and math.isfinite(value) for value in values):
            return None
        if not 0 <= values[2] <= REVALIDATE_MOTION_MAX_AGE:
            return None
        if (abs(values[0]) > REVALIDATE_LINEAR_LIMIT
                or abs(values[1]) > REVALIDATE_ANGULAR_LIMIT):
            return False
        return True

    def _plan_failure_step(self, sample, fresh_stamp, now, motion, view):
        """Zero speed, then bounded stop-and-revalidate after a plan failure.

        Plan 111 section 3.5 / plan 112 S2+S3: one planning failure is not proof
        that no path exists.  The run stops immediately, waits for fresh
        stationary odometry and distinct fresh observations, and while stopped
        runs a resumable acceptance-box expansion in small per-tick slices
        (plan 112 G2 showed the full layer does not fit one 50 ms tick).  A
        candidate is only handed back as ``_endpoint_override`` and re-validated
        by :func:`docking_pose_control.plan` on the *current* observation next
        tick; it is never driven from a stale frame.  The window count and
        cumulative paused time are bounded and never renewed by entering or
        leaving the wait.
        """

        c = self.config
        reason = self.control.get('reason') or docking_pose_control.REASON_SEARCH_NOT_FOUND
        detail = self.control.get('detail') or docking_pose_control.REASON_MESSAGES.get(
            reason, reason)
        stopped = self._stationary_feedback(motion)
        if stopped is None:
            self._reset_stability()
            self._set('alignment_required',
                      '规划未找到可行路径，且没有可确认静止的新鲜里程计反馈，'
                      f'不能做停稳复核：{detail}')
            return 'alignment_required', 0., 0.
        window = self._revalidate
        if window is None:
            if (self.revalidations >= REVALIDATE_MAX_WINDOWS
                    or self.revalidate_seconds >= REVALIDATE_BUDGET_SECONDS):
                self._reset_stability()
                self._set('alignment_required',
                          f'规划未找到可行路径，停稳复核预算已用完：{detail}')
                return 'alignment_required', 0., 0.
            self.revalidations += 1
            # Start the bounded wall-clock window immediately, but do not
            # freeze its planning observation while the chassis is moving or
            # the marker timestamp is stale.  The search is anchored below
            # on the first fresh sample with confirmed stationary odometry.
            window = self._revalidate = {'start': now, 'frames': 0,
                                         'stamp': self.last_stamp,
                                         'search_anchor_stamp': None}
            self._expanded_search = None
            self._reset_stability()
            if not stopped or not fresh_stamp:
                self._set('waiting',
                          f'规划未找到可行路径（{detail}）：先零速停稳，'
                          f'在停稳状态下分片搜索（第 {self.revalidations}/'
                          f'{REVALIDATE_MAX_WINDOWS} 次复核）')
                return 'waiting', 0., 0.
        elapsed = max(0., now-window['start'])
        if self.revalidate_seconds+elapsed > REVALIDATE_BUDGET_SECONDS+1e-9:
            self.revalidate_seconds += elapsed
            self._revalidate = None
            self._expanded_search = None
            self._reset_stability()
            self._set('alignment_required',
                      f'停稳复核累计 {REVALIDATE_BUDGET_SECONDS:.1f} s 预算用完，'
                      f'仍无可行路径：{detail}')
            return 'alignment_required', 0., 0.
        if not stopped:
            # A chassis that is still moving is given the bounded window to
            # stop; no extra wait is created outside the task's own deadline.
            self._reset_stability()
            self._set('waiting',
                      f'规划未找到可行路径（{detail}）：零速等待底盘静止反馈')
            return 'waiting', 0., 0.
        if not fresh_stamp:
            self._reset_stability()
            self._set('waiting',
                      f'规划未找到可行路径（{detail}）：等待新的标签时间戳后继续搜索')
            return 'waiting', 0., 0.
        # The stop-and-revalidate search must describe the pose at which the
        # chassis is actually stopped.  A moving or stale frame may be used to
        # keep the zero-speed window alive, but never to construct a search.
        search = self._expanded_search
        if search is None:
            if not stopped or not fresh_stamp:
                self._reset_stability()
                reason = ('底盘尚未确认静止' if not stopped
                          else '等待新的标签时间戳')
                self._set('waiting',
                          f'规划未找到可行路径（{detail}）：{reason}后建立停稳搜索')
                return 'waiting', 0., 0.
            search = self._expanded_search = docking_pose_control.ExpandedSearch(
                c, {'distance': sample['distance'],
                    'lateral': sample['lateral'],
                    'yaw_deg': sample['yaw_deg']},
                view=view, previous=self._planned_target)
            window['search_anchor_stamp'] = sample['stamp']
        window['frames'] += 1
        if search is None:
            self._reset_stability()
            self._set('alignment_required', f'停稳复核搜索未建立：{detail}')
            return 'alignment_required', 0., 0.
        candidate = search.advance(REVALIDATE_SEARCH_SLICE_SECONDS)
        stats = search.stats()
        # Preserve the stop-and-revalidate diagnosis across the 20 Hz control
        # ticks; the fast planner result alone cannot describe this search.
        self.control['stopped_search'] = dict(
            stats,
            window=self.revalidations,
            search_anchor_stamp=window.get('search_anchor_stamp'),
            anchor_ready=window.get('search_anchor_stamp') is not None,
            stationary_confirmed=(stopped is True),
            fresh_frame=(fresh_stamp is True),
            revalidation_wall_elapsed_s=round(max(0., elapsed), 4),
            revalidation_wall_budget_s=REVALIDATE_BUDGET_SECONDS,
            windows_limit=REVALIDATE_MAX_WINDOWS,
        )
        if search.done and candidate is not None:
            # A slice may already have a confirmed hit while later candidates
            # or refinement can improve its margin. Do not hand off the first
            # edge hit: retain the search until its bounded selection is done.
            self._endpoint_override = {
                'target_yaw_deg': candidate['target_yaw_deg'],
                'target_lateral': candidate['target_lateral']}
            self.control['search_status'] = 'CANDIDATE_FOUND'
            self.revalidate_seconds += elapsed
            self._revalidate = None
            self._expanded_search = None
            self._reset_stability()
            self._set('waiting',
                      '停稳搜索找到候选终点，下一周期在当前观测上复核后恢复接近'
                      f"（已检查 {stats['candidates_checked']} 个候选）")
            return 'waiting', 0., 0.
        if search.done:
            self.revalidate_seconds += elapsed
            self._revalidate = None
            self._expanded_search = None
            self._reset_stability()
            status = stats['stop_reason'] or docking_pose_control.STATUS_SEARCH_NOT_FOUND
            readable = docking_pose_control.REASON_MESSAGES.get(
                status.upper(), status)
            self.control.update(search_status=status.upper(), reason=status.upper())
            self._set('alignment_required',
                      f'停稳复核在 {stats["candidates_checked"]} 个候选、'
                      f'{stats["elapsed_s"]:.2f} s 搜索内未找到可行路径'
                      f'（{status}）：{readable}')
            return 'alignment_required', 0., 0.
        self._reset_stability()
        self._set('waiting',
                  f'规划未找到可行路径（{detail}）：零速停稳搜索中 '
                  f"{stats['layer']} {stats['candidates_checked']}/"
                  f"{stats['candidate_cap']} 候选，"
                  f"{stats['elapsed_s']:.2f}/{stats['total_limit_s']:.2f} s")
        return 'waiting', 0., 0.

    def arrival(self, sample, now):
        """Explain geometric acceptance separately from hold/stop completion."""
        c = self.config
        fresh = bool(sample and sample.get('age', float('inf')) <= c['lost_timeout'])
        axes = {}
        for key, target, tolerance in (
                ('distance', 'target_distance', 'distance_tolerance'),
                ('lateral', 'target_lateral', 'lateral_tolerance'),
                ('yaw_deg', 'target_yaw_deg', 'yaw_tolerance_deg')):
            value = sample.get(key) if sample else None
            error = value - c[target] if value is not None else None
            if key == 'yaw_deg' and error is not None:
                error = _wrap_deg(error)
            axes[key] = {
                'measured': value, 'target': c[target], 'tolerance': c[tolerance],
                'error': error,
                'within_tolerance': bool(error is not None
                                         and abs(error) <= c[tolerance]),
            }
        held = (max(0., now - self.stable_since)
                if fresh and self.stable_since is not None else 0.)
        return {
            'axes': axes, 'observation_fresh': fresh,
            'geometry_accepted': fresh and all(
                axis['within_tolerance'] for axis in axes.values()),
            'stable_frames': self.stable_frames,
            'required_frames': DISTINCT_FRAMES_FOR_ARRIVAL,
            'held_seconds': round(held, 3),
            'required_seconds': c['stable_seconds'],
            'complete': self.last['phase'] == 'docked',
        }

    def latch_fov_stop(self, sample, now):
        """Permit only zero-speed verification on an aligned, near-border frame."""
        spec = FIELDS['fov_margin']
        margin = sample.get('margin')
        if (self.strategy != LINE_STRATEGY or not self.moved
                or self.config['fov_margin'] != spec.default
                or margin is None or not spec.minimum <= margin < spec.default
                or len(sample.get('corners') or ()) != 4
                or not self.arrival(sample, now)['geometry_accepted']):
            return False
        # Latch before quality and odometry checks. A temporary wait or range
        # rebound must never restart forward travel or renew the hold budget.
        if self._endpoint_since is None:
            self._endpoint_since = now
        return True

    def _drive_line(self, sample, pose, dt):
        c = self.config
        remaining = sample['distance'] - c['target_distance']
        guard_remaining = max(0., _guard_distance(sample) - c['target_distance'])
        lateral = sample['lateral'] - c['target_lateral']
        if self._line_segment is None:
            x, y, yaw = pose
            entry = line_entry_metrics(sample, c)
            self.control['line_entry'] = entry
            correction = entry['correction_rad']
            if entry['lateral_exceeded'] or entry['correction_exceeded']:
                exceeded = []
                if entry['lateral_exceeded']:
                    exceeded.append(_line_limit_detail(
                        '横向偏差', lateral, entry['lateral_limit_m'], 100., 'cm'))
                if entry['correction_exceeded']:
                    exceeded.append(_line_limit_detail(
                        '进站修正角', correction, entry['correction_limit_rad'], 180. / math.pi, '°'))
                self.control.update(line_reason='entry_alignment',
                                    line_detail='，'.join(exceeded))
                return 'outside_entry', 0., 0.
            heading = yaw + correction
            length = math.hypot(guard_remaining, lateral)
            # Leave pursuit lookahead beyond the stop point. Tag range controls
            # the stop, with a separate bound on travel beyond the first estimate.
            end = (x + (length + .08) * math.cos(heading),
                   y + (length + .08) * math.sin(heading))
            self._line_segment = ((x, y), end, length)
        start, end, length = self._line_segment
        near = c['v2_near_speed']
        near_distance = c['v2_near_distance']
        if guard_remaining <= near_distance:
            speed = near
        else:
            # Invert the coarse navigator's braking envelope, budgeting only
            # the excess stopping distance over the commissioned near speed.
            a, delay = LINE_BRAKE.a_brake_min, LINE_BRAKE.tau_bound_s
            cap = math.sqrt((near+a*delay)**2 + 2*a*(guard_remaining-near_distance)) - a*delay
            speed = min(c['v2_far_speed'], cap)
        previous_speed = self.last.get('command', (0., 0.))[0]
        speed = min(speed, max(near, previous_speed + LINE_BRAKE.a_brake_min * dt))
        segment = track_segment(pose, start, end, SegmentConfig(
            lookahead_m=.18, max_linear_m_s=speed,
            max_angular_rad_s=c['max_angular'], approach_radius_m=0.,
            corridor_m=LINE_CORRIDOR_M))
        self.control.update(
            line_cross_m=segment.cross_track_m,
            line_heading_error_deg=math.degrees(segment.heading_error_rad),
            line_remaining_m=length-segment.along_m, visual_remaining_m=remaining,
            line_speed_limit_m_s=speed,
            line_phase='near' if guard_remaining <= near_distance else 'far')
        if segment.failed or segment.along_m > length + LINE_OVERRUN_M:
            reason = segment.reason or 'past_expected_stop'
            if reason == FAIL_CORRIDOR:
                detail = _line_limit_detail(
                    '偏离进站直线', segment.cross_track_m, LINE_CORRIDOR_M, 100., 'cm')
            elif reason == 'past_expected_stop':
                detail = _line_limit_detail(
                    '超过预计停点', segment.along_m - length, LINE_OVERRUN_M, 100., 'cm')
            else:
                detail = {FAIL_INVALID: '进站位姿或直线无效', FAIL_PAST_GOAL: '已越过跟踪线段',
                          FAIL_BEHIND: '跟踪点位于车身后方'}.get(reason, reason)
            self.control.update(line_reason=reason, line_detail=detail)
            return 'outside_entry', 0., 0.
        # Near the dock, add a bounded visual trim to the odometry heading.
        trim = (1. - min(1., guard_remaining / near_distance)) * (
            -c['angular_gain'] * lateral)
        bound = min(c['max_angular'], segment.linear * 4.)
        return 'approaching', segment.linear, max(-bound, min(bound, segment.angular + trim))

    def step(self, sample, now, ready=True, *, view=None, motion=None, line_pose=None):
        c = self.config
        line_mode = self.strategy == LINE_STRATEGY
        line_wait = ''
        if line_mode and line_pose is None:
            line_wait = '等待新鲜融合里程计位姿'
        elif (line_mode and self._line_segment is None
              and self._stationary_feedback(motion) is not True):
            line_wait = '等待交接点停稳后记录进站直线'
        if line_wait:
            ready = False
        command_dt = .05 if self._command_at is None else max(0., min(.2, now-self._command_at))
        self._command_at = now
        if now - self.last_valid > c['lost_timeout']:
            self._reset_stability()
            self._stopped_ranges.clear()
        if now - self.started > c['max_duration']:
            self._set('timeout', f'超过单次测试最长时间 {c["max_duration"]:.0f} s')
            return 'timeout', 0., 0.
        if not ready or not sample or sample.get('age', float('inf')) > c['lost_timeout']:
            self._reset_stability()
            self._stopped_ranges.clear()
            if now - self.last_valid > c['abort_timeout']:
                self._set('lost', f'连续 {c["abort_timeout"]:.0f} s 没有有效观测')
                return 'lost', 0., 0.
            self._set('waiting', line_wait or '等待新鲜标签或传感器数据')
            return 'waiting', 0., 0.
        if (sample.get('stamp') == self.last_stamp
                and now - self.last_valid > c['lost_timeout']):
            self._reset_stability()
            if now - self.last_valid > c['abort_timeout']:
                self._set('lost', '精停复核期间标签时间戳未推进')
                return 'lost', 0., 0.
            self._set('waiting', '等待标签时间戳推进')
            return 'waiting', 0., 0.
        self.control = {'strategy': self.strategy}
        if self.strategy in (FORWARD_STRATEGY, LINE_STRATEGY):
            # The restored early servo is a pure function of the three measured
            # axes: no terminal-pose plan, no candidate search, no stop-and-
            # revalidate window and no retry budget on this path.
            result, v, w = docking_legacy_servo.approach(
                c, sample['distance'], sample['lateral'], sample['yaw_deg'],
                require_entry_yaw=self.require_entry_yaw)
            if result == 'approaching' and line_mode and self._endpoint_since is None:
                result, v, w = self._drive_line(sample, line_pose, command_dt)
            elif result == 'approaching' and not line_mode:
                transition = (_guard_distance(sample) - c['target_distance'] - c['final_zone'])
                blend = max(0., min(1., transition / APPROACH_DECELERATION_ZONE))
                speed_cap = (c['final_max_linear'] + (c['max_linear'] - c['final_max_linear'])
                             * blend * blend * (3. - 2. * blend))
                v = min(v, speed_cap)
            self.control['policy'] = self.strategy
        else:
            result, v, w = approach(c, sample['distance'], sample['lateral'],
                                    sample['yaw_deg'], view=view,
                                    detail=self.control,
                                    previous=self._planned_target,
                                    endpoint=self._endpoint_override,
                                    search_budget={'enabled': False})
            if self.control.get('solution') is True:
                target = self.control.get('target')
                if target:
                    self._planned_target = target
        if result == 'invalid':
            self._reset_stability()
            self._stopped_ranges.clear()
            if now - self.last_valid > c['abort_timeout']:
                self._set('lost', '观测数值无效超过退出时间')
                return 'lost', 0., 0.
            self._set('waiting', '观测数值无效')
            return 'waiting', 0., 0.
        held_stamp = self._quality_hold[0] if self._quality_hold is not None else self.last_stamp
        if held_stamp is not None and sample['stamp'] < held_stamp:
            self._reset_stability()
            self._set('lost', '标签时间戳回退，禁止继续精停')
            return 'lost', 0., 0.
        may_hold = (self.strategy == FORWARD_STRATEGY and result == 'approaching'
                    and self.last['phase'] == 'approaching'
                    and self._endpoint_since is None
                    and _guard_distance(sample) > (
                        c['target_distance'] + c['final_zone']
                        + c['max_linear'] * ORIENTATION_HOLD_SECONDS))
        check_orientation = (self.require_entry_yaw or self.strategy not in
                             (FORWARD_STRATEGY, LINE_STRATEGY)
                             or result != 'approaching' or self._endpoint_since is not None)
        quality = self._visual_quality(
            sample, now, motion, may_hold=may_hold and check_orientation,
            check_orientation=check_orientation)
        self.control.update(quality_pauses=self._quality_count,
                            quality_holds=self._quality_hold_count)
        if quality != 'accepted':
            self._reset_stability()
            self._stopped_ranges.clear()
            self.control['quality'] = quality
            if quality == 'orientation_jump_hold':
                previous_v, previous_w = self.last['command']
                command = min(v, previous_v), previous_w
                self.last['command'] = command
                return 'approaching', *command
            axis = '角度' if check_orientation else '位置'
            if now-self.last_valid > c['abort_timeout']:
                self._set('lost', f'视觉{axis}连续性未恢复，等待超时')
                return 'lost', 0., 0.
            self._set('waiting', f'视觉{axis}突变，停车等待连续稳定观测')
            return 'waiting', 0., 0.
        fresh_stamp = sample['stamp'] != self.last_stamp
        if fresh_stamp:
            if self.last['phase'] == 'waiting':
                # A stopped observation gap is not time spent approaching
                # without progress. Reacquisition starts a new progress window.
                self.best_error, self.best_at = None, None
            self.last_stamp = sample['stamp']
            self.last_valid = now
        plan_failed = (self.strategy not in (FORWARD_STRATEGY, LINE_STRATEGY)
                       and result == 'alignment_required'
                       and self.control.get('solution') is False
                       and sample['distance']-c['target_distance']
                       > c['distance_tolerance'])
        if self._revalidate is not None and self.control.get('solution') is True:
            # A bounded re-evaluation produced a usable path: this is the
            # restoration that the window exists for.  It is counted so the
            # per-task budget cannot be renewed by repeated pauses.
            self.revalidate_seconds += max(0., now-self._revalidate['start'])
            self._revalidate = None
        if plan_failed:
            self._endpoint_override = None
            return self._plan_failure_step(sample, fresh_stamp, now, motion,
                                           view)
        # Reaching the distance band is a stop, not a one-frame failure or
        # proof of completion. Latch zero speed while collecting fresh arrival
        # evidence; do not creep forward again when range jitters at contact.
        if self._endpoint_since is None and result in ('settling', 'alignment_required'):
            self._endpoint_since = now
        raw_settling = result == 'settling'
        if self._endpoint_since is not None:
            budget = max(3.0, c['stable_seconds'] + 1.0)
            expired = now - self._endpoint_since >= budget
            if (self.strategy == FORWARD_STRATEGY
                    and self._stopped_range_consistent(sample, fresh_stamp, motion, result)):
                result = 'settling'
            if result == 'approaching':
                result = 'alignment_required'
            if result == 'alignment_required' and not expired:
                self._reset_stability()
                self._set('waiting', '已到目标距离带，停车复核横向与角度')
                return 'waiting', 0., 0.
            if result == 'settling' and expired:
                # A completed hold below may still succeed on this tick.
                endpoint_expired = True
            else:
                endpoint_expired = False
        else:
            endpoint_expired = False
        if result == 'settling':
            if fresh_stamp and raw_settling:
                if self.stable_since is None:
                    self.stable_since = now
                    self.stable_frames = 0
                self.stable_frames += 1
                if (self.stable_frames >= DISTINCT_FRAMES_FOR_ARRIVAL
                        and now - self.stable_since >= c['stable_seconds']):
                    self._set('docked', '误差达标并保持稳定')
                    return 'docked', 0., 0.
            if endpoint_expired:
                self._set('alignment_required', '停车复核超时，未形成连续到位证据')
                return 'alignment_required', 0., 0.
            self._set('settling', '误差达标，正在保持验证')
            return 'settling', 0., 0.
        self._reset_stability()
        if result in ('too_close', 'alignment_required', 'outside_entry'):
            if line_mode and self.control.get('line_reason'):
                self._set(result, f'直线进站中止，{self.control["line_detail"]}')
                return result, 0., 0.
            self._set(result, '')
            return result, 0., 0.

        dz = sample['distance'] - c['target_distance']
        metric = self._progress_metric(dz)
        if self.best_error is None or metric < self.best_error * .98:
            self.best_error, self.best_at = metric, now
        elif (self.commanded and self.best_at is not None
              and now - self.best_at > PROGRESS_WINDOW_SECONDS):
            self._set('stalled', f'{PROGRESS_WINDOW_SECONDS:.0f} s 内误差无改善')
            return 'stalled', 0., 0.
        self.commanded = self.commanded or v > 0
        self.moved = self.moved or v > 0
        previous_w = self.last.get('command', (0., 0.))[1]
        planned_w = w
        if self.strategy == FORWARD_STRATEGY:
            # The servo already bounds both axes with the saved speed and yaw
            # rate limits.  The cubic planner's per-tick yaw slew and curvature
            # cap are planner-specific shaping: applying them here would turn
            # the restored servo into a different controller.  The single
            # chassis velocity exit (estop, finiteness) is unchanged.
            self.control.update(planned_w=planned_w, output_w=w,
                                angular_rate_limited=False)
        else:
            w = max(previous_w-.30*command_dt, min(previous_w+.30*command_dt, w))
            bound = min(c['max_angular'], v*docking_pose_control.MAX_CURVATURE)
            w = max(-bound, min(bound, w))
            # A pause/stop always publishes zero immediately. On recovery the
            # preceding command is zero, so no old yaw rate can reappear.
            self.control.update(planned_w=planned_w, output_w=w,
                                angular_rate_limited=abs(w-planned_w) > 1e-9)
        self._set('approaching', '')
        self.last['command'] = (v, w)
        return 'approaching', v, w


# ----------------------------------------------------------------------
# Plan 79: visual reverse retreat
# ----------------------------------------------------------------------
#: Bounds of the retreat controller.  These are *reference* values for the first
#: low-speed experiment, not measurements: the return segment always drives
#: backwards, and the mission freezes them at creation time.  They are kept
#: apart from ``FIELDS`` on purpose -- the approaching controller (and the 28
#: saved docking parameters) must not change because the return mode changed.
RETREAT_DEFAULTS = {
    'speed_m_s': 0.01,
    'near_speed_m_s': 0.005,
    'max_angular_rad_s': 0.08,
    'distance_tolerance_m': 0.03,
    'lateral_tolerance_m': 0.03,
    'yaw_tolerance_deg': 5.0,
    'max_lateral_error_m': 0.10,
    'heading_gain': 1.6,
    'near_zone_m': 0.10,
    'max_range_m': 1.0,
    'camera_offset_yaw_deg': 0.0,
    'lost_timeout': 0.30,
    'abort_timeout': 5.0,
    'stable_seconds': 1.0,
    'max_duration': 120.0,
}

RETREAT_CONFIG_RANGES = {
    'speed_m_s': (0.005, 0.05),
    'near_speed_m_s': (0.002, 0.05),
    'max_angular_rad_s': (0.02, 0.20),
    'distance_tolerance_m': (0.005, 0.15),
    'lateral_tolerance_m': (0.005, 0.15),
    'yaw_tolerance_deg': (0.5, 20.0),
    'max_lateral_error_m': (0.02, 0.50),
    'heading_gain': (0.2, 5.0),
    'near_zone_m': (0.02, 0.50),
    'max_range_m': (0.20, 1.50),
    'camera_offset_yaw_deg': (-15.0, 15.0),
    'lost_timeout': (0.10, 1.0),
    'abort_timeout': (1.0, 15.0),
    'stable_seconds': (0.3, 5.0),
    'max_duration': (5.0, 600.0),
}

RETREAT_TERMINAL_PHASES = frozenset((
    'returned', 'lost', 'timeout', 'stalled', 'outside_envelope',
    'past_target', 'reference_mismatch'))

# Experimental reverse steering stays proportional to translation.  At the
# 0.005 m/s near speed this caps yaw at 0.02 rad/s (radius >= 0.25 m),
# rather than letting a noisy bearing command 0.08 rad/s almost in place.
RETREAT_MAX_CURVATURE_M_INV = 4.0


def retreat_config_from_policy(return_policy, profile_config=None):
    """Merge the frozen ``return.*`` fields with the docking run's timing.

    ``speed/distance`` values come from the return policy only; the lost/abort
    windows and the camera yaw offset come from the frozen docking profile, so
    the retreat reuses the same detector timing and camera convention.  The
    approaching ``max_linear``/``target_distance`` are deliberately *not* read
    here: the retreat speed is independent of the approaching speed.
    """

    policy = dict(return_policy or {})
    profile = dict(profile_config or {})
    config = dict(RETREAT_DEFAULTS)
    mapping = {
        'speed_m_s': 'speed_m_s',
        'near_speed_m_s': 'near_speed_m_s',
        'max_angular_rad_s': 'max_angular_rad_s',
        'distance_tolerance_m': 'visual_distance_tolerance_m',
        'lateral_tolerance_m': 'visual_lateral_tolerance_m',
        'yaw_tolerance_deg': 'visual_yaw_tolerance_deg',
        'max_lateral_error_m': 'max_lateral_error_m',
        'max_duration': 'timeout_s',
    }
    for target, source in mapping.items():
        value = policy.get(source)
        if value is not None:
            config[target] = value
    for key in ('camera_offset_yaw_deg', 'lost_timeout', 'abort_timeout',
                'stable_seconds'):
        if profile.get(key) is not None:
            config[key] = profile[key]
    if profile.get('entry_max_range') is not None:
        # The retreat may not read a tag farther than the approach was allowed
        # to; a 40 m "tag" is not the dock marker, it is a lost observation.
        config['max_range_m'] = profile['entry_max_range']
    return validate_retreat_config(config)


def validate_retreat_config(value):
    """Strict, finite bounds for one visual-retreat run; raises ValueError."""

    if not isinstance(value, dict):
        raise ValueError('视觉退出参数必须是对象')
    config = dict(RETREAT_DEFAULTS)
    for key in RETREAT_CONFIG_RANGES:
        if key in value and value[key] is not None:
            config[key] = value[key]
    normalized = {}
    for key, (low, high) in RETREAT_CONFIG_RANGES.items():
        item = config.get(key)
        if (isinstance(item, bool) or not isinstance(item, (int, float))
                or not math.isfinite(item)):
            raise ValueError(f'视觉退出参数 {key} 必须是有限数值')
        if not low <= float(item) <= high:
            raise ValueError(
                f'视觉退出参数 {key} = {item:g} 超出 {low:g}～{high:g}')
        normalized[key] = float(item)
    if normalized['near_speed_m_s'] > normalized['speed_m_s'] + 1e-9:
        raise ValueError('视觉退出接近终点速度不能大于退出速度')
    return normalized


def _wrap_rad(value):
    return math.atan2(math.sin(value), math.cos(value))


def _rotate_forward_right(forward, right, angle):
    """Rotate a planar vector ``(forward, right)``; positive is towards right."""

    cos_a, sin_a = math.cos(angle), math.sin(angle)
    return (forward * cos_a - right * sin_a,
            forward * sin_a + right * cos_a)


def retreat_target(config, reference, sample):
    """Planar target pose of the *vehicle* in its current body frame.

    Plan 79 §6.1: the frozen reference is the marker pose seen by the same
    camera at the handover, so the pose the vehicle must re-occupy is

        ``T_currentBase_targetBase =
          E · T_currentCamera_marker · inverse(T_referenceCamera_marker) · E⁻¹``

    with ``E = T_base_camera``.  Working in the camera plane this reduces to
    rotating the frozen marker vector by the measured yaw change and
    subtracting it from the current marker vector; the rigid camera offset
    cancels because the camera itself has to return to its reference pose.  The
    camera's yaw mounting offset only rotates the resulting displacement into
    the body convention (x forward, y left).

    Returns ``(dx, dy, errors)`` where ``(dx, dy)`` is the target base pose in
    the current base frame and ``errors`` holds the raw visual residuals.
    """

    ref_z = float(reference['distance'])
    ref_x = float(reference['lateral'])
    ref_yaw = float(reference['yaw_deg'])
    cur_z = float(sample['distance'])
    cur_x = float(sample['lateral'])
    cur_yaw = float(sample['yaw_deg'])
    # ``yaw_deg`` is the marker normal angle in the camera frame; a wall-mounted
    # tag keeps its world normal, so its change measures the *camera* yaw
    # change and is what separates a rotation from a lateral translation.  In
    # the (forward, right) plane the reference vector is rotated by ``-d_yaw``.
    d_yaw = math.radians(_wrap_deg(cur_yaw - ref_yaw))
    rotated = _rotate_forward_right(ref_z, ref_x, -d_yaw)
    target_forward = cur_z - rotated[0]
    target_right = cur_x - rotated[1]
    yaw_offset = math.radians(float(config.get('camera_offset_yaw_deg') or 0.0))
    # Body convention: x forward, y left.  The camera axis is rotated right by
    # its mounting yaw, so expressing the camera vector in body axes is R(-phi).
    body_forward = (target_forward * math.cos(yaw_offset)
                    + (-target_right) * math.sin(yaw_offset))
    body_left = (-target_forward * math.sin(yaw_offset)
                 + (-target_right) * math.cos(yaw_offset))
    errors = {
        'distance_m': ref_z - cur_z,
        'lateral_m': ref_x - cur_x,
        'bearing_change_deg': math.degrees(d_yaw),
        'target_forward_m': body_forward,
        'target_left_m': body_left,
    }
    return body_forward, body_left, errors


def retreat(config, reference, sample):
    """One reverse-only visual control step.

    The vehicle is driven *backwards* until its body frame re-occupies the
    frozen reference pose: the marker must look the same as it did at the
    handover.  The heading is not the raw lateral error (a centred tag does not
    prove the body is on the return line); it is the direction to the target
    pose, so the outer loop can converge on the reference position instead of
    on the image centre.

    Returns ``{'phase', 'v', 'w', 'error', 'reason'}``.  ``v`` is never
    positive and ``w`` is zero at zero speed.  A target that is *in front* of
    the body means the vehicle overshot: the run reports ``past_target`` and
    never drives forward to compensate.
    """

    config = validate_retreat_config(config)
    out = {'phase': 'invalid', 'v': 0.0, 'w': 0.0, 'error': None,
           'reason': ''}
    if not reference or not sample:
        out['phase'] = 'waiting'
        out['reason'] = '缺少冻结的交接参考或当前标签观测'
        return out
    try:
        ref_z = float(reference['distance'])
        ref_x = float(reference['lateral'])
        ref_yaw = float(reference['yaw_deg'])
        cur_z = float(sample['distance'])
        cur_x = float(sample['lateral'])
        cur_yaw = float(sample['yaw_deg'])
    except (KeyError, TypeError, ValueError):
        out['reason'] = '参考或观测数值无效'
        return out
    if not all(math.isfinite(v) for v in (ref_z, ref_x, ref_yaw,
                                          cur_z, cur_x, cur_yaw)) \
            or cur_z <= 0 or ref_z <= 0:
        out['phase'] = 'waiting'
        out['reason'] = '参考或观测数值无效'
        return out
    dyaw = _wrap_deg(cur_yaw - ref_yaw)
    body_forward, body_left, errors = retreat_target(
        config, reference, sample)
    errors['yaw_deg'] = dyaw
    out['error'] = errors
    distance_tolerance = config['distance_tolerance_m']
    lateral_tolerance = config['lateral_tolerance_m']
    yaw_tolerance = config['yaw_tolerance_deg']
    if math.hypot(cur_z, cur_x) > config['max_range_m'] + 1e-9:
        out['phase'] = 'outside_envelope'
        out['reason'] = (f'当前标签距离 ρ={math.hypot(cur_z, cur_x):.3f} m '
                         f'超出已验证识别距离 {config["max_range_m"]:.2f} m')
        return out
    # Use the same rigid-pose displacement as steering. Raw marker x changes
    # by about range*sin(yaw) even at the correct vehicle position; requiring
    # raw x as well would make an accepted heading error an unreachable target.
    position_ok = (abs(body_forward) <= distance_tolerance
                   and abs(body_left) <= lateral_tolerance)
    if (position_ok
            and abs(dyaw) <= yaw_tolerance):
        out['phase'] = 'settling'
        out['reason'] = '已回到参考距离带'
        return out
    if (position_ok
            and abs(dyaw) > yaw_tolerance):
        # The vehicle is at the reference distance/lateral band but the tag is
        # not at the reference angle: hold still and report the residual rather
        # than rotating at standstill.
        out['phase'] = 'reference_mismatch'
        out['reason'] = f'位置到位但参考朝向差 {dyaw:+.1f}°'
        return out
    if abs(body_forward) <= distance_tolerance:
        # Reverse-only curvature cannot remove a lateral error at zero
        # longitudinal distance without passing the target. Stop explicitly.
        out['phase'] = 'reference_mismatch'
        out['reason'] = f'纵向已到位但车体横向差 {body_left:+.3f} m'
        return out
    if abs(errors['target_left_m']) > config['max_lateral_error_m']:
        out['phase'] = 'outside_envelope'
        out['reason'] = (f'退出目标横向偏差 '
                         f'{errors["target_left_m"]:+.3f} m 超出 '
                         f'{config["max_lateral_error_m"]:.3f} m')
        return out
    if body_forward > distance_tolerance:
        # The target pose lies in front of the body: only forward motion could
        # reach it, which this mode never commands.
        out['phase'] = 'past_target'
        out['reason'] = (f'退出目标在车前方 {body_forward:.3f} m，'
                         '本模式不向前补位')
        return out
    # Distance outer loop: magnitude tapers to the near speed inside the final
    # zone; it is never allowed to grow because the tag got smaller.
    near_zone = max(config['near_zone_m'], distance_tolerance)
    remaining = max(0.0, -body_forward)
    if remaining <= near_zone:
        magnitude = config['near_speed_m_s']
    else:
        magnitude = config['speed_m_s']
    if magnitude <= 0:
        magnitude = config['near_speed_m_s']
    # Reverse pure pursuit: v is negative, so a target to the left requires
    # negative yaw.  A minimum lookahead prevents endpoint bearing noise from
    # amplifying as the target approaches the body origin.  Bound curvature
    # as well as absolute yaw so slowing down cannot become near-in-place spin.
    lookahead_sq = max(body_forward ** 2 + body_left ** 2, near_zone ** 2)
    curvature = config['heading_gain'] * 2.0 * body_left / lookahead_sq
    curvature = max(-RETREAT_MAX_CURVATURE_M_INV,
                    min(RETREAT_MAX_CURVATURE_M_INV, curvature))
    angular = -magnitude * curvature
    angular = max(-config['max_angular_rad_s'],
                  min(config['max_angular_rad_s'], angular))
    out.update(phase='retreating', v=-magnitude, w=angular,
               reason='倒退中')
    return out


class VisualRetreatRun:
    """One reverse run against a frozen handover reference (plan 79 §6).

    Lifecycle mirrors :class:`DockingRun`: only distinct fresh camera stamps
    count towards "arrived", a lost/expired observation commands zero, the
    progress window detects a stalled retreat, and every exit is a terminal
    phase the mission maps to its own failure vocabulary.
    """

    def __init__(self, config, reference, now, run_id=''):
        self.run_id = run_id
        self.config = validate_retreat_config(config)
        self.reference = dict(reference)
        self.started = now
        self.last_valid = now
        self.last_stamp = None
        self.stable_since = None
        self.stable_frames = 0
        self.commanded = False
        self.moved = False
        self.best_error = None
        self.best_at = None
        self._yaw_window = deque(maxlen=5)
        self._yaw_at = None
        self._yaw_stamp = None
        self._quality = {}
        self._progress_window = deque()
        self._progress = {}
        self.last = {'phase': 'waiting', 'v': 0.0, 'w': 0.0,
                     'error': None, 'reason': ''}

    def _set(self, phase, reason='', error=None):
        self.last = {'phase': phase, 'v': 0.0, 'w': 0.0,
                     'error': error, 'reason': reason,
                     'observation_filter': dict(self._quality),
                     'progress': dict(self._progress)}
        return phase

    def _reset_stability(self):
        self.stable_since, self.stable_frames = None, 0

    def _filter_yaw(self, sample, now):
        raw_yaw = float(sample['yaw_deg'])
        if self._yaw_window:
            # Circular median around the last accepted angle, including wrap.
            anchor = self._yaw_window[-1]
            center = anchor + statistics.median(
                _wrap_deg(v - anchor) for v in self._yaw_window)
            elapsed = min(self.config['lost_timeout'], max(0., now - self._yaw_at))
            # 6 degrees covers the observed normal PnP noise; add the maximum
            # possible commanded turn since the last accepted frame. Beyond
            # lost_timeout we do not widen the gate to accept a different pose.
            bound = 6.0 + math.degrees(self.config['max_angular_rad_s']) * elapsed
            innovation = abs(_wrap_deg(raw_yaw - center))
            if innovation > bound:
                self._quality = {'accepted': False, 'raw_yaw_deg': raw_yaw,
                                 'filtered_yaw_deg': _wrap_deg(center),
                                 'innovation_deg': innovation, 'bound_deg': bound}
                return None
        if sample['stamp'] != self._yaw_stamp:
            self._yaw_window.append(raw_yaw)
            self._yaw_at, self._yaw_stamp = now, sample['stamp']
        anchor = self._yaw_window[-1]
        filtered = _wrap_deg(anchor + statistics.median(
            _wrap_deg(v - anchor) for v in self._yaw_window))
        self._quality = {'accepted': True, 'raw_yaw_deg': raw_yaw,
                         'filtered_yaw_deg': filtered}
        return dict(sample, yaw_deg=filtered)

    def _progress_metric(self, error):
        # Progress is closing the reference position in the vehicle frame.
        # Raw tag lateral/yaw change during rotation even when the vehicle is
        # returning correctly; summing them can hide real reverse progress.
        # Yaw remains an independent arrival gate in retreat().
        return math.hypot(error['target_forward_m'], error['target_left_m'])

    def _reset_progress(self):
        self.best_error, self.best_at = None, None
        self._progress_window.clear()
        self._progress = {}

    def _stalled(self, error, now, v, motion_distance):
        # A rolling median comparison is not poisoned by one optimistic
        # historic PnP frame. Independent wheel travel detects a stopped chassis
        # even when tag jitter happens to look like forward progress.
        metric = self._progress_metric(error)
        if self.best_error is None or metric < self.best_error * .98:
            self.best_error, self.best_at = metric, now
        window = self._progress_window
        window.append((now, metric, motion_distance))
        while len(window) > 1 and window[1][0] <= now - PROGRESS_WINDOW_SECONDS:
            window.popleft()
        if now - window[0][0] < PROGRESS_WINDOW_SECONDS:
            return False
        first = [r for r in window if r[0] <= window[0][0] + .5]
        last = [r for r in window if r[0] >= now - .5]
        visual_delta = (statistics.median(r[1] for r in first)
                        - statistics.median(r[1] for r in last))
        minimum = max(.001, min(.005, abs(v) * PROGRESS_WINDOW_SECONDS * .1))
        wheel_delta = None
        if all(r[2] is not None for r in first + last):
            wheel_delta = (statistics.median(r[2] for r in last)
                           - statistics.median(r[2] for r in first))
        cause = ('wheel_no_motion' if wheel_delta is not None and wheel_delta < .001
                 else 'visual_no_progress' if visual_delta < minimum else '')
        self._progress = {'window_s': now - window[0][0],
                          'visual_progress_m': visual_delta,
                          'minimum_visual_progress_m': minimum,
                          'wheel_travel_m': wheel_delta,
                          'command_linear_m_s': v, 'cause': cause or None}
        return bool(cause)

    def step(self, sample, now, ready=True, motion_distance=None,
             heading_delta_deg=None):
        c = self.config
        if now - self.last_valid > c['lost_timeout']:
            self._reset_stability()
        if now - self.started > c['max_duration']:
            self._set('timeout', f'超过视觉退出最长时间 {c["max_duration"]:.0f} s')
            return 'timeout', 0.0, 0.0
        if (not ready or not sample
                or sample.get('age', float('inf')) > c['lost_timeout']):
            self._reset_stability()
            self._reset_progress()
            if now - self.last_valid > c['abort_timeout']:
                self._set('lost', f'连续 {c["abort_timeout"]:.0f} s 没有有效标签观测')
                return 'lost', 0.0, 0.0
            self._set('waiting', '等待新鲜标签或传感器数据')
            return 'waiting', 0.0, 0.0
        if (sample.get('stamp') == self.last_stamp
                and now - self.last_valid > c['lost_timeout']):
            self._reset_stability()
            self._reset_progress()
            if now - self.last_valid > c['abort_timeout']:
                self._set('lost', '连续没有推进的标签时间戳')
                return 'lost', 0.0, 0.0
            self._set('waiting', '等待标签时间戳推进')
            return 'waiting', 0.0, 0.0
        # Optical translation remains range/finite checked. Missions provide
        # relative odom heading; the legacy marker-only path still requires
        # both raw and median-filtered geometry to agree on arrival.
        marker_sample = sample
        if heading_delta_deg is not None:
            if (not isinstance(heading_delta_deg, (int, float))
                    or not math.isfinite(heading_delta_deg)
                    or not isinstance(sample.get('yaw_deg'), (int, float))
                    or not math.isfinite(sample['yaw_deg'])):
                self._reset_stability()
                self._reset_progress()
                phase = ('lost' if now - self.last_valid > c['abort_timeout']
                         else 'waiting')
                self._set(phase, '配对里程计相对朝向无效，停车等待')
                return phase, 0., 0.
            # Keep optical translation. A planar tag normal is poorly observed
            # near head-on and cannot supply a reliable differential heading.
            # The mission supplies the short-segment paired-odom rotation from
            # the same frozen reference; never derive a global/map yaw here.
            sample = dict(sample, yaw_deg=_wrap_deg(
                self.reference['yaw_deg'] - heading_delta_deg))
        raw_result = retreat(c, self.reference, sample)
        if raw_result['error'] is not None:
            if heading_delta_deg is None:
                filtered = self._filter_yaw(sample, now)
                self._quality['heading_source'] = 'marker_normal'
            else:
                filtered = sample
                self._quality = {
                    'accepted': True, 'heading_source': 'paired_odom',
                    'raw_yaw_deg': marker_sample['yaw_deg'],
                    'filtered_yaw_deg': sample['yaw_deg'],
                    'odom_yaw_change_deg': heading_delta_deg,
                    'marker_yaw_change_deg': _wrap_deg(
                        marker_sample['yaw_deg'] - self.reference['yaw_deg']),
                    'heading_disagreement_deg': _wrap_deg(
                        marker_sample['yaw_deg'] - sample['yaw_deg']),
                }
            if filtered is None:
                self._reset_stability()
                self._reset_progress()
                phase = ('lost' if now - self.last_valid > c['abort_timeout']
                         else 'waiting')
                self._set(phase, '标签姿态角跳变，停车等待连续可信观测',
                          raw_result['error'])
                return phase, 0.0, 0.0
            result = retreat(c, self.reference, filtered)
            if math.hypot(sample['distance'], sample['lateral']) > c['max_range_m'] + 1e-9:
                result = raw_result
            if (result['phase'] == 'settling'
                    and raw_result['phase'] != 'settling'):
                self._reset_stability()
                self._reset_progress()
                self._set('waiting', '滤波姿态到位，等待原始观测同时达标',
                          raw_result['error'])
                # Accepted source stamps remain live; this wait cannot count
                # towards arrival and the run's total timeout still applies.
                if sample['stamp'] != self.last_stamp:
                    self.last_stamp, self.last_valid = sample['stamp'], now
                return 'waiting', 0.0, 0.0
        else:
            result = raw_result
        error = result['error']
        if result['phase'] == 'waiting' and error is None:
            self._reset_stability()
            self._reset_progress()
            if now - self.last_valid > c['abort_timeout']:
                self._set('lost', result['reason'])
                return 'lost', 0.0, 0.0
            self._set('waiting', result['reason'])
            return 'waiting', 0.0, 0.0
        fresh_stamp = sample['stamp'] != self.last_stamp
        if fresh_stamp:
            self.last_stamp = sample['stamp']
            self.last_valid = now
        if result['phase'] == 'settling':
            self._reset_progress()
            if fresh_stamp:
                if self.stable_since is None:
                    self.stable_since = now
                    self.stable_frames = 0
                self.stable_frames += 1
                if (self.stable_frames >= DISTINCT_FRAMES_FOR_ARRIVAL
                        and now - self.stable_since >= c['stable_seconds']):
                    self._set('returned', '已回到冻结的交接参考并保持稳定', error)
                    return 'returned', 0.0, 0.0
            self._set('settling', '视觉到位，正在保持验证', error)
            return 'settling', 0.0, 0.0
        self._reset_stability()
        if result['phase'] in ('outside_envelope', 'past_target',
                               'reference_mismatch'):
            self._set(result['phase'], result['reason'], error)
            return result['phase'], 0.0, 0.0
        if result['phase'] == 'waiting':
            self._set('waiting', result['reason'])
            return 'waiting', 0.0, 0.0
        if error is not None and fresh_stamp:
            if self._stalled(error, now, result['v'], motion_distance):
                cause = ('轮式里程计未推进（检查低速响应或受阻）'
                         if self._progress['cause'] == 'wheel_no_motion'
                         else '视觉退出位置无进展')
                self._set('stalled',
                          f'{PROGRESS_WINDOW_SECONDS:.0f} s 内{cause}；'
                          f'车体纵向差 {-error["target_forward_m"] * 100:+.1f} cm，'
                          f'车体横向差 {error["target_left_m"] * 100:+.1f} cm，'
                          f'角度差 {error["yaw_deg"]:+.1f}°', error)
                return 'stalled', 0.0, 0.0
        v = min(0.0, float(result['v']))
        w = float(result['w']) if v < 0.0 else 0.0
        self.commanded = self.commanded or v < 0.0
        self.moved = self.moved or v < 0.0
        self._set('retreating', result['reason'], error)
        self.last.update(v=v, w=w)
        return 'retreating', v, w


class CalibrationStore:
    """Stationary (mechanical gap, optical z) measurements and the model."""

    MAX_POINTS = 20

    def __init__(self, path=None, clock=time.time):
        self.path = Path(path or
                         Path.home() / 's100_data/docking_calibration.json')
        self.clock = clock
        self._lock = threading.Lock()
        self.points = []
        self.model = None
        self.error = ''
        if self.path.exists():
            try:
                data = json.loads(self.path.read_text('utf-8'))
                self.points = list(data.get('points') or ())[-self.MAX_POINTS:]
                self.model = data.get('model') or None
            except (OSError, ValueError, TypeError) as error:
                self.error = f'标定文件无效：{error}'

    def snapshot(self):
        with self._lock:
            return {'points': list(self.points), 'model': self.model,
                    'error': self.error}

    def add_point(self, gap_m, z_m, yaw_deg=0.0, margin=None):
        gap, z = float(gap_m), float(z_m)
        if not (math.isfinite(gap) and math.isfinite(z)) or z <= 0:
            raise ValueError('标定观测无效')
        if not 0.0 <= gap <= .30:
            raise ValueError('机械间隙必须在 0～0.30 m 之间')
        if abs(float(yaw_deg)) > 5.0:
            raise ValueError(
                f'标签姿态角 {float(yaw_deg):+.1f}° 太大：标定点要求标签与'
                '相机接近平行，请先摆正再记录')
        with self._lock:
            if self.points and abs(
                    gap - float(self.points[-1]['gap_m'])) < .001:
                raise ValueError(
                    f'这个间隙（{gap * 1000:.0f} mm）与上一点相同：'
                    '标定需要至少 3 个不同的实测间隙（如 80/50/20 mm），'
                    '同一间隙重复记录不能用来拟合 offset')
            self.points.append({
                'gap_m': round(gap, 4), 'z_m': round(z, 4),
                'yaw_deg': round(float(yaw_deg), 2),
                'margin': None if margin is None else round(float(margin), 4),
                'at': self.clock()})
            self.points = self.points[-self.MAX_POINTS:]
            self.persist_locked()
        return len(self.points)

    def remove_last(self):
        with self._lock:
            if not self.points:
                raise ValueError('没有可删除的标定点')
            self.points.pop()
            self.model = None
            self.error = ''
            self.persist_locked()
            return len(self.points)

    def fit(self, config_hash_value):
        with self._lock:
            model = geometry.fit_calibration(
                self.points, config_hash_value, now=self.clock())
            self.model = model
            self.error = model.get('error', '')
            self.persist_locked()
            return model

    def reset(self):
        with self._lock:
            self.points, self.model, self.error = [], None, ''
            try:
                if self.path.exists():
                    self.path.unlink()
            except OSError as error:  # pragma: no cover - disk fault
                self.error = f'标定文件删除失败：{error}'

    def _write(self):
        self.path.parent.mkdir(parents=True, exist_ok=True)
        payload = {'schema_version': 1, 'points': self.points,
                   'model': self.model, 'saved_at': self.clock()}
        temp_path = None
        try:
            with tempfile.NamedTemporaryFile(
                    mode='w', encoding='utf-8', dir=self.path.parent,
                    delete=False) as stream:
                temp_path = stream.name
                json.dump(payload, stream, ensure_ascii=False, indent=2,
                          allow_nan=False)
                stream.flush()
                os.fsync(stream.fileno())
            os.replace(temp_path, self.path)
        finally:
            if temp_path and os.path.exists(temp_path):
                os.unlink(temp_path)

    def persist_locked(self):
        try:
            self._write()
            self.error = ''
        except OSError as error:
            self.error = f'标定文件写入失败：{error}'


class DockingSettings:
    def __init__(self, path=None):
        self.path = Path(path or Path.home() / 's100_data/docking_debug.json')
        self._lock = threading.Lock()
        self.config = dict(DEFAULTS)
        self.mission_entry_yaw_deg = None
        self.revision = 0
        self.profile_revision = 0
        self.error = ''
        self.last_request = ''
        self.review = []
        self.migrated = False
        self.calibration = CalibrationStore(
            self.path.with_name('docking_calibration.json'))
        if self.path.exists():
            self._load()

    def _load(self):
        try:
            raw = json.loads(self.path.read_text('utf-8'))
        except (OSError, ValueError) as error:
            self.error = f'参数文件无效，请重新保存：{error}'
            return
        try:
            if isinstance(raw, dict) and isinstance(raw.get('config'), dict):
                config = raw['config']
                self.mission_entry_yaw_deg = raw.get('mission_entry_yaw_deg')
                if self.mission_entry_yaw_deg is not None:
                    validate_entry_yaw_limit(self.mission_entry_yaw_deg)
                self.revision = int(raw.get('revision') or 1)
                self.profile_revision = int(raw.get('profile_revision', self.revision))
                self.review = list(raw.get('review') or ())
                config, self.migrated = migrate_config(config)
            else:
                config, self.migrated = migrate_config(raw)
                self.revision = 1
                self.profile_revision = 1
        except (ValueError, TypeError) as error:
            self.error = f'参数文件无效，请重新保存：{error}'
            return
        self.config = config
        problems = config_problems(config)
        if problems:
            self.review = problems
            self.error = '参数需要人工复核后重新保存：' + '；'.join(
                item['message'] for item in problems[:3])
        if self.migrated:
            self._backup()
            try:
                self._write(config, self.revision, self.profile_revision, problems)
            except OSError as error:
                self.error = f'参数迁移写回失败：{error}'

    def _backup(self):
        try:
            backup = self.path.with_suffix('.schema1.bak.json')
            if not backup.exists():
                backup.write_bytes(self.path.read_bytes())
        except OSError:
            pass

    def snapshot(self):
        with self._lock:
            return {'config': dict(self.config), 'revision': self.revision,
                    'mission_entry_yaw_deg': self.mission_entry_yaw_deg,
                    'error': self.error, 'last_request': self.last_request,
                    'schema_version': SCHEMA_VERSION,
                    'config_hash': config_hash(self.config),
                    'profile_revision': self.profile_revision,
                    'profile_hash': calibration_config_hash(self.config),
                    'review': list(self.review),
                    'migrated': self.migrated}

    def calibration_snapshot(self, with_config=True):
        state = self.calibration.snapshot()
        if with_config:
            state['status'] = geometry.calibration_status(
                state.get('model'), calibration_config_hash(self.config))
        return state

    def reject(self, request_id, message):
        with self._lock:
            self.last_request, self.error = request_id, message

    def save(self, config, request_id):
        config = validate_config(config)
        with self._lock:
            revision = self.revision + 1
            profile_revision = self.profile_revision
            if calibration_config_hash(config) != calibration_config_hash(self.config):
                profile_revision = revision
            self._write(config, revision, profile_revision, [])
            self.config = config
            self.revision = revision
            self.profile_revision = profile_revision
            self.last_request, self.error = request_id, ''
            self.review = []
            self.migrated = False

    def update_fields(self, updates, request_id, expected_revision=None, *, mission_entry_yaw_deg=None):
        """Atomically update selected settings against an optional revision."""

        if not isinstance(updates, dict) or not updates:
            raise ValueError('至少需要提交一个配置字段')
        unknown = sorted(set(updates) - set(FIELDS))
        if unknown:
            raise ValueError('未知配置字段: ' + ', '.join(unknown))
        with self._lock:
            if (expected_revision is not None
                    and int(expected_revision) != self.revision):
                raise ValueError(
                    f'精停参数版本已变化，当前 revision 为 {self.revision}')
            config = validate_config({**self.config, **updates})
            revision = self.revision + 1
            profile_revision = self.profile_revision
            if calibration_config_hash(config) != calibration_config_hash(
                    self.config):
                profile_revision = revision
            if mission_entry_yaw_deg is None:
                mission_entry_yaw_deg = self.mission_entry_yaw_deg
            else:
                validate_entry_yaw_limit(mission_entry_yaw_deg)
            self._write(config, revision, profile_revision, [], mission_entry_yaw_deg)
            self.mission_entry_yaw_deg = mission_entry_yaw_deg
            self.config = config
            self.revision = revision
            self.profile_revision = profile_revision
            self.last_request = str(request_id or '')
            self.error = ''
            self.review = []
            self.migrated = False

    def _write(self, config, revision, profile_revision, problems, mission_entry_yaw_deg=None):
        payload = {
            'schema_version': SCHEMA_VERSION,
            'revision': revision,
            'profile_revision': profile_revision,
            'saved_at': time.time(),
            'config_hash': config_hash(config),
            'review': problems,
            'config': config,
            'mission_entry_yaw_deg': (self.mission_entry_yaw_deg if mission_entry_yaw_deg is None
                                      else mission_entry_yaw_deg),
        }
        self.path.parent.mkdir(parents=True, exist_ok=True)
        temp_path = None
        try:
            with tempfile.NamedTemporaryFile(
                    mode='w', encoding='utf-8', dir=self.path.parent,
                    delete=False) as stream:
                temp_path = stream.name
                json.dump(payload, stream, ensure_ascii=False, indent=2,
                          allow_nan=False)
                stream.flush()
                os.fsync(stream.fileno())
            os.replace(temp_path, self.path)
        finally:
            if temp_path and os.path.exists(temp_path):
                os.unlink(temp_path)


class CameraPreview:
    """Bounded JPEG frames plus the same-stamp detection overlay.

    Preview and detection are different ROS topics, so at 4 Hz preview the
    newest JPEG almost never carries the same stamp as the newest marker.
    Frames are therefore kept in a short history; a request serves the newest
    frame that *does* have an observation with its exact stamp (one or two
    frames older, still well under the 1 s freshness limit) so the overlay is
    always the same frame as the picture.
    """

    MAX_FRAMES = 12
    MAX_OVERLAYS = 240

    def __init__(self, clock=time.monotonic):
        self.clock = clock
        self.lock = threading.Lock()
        self.until = 0.
        self.frame = None
        self.frames = deque(maxlen=self.MAX_FRAMES)
        self.overlays = {}
        self.overlay_order = deque()

    def update(self, data, source_age=0., stamp=None):
        with self.lock:
            now = self.clock()
            if now > self.until or not 0 <= source_age <= 1.:
                return
            if 0 < len(data) <= 2 * 1024 * 1024:
                data = bytes(data)
                if data.startswith(b'\xff\xd8'):
                    self.frame = (data, now - source_age, stamp)
                    self.frames.append(self.frame)

    def remember(self, stamp, payload):
        """Store the projected overlay keyed by the observation stamp."""

        if not stamp:
            return
        with self.lock:
            self.overlays[str(stamp)] = payload
            self.overlay_order.append(str(stamp))
            while len(self.overlay_order) > self.MAX_OVERLAYS:
                stale = self.overlay_order.popleft()
                self.overlays.pop(stale, None)

    def latest(self):
        with self.lock:
            now = self.clock()
            self.until = now + 2.
            if self.frame and now - self.frame[1] <= 1.:
                return self.frame[0]
        return None

    def latest_detail(self):
        """Newest frame, preferring one with a same-stamp overlay."""

        with self.lock:
            now = self.clock()
            self.until = now + 2.
            usable = [frame for frame in self.frames
                      if now - frame[1] <= 1.]
            if not usable:
                return None
            for data, captured_at, stamp in reversed(usable):
                if stamp and str(stamp) in self.overlays:
                    return {'data': data, 'stamp': stamp,
                            'overlay': self.overlays[str(stamp)],
                            'captured_at': captured_at}
            data, captured_at, stamp = usable[-1]
            return {'data': data, 'stamp': stamp, 'overlay': None,
                    'captured_at': captured_at}
