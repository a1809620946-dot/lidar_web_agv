"""Plan 72 P2: thin orchestration for "navigate → dock → reverse back".

What this module is
-------------------
The *pure* half of the dock mission: phases, the frozen dock context, the
reverse-return path/controller and the failure vocabulary.  It never imports
ROS, never publishes a velocity and never reads the active graph: the
``StationController`` feeds it one map pose and one paired odom pose per control
tick, and publishes whatever ``return_step`` returns through the existing
single velocity exit (``publish_motion``) and stop state machine.

Why it is separate
------------------
Plan 70 §9 asks for a thin ``dock_mission.py`` instead of growing the already
large ``station_demo`` state machine.  Everything that can be decided without a
sensor lives here, so the harness can exercise the reverse law and the failure
matrix without a ROS graph.

Hard rules encoded here (plan 70 §7)
-----------------------------------
* the return segment only ever commands ``v <= 0``; a non-zero angular command
  is only produced together with a negative linear command, never at standstill;
* the distance comes from the recorded inbound trajectory in the **odom**
  frame, never from the camera's target ``z``;
* the goal is the recorded handover pose, verified again in the **map** frame;
* corridor deviation, odom jumps, timeout and distance limits stop the run with
  a specific ``RETURN_*`` code instead of "trying harder" forward;
* an unobserved or unusable rear sector is *not* a clear one: coverage, data
  validity and clearance are separate facts (plan 72 F2);
* the return reference is the pose the vehicle really has after the handover
  rotation, not the pose it arrived with (plan 72 F3);
* a confirmed stop is not a confirmed position: ``AT_DOCK`` also requires a
  fresh paired pose inside the handover envelope (plan 72 F4).
"""

from __future__ import annotations

import hashlib
import json
import math
from simple_follower_ros2.cubic_capture import CubicCapture
import uuid
from dataclasses import dataclass, field

from simple_follower_ros2.docking_debug import (
    DEFAULTS as DOCKING_DEFAULTS,
    FORWARD_STRATEGY,
    LINE_BRAKE,
    LINE_FIELDS,
    LINE_STRATEGY,
    RETREAT_TERMINAL_PHASES,
    VisualRetreatRun,
    retreat_config_from_policy,
    validate_config,
    validate_entry_yaw_limit,
)
from simple_follower_ros2.navigation_controller import SegmentConfig, track_segment
from simple_follower_ros2.path_guidance import brake_bound

SNAPSHOT_SCHEMA = 's100.dock-snapshot/1'

#: Ordered phases of one NAV_DOCK mission.  ``COARSE`` is included so the
#: mission object can be created at start and still say where it came from.
DOCK_PHASES = (
    'COARSE',
    'DOCK_GATE_ALIGN',
    'WAIT_MARKER',
    'DOCKING',
    'DOCK_STOP_CONFIRM',
    'CONVEYOR_TASK',
    # Plan 79 experiment chain (front-camera reverse, no rear sensor):
    'VISUAL_RETREAT',
    'RETREAT_STOP_CONFIRM',
    'RETURN_TURN',
    'RETURN_STOP_CONFIRM',
    # Historical odom-trajectory return (``reverse_only``):
    'RETURN_REVERSE',
    'AT_DOCK',
)

#: Codes that must reach the mission row verbatim (plan 70 §5.2 B).
FAILURE_CODES = frozenset((
    'WAIT_TIMEOUT',
    'WRONG_MARKER',
    'DOCK_FAILED',
    'DOCK_ALIGN_TIMEOUT',
    'DOCK_ENTRY_NOT_MET',
    'DOCK_HANDOVER_UNTRAINED',
    'DOCK_CONFIG_INVALID',
    'DOCK_INTERNAL_ERROR',
    'DOCK_RUN_REJECTED',
    'CONVEYOR_TASK_FAILED',
    'RETURN_BLOCKED',
    'RETURN_POSE_INVALID',
    'RETURN_ODOM_JUMP',
    'RETURN_CORRIDOR_DEVIATION',
    'RETURN_TIMEOUT',
    'RETURN_DISTANCE_LIMIT',
    'RETURN_ABORTED',
    'RETURN_OBSERVATION_INVALID',
    'RETURN_TURN_TIMEOUT',
    'RETURN_TURN_BLOCKED',
    'RETURN_TURN_FAILED',
    # Plan 79: the experiment return keeps its own readable vocabulary so a
    # visual failure is never reported as a rear/odom return failure.
    'RETREAT_REFERENCE_MISSING',
    'RETREAT_MARKER_LOST',
    'RETREAT_OUTSIDE_ENVELOPE',
    'RETREAT_DISTANCE_LIMIT',
    'RETREAT_TIMEOUT',
    'RETREAT_POSITION_MISMATCH',
    'RETREAT_POSE_INVALID',
    'RETREAT_STALLED',
    'RETREAT_ABORTED',
    'STOP_NOT_CONFIRMED',
))

#: The taught dock point is a handover, not the docking target (plan 70 §1).
#: This bound is a sanity check on the *actual* handover position, not a
#: substitute for the exact stop tolerance used by the controller.
HANDOVER_TOLERANCE_M = 0.30

#: Reverse-segment envelope.  The values mirror the existing docking angular
#: cap (0.15 rad/s) and stop limits; they are bounds, not tuned control gains.
RETURN_MAX_ANGULAR_RAD_S = 0.15
#: Handover alignment bound: a fixed part plus the time to turn the initial
#: error at a deliberately pessimistic rate (90 deg -> 46 s, 180 deg -> 78 s).
ALIGN_BASE_TIMEOUT_S = 15.0
ALIGN_MIN_EXPECTED_RATE_RAD_S = 0.05
ALIGN_TOLERANCE_RAD = math.radians(2.)
ALIGN_TRIM_TRIGGER_RAD = math.radians(1.25)
ALIGN_TRIM_LIMIT_RAD = math.radians(4.)
ALIGN_TRIM_STOP_RAD = math.radians(.8)
ALIGN_TRIM_TIMEOUT_S = 2.5
RETURN_MIN_SPEED_M_S = 0.005
LINE_RETURN_NEAR_DISTANCE_M = 0.30
LINE_RETURN_NEAR_SPEED_M_S = 0.03
RETURN_YAW_TOLERANCE_RAD = 0.12
RETURN_ODOM_JUMP_M = 0.30
RETURN_ODOM_JUMP_RAD = 0.80
RETURN_LOOKAHEAD_M = 0.18
RETURN_HEADING_GAIN = 1.6
RETURN_STRAIGHT_DEVIATION_M = 0.02
RETURN_MAX_POINTS = 4000

#: Arrival envelope of the return, in the map frame.  ``tolerance_m`` is the
#: configured progress stopping band; a real arrival is never tighter than this,
#: so the final verification uses the same bound as the driving check.
RETURN_ARRIVAL_TOLERANCE_M = 0.10

#: Rear sweep admission (plan 72 F2, refined by the plan-76 recheck R1).
#: "No observation" and "clear" are two different facts: a sector that is
#: outside the declared field of view, or that only contains unusable samples,
#: is never reported as clear.  The aggregate usable fraction is only a floor;
#: the decision is made from the angular *coverage* of the sweep, because a
#: single usable sliver (or usable side edges around a blind centre) can make
#: the fraction look healthy while the reverse corridor itself is unobserved.
#:
#: ``REAR_KEY_HALF_ANGLE_RAD`` is the straight-back corridor that must be
#: observed: +/-30 deg is about the vehicle half-width (~0.17 m) seen from the
#: 0.30 m stop envelope.  ``REAR_MAX_BLIND_GAP_RAD`` bounds any contiguous
#: unobserved arc in the outer sweep; ``REAR_KEY_MAX_BLIND_GAP_RAD`` is the
#: tighter bound inside the key corridor.  A single dropped beam is not a blind
#: region, a contiguous arc is.
REAR_MIN_USABLE_RATIO = 0.25
REAR_MIN_USABLE_SAMPLES = 6
REAR_KEY_HALF_ANGLE_RAD = math.radians(30.0)
REAR_MAX_BLIND_GAP_RAD = math.radians(15.0)
REAR_KEY_MAX_BLIND_GAP_RAD = math.radians(5.0)

_SNAPSHOT_VOLATILE = ('created_at', 'frozen_at', 'implementation_id',
                      'snapshot_hash')


class DockMissionError(ValueError):
    """Invalid dock snapshot / mission configuration."""


def _finite(value):
    return (not isinstance(value, bool)
            and isinstance(value, (int, float))
            and math.isfinite(float(value)))


def wrap_angle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def _canonical(payload):
    return json.dumps(payload, sort_keys=True, separators=(',', ':'),
                      ensure_ascii=False, allow_nan=False)


def dock_snapshot_hash(snapshot):
    """Stable hash of everything that changes what the mission executes.

    Volatile bookkeeping (``created_at``, ``implementation_id``) is excluded so
    a preview and the creation a few seconds later agree, while any real change
    in the bound profile, handover or return bounds changes the hash.
    """

    if not isinstance(snapshot, dict):
        raise DockMissionError('码头快照必须是对象')
    data = {key: value for key, value in snapshot.items()
            if key not in _SNAPSHOT_VOLATILE}
    return hashlib.sha256(_canonical(data).encode('utf-8')).hexdigest()[:16]


def dock_sequence_hash(legs):
    """Bind ordered coarse route and dock snapshot hashes to the preview."""
    return dock_snapshot_hash({'legs': [
        [leg['route']['route_hash'], (leg['dock'] or {}).get('snapshot_hash')]
        for leg in legs
    ]})


#: Plan 79: turning at the handover area after the visual retreat.  The rate is
#: only a bound -- the policy freezes the actual value.  The tolerance matches
#: the handover alignment (2°) plus one degree for the post-stop check.
RETURN_TURN_TOLERANCE_RAD = math.radians(2.0)
RETURN_TURN_VERIFY_TOLERANCE_RAD = math.radians(3.0)
RETURN_TURN_MIN_BUDGET_S = 5.0
#: A visual reference that is not farther than this beyond the docked target
#: cannot describe a reverse segment; refusing is safer than a zero-length run.
RETREAT_MIN_TRAVEL_M = 0.03

#: ``reverse_only`` and ``visual_reverse_experiment`` are the only two return
#: modes.  Kept in sync with ``topology.DOCK_RETURN_MODES`` on purpose: this
#: module must stay importable without the topology layer.
RETURN_MODES = ('reverse_only', 'visual_reverse_experiment')
RETURN_SCENES = ('lab_clear_corridor',)
RETURN_ROTATION_POLICIES = ('lab_taught_clear_area',)


def _return_policy(value):
    if not isinstance(value, dict):
        raise DockMissionError('码头返航配置必须是对象')
    mode = str(value.get('mode') or '')
    policy = {
        'mode': mode,
        'scene': str(value.get('scene') or 'lab_clear_corridor'),
        'max_distance_m': value.get('max_distance_m'),
        'speed_m_s': value.get('speed_m_s'),
        'near_speed_m_s': value.get('near_speed_m_s', 0.005),
        'tolerance_m': value.get('tolerance_m'),
        'timeout_s': value.get('timeout_s'),
        'max_lateral_error_m': value.get('max_lateral_error_m'),
        'max_angular_rad_s': value.get('max_angular_rad_s', 0.08),
        'visual_distance_tolerance_m': value.get(
            'visual_distance_tolerance_m', 0.03),
        'visual_lateral_tolerance_m': value.get(
            'visual_lateral_tolerance_m', 0.03),
        'visual_yaw_tolerance_deg': value.get(
            'visual_yaw_tolerance_deg', 5.0),
        'turn_yaw': value.get('turn_yaw'),
        'turn_rate_rad_s': value.get('turn_rate_rad_s', 0.10),
        'turn_timeout_s': value.get('turn_timeout_s', 60.0),
        'rotation_policy': str(
            value.get('rotation_policy') or 'lab_taught_clear_area'),
    }
    if policy['mode'] not in RETURN_MODES:
        raise DockMissionError('返航方式只能是 ' + ' 或 '.join(RETURN_MODES))
    if policy['mode'] == 'visual_reverse_experiment':
        if policy['scene'] not in RETURN_SCENES:
            raise DockMissionError('视觉退出场景只能是 ' + ' 或 '.join(RETURN_SCENES))
        if policy['rotation_policy'] not in RETURN_ROTATION_POLICIES:
            raise DockMissionError(
                '交接区转向前提只能是 ' + ' 或 '.join(RETURN_ROTATION_POLICIES))
    for key, low, high in (
            ('max_distance_m', 0.05, 10.0),
            ('speed_m_s', 0.005, 0.10),
            ('near_speed_m_s', 0.002, 0.05),
            ('tolerance_m', 0.01, 0.30),
            ('timeout_s', 5.0, 600.0),
            ('max_lateral_error_m', 0.02, 0.50),
            ('max_angular_rad_s', 0.02, 0.30),
            ('visual_distance_tolerance_m', 0.005, 0.15),
            ('visual_lateral_tolerance_m', 0.005, 0.15),
            ('visual_yaw_tolerance_deg', 0.5, 20.0),
            ('turn_rate_rad_s', 0.02, 0.30),
            ('turn_timeout_s', 5.0, 300.0)):
        if not _finite(policy[key]) or not low <= float(policy[key]) <= high:
            raise DockMissionError(f'码头返航参数 {key} 超出允许范围')
        policy[key] = float(policy[key])
    if policy['near_speed_m_s'] > policy['speed_m_s'] + 1e-9:
        raise DockMissionError('视觉退出接近终点速度不能大于退出速度')
    turn_yaw = policy['turn_yaw']
    if turn_yaw in ('', None):
        policy['turn_yaw'] = None
    else:
        if not _finite(turn_yaw) or abs(float(turn_yaw)) > math.pi + 1e-6:
            raise DockMissionError('退出转向朝向必须是 -π～π 的有限数值')
        if policy['mode'] != 'visual_reverse_experiment':
            raise DockMissionError('只有视觉退出实验模式支持退出转向')
        policy['turn_yaw'] = float(turn_yaw)
    return policy


def validate_dock_snapshot(snapshot, node_id=None):
    """Range/shape check shared by creation, start and the controller.

    Returns a normalized copy.  A mission must never start from a dock record
    that only *looks* complete: a missing marker size or a ``None`` handover
    yaw is refused here instead of becoming zero somewhere far from the UI.
    """

    if not isinstance(snapshot, dict):
        raise DockMissionError('码头任务快照缺失')
    if snapshot.get('schema') != SNAPSHOT_SCHEMA:
        raise DockMissionError(
            f'码头任务快照 schema 不匹配: {snapshot.get("schema")!r}')
    dock_id = str(snapshot.get('node_id') or '')
    if not dock_id:
        raise DockMissionError('码头任务快照缺少 node_id')
    if node_id is not None and dock_id != str(node_id):
        raise DockMissionError(
            f'码头任务快照属于 {dock_id}，不是终点 {node_id}')
    profile = snapshot.get('profile')
    if not isinstance(profile, dict):
        raise DockMissionError('码头任务快照缺少绑定的精停配置')
    if not str(profile.get('id') or ''):
        raise DockMissionError('码头任务快照缺少 profile id')
    params = profile.get('params')
    if not isinstance(params, dict) or not params:
        raise DockMissionError('码头任务快照缺少完整精停参数')
    strategy = profile.get('forward_strategy', FORWARD_STRATEGY)
    if strategy not in (FORWARD_STRATEGY, LINE_STRATEGY):
        raise DockMissionError('码头任务快照的精停策略无效')
    if strategy == LINE_STRATEGY:
        required_line_fields = LINE_FIELDS - {
            'v2_return_speed', 'line_entry_lateral_limit_m'}
        if not required_line_fields.issubset(params):
            raise DockMissionError('精停 V2 缺少已绑定的动力参数，请重新绑定码头')
        try:
            # The entry admission threshold was added after snapshot schema 1.
            # Old bound profiles and missions remain valid with its safe
            # historical default, while newly built snapshots freeze the live
            # settings value into this field.
            validate_config({
                **DOCKING_DEFAULTS,
                **params,
                'line_entry_lateral_limit_m': params.get(
                    'line_entry_lateral_limit_m',
                    DOCKING_DEFAULTS['line_entry_lateral_limit_m']),
            })
        except ValueError as error:
            raise DockMissionError(f'精停 V2 参数无效：{error}') from error
    for key in ('marker_id', 'marker_size', 'target_distance'):
        if key not in params:
            raise DockMissionError(f'精停参数缺少 {key}')
    if not _finite(params.get('marker_size')) or float(
            params['marker_size']) <= 0:
        raise DockMissionError('精停参数 marker_size 无效')
    target_z = profile.get('target_z')
    if not _finite(target_z) or float(target_z) <= 0:
        raise DockMissionError('码头任务快照缺少有效 target_z')
    handover = snapshot.get('handover')
    if not isinstance(handover, dict):
        raise DockMissionError('码头任务快照缺少交接配置')
    if not _finite(handover.get('yaw')):
        raise DockMissionError('码头交接朝向未示教，不能执行 NAV_DOCK')
    wait = snapshot.get('wait_timeout_s')
    if not _finite(wait) or not 1.0 <= float(wait) <= 120.0:
        raise DockMissionError('码头等标签窗口必须在 1～120 s')
    if 'entry_yaw_limit_deg' in handover:
        try:
            validate_entry_yaw_limit(handover['entry_yaw_limit_deg'])
        except ValueError as error:
            raise DockMissionError(str(error)) from error
    _return_policy(snapshot.get('return'))
    for key in ('map_id',):
        if not str(snapshot.get(key) or ''):
            raise DockMissionError(f'码头任务快照缺少 {key}')
    for key in ('node_x', 'node_y'):
        if not _finite(snapshot.get(key)):
            raise DockMissionError(f'码头任务快照缺少 {key}')
    return snapshot


def build_dock_snapshot(*, node_id, node_x, node_y, map_id, map_revision,
                        graph_revision, profile, handover_yaw, wait_timeout_s,
                        return_policy, implementation_id='', now=None,
                        forward_strategy=FORWARD_STRATEGY, entry_yaw_limit_deg=None):
    """Assemble the frozen snapshot from the bound profile and node data.

    ``profile`` is the stored ``dock_profiles`` record (params + source
    identity).  The full parameter dict is embedded, so a later edit of the
    saved docking config cannot change a mission that already exists.
    """

    params = dict(profile.get('params') or {})
    snapshot = {
        'schema': SNAPSHOT_SCHEMA,
        'node_id': str(node_id),
        'node_x': float(node_x),
        'node_y': float(node_y),
        'map_id': str(map_id),
        'map_revision': int(map_revision),
        'graph_revision': int(graph_revision),
        'profile': {
            'id': str(profile.get('id')),
            'revision': int(profile.get('revision') or 0),
            'source_revision': int(profile.get('source_revision') or 0),
            'source_hash': str(profile.get('source_hash') or ''),
            'params': params,
            'target_z': profile.get('target_z'),
            'calibration': profile.get('calibration') or {},
        },
        'handover': {'yaw': (None if handover_yaw is None
                             else float(handover_yaw))},
        'wait_timeout_s': float(wait_timeout_s),
        'return': _return_policy(return_policy),
        'marker': {
            'id': params.get('marker_id'),
            'size': params.get('marker_size'),
        },
        'implementation_id': str(implementation_id or ''),
        'created_at': (float(now) if now is not None else 0.0),
    }
    if entry_yaw_limit_deg is not None:
        snapshot['handover']['entry_yaw_limit_deg'] = entry_yaw_limit_deg
    if forward_strategy != FORWARD_STRATEGY:
        snapshot['profile']['forward_strategy'] = forward_strategy
    validate_dock_snapshot(snapshot, node_id=node_id)
    snapshot['snapshot_hash'] = dock_snapshot_hash(snapshot)
    return snapshot


# ----------------------------------------------------------------------
# Reverse path
# ----------------------------------------------------------------------
class ReversePath:
    """The recorded inbound trajectory, traversed backwards in odom.

    Points are ``(x, y)`` in the odom frame from the handover pose to the final
    docked pose.  ``s`` is measured from the handover, so returning means
    driving ``s`` from ``length`` back to zero.  The map frame is only used for
    the final verification, exactly like plan 70 §7.3 requires.
    """

    def __init__(self, points, straight_deviation_limit=RETURN_STRAIGHT_DEVIATION_M):
        cleaned = []
        for item in points or ():
            try:
                x, y = float(item[0]), float(item[1])
            except (TypeError, ValueError):
                continue
            if not (math.isfinite(x) and math.isfinite(y)):
                continue
            if cleaned and math.hypot(x - cleaned[-1][0],
                                      y - cleaned[-1][1]) < 1e-6:
                continue
            cleaned.append((x, y))
        if not cleaned:
            raise DockMissionError('入港轨迹为空，无法生成倒车路径')
        if len(cleaned) == 1:
            cleaned.append(cleaned[0])
        self.points = tuple(cleaned)
        cumulative = [0.0]
        for index in range(1, len(self.points)):
            previous, current = self.points[index - 1], self.points[index]
            cumulative.append(cumulative[-1] + math.hypot(
                current[0] - previous[0], current[1] - previous[1]))
        self.cumulative = tuple(cumulative)
        self.length = cumulative[-1]
        start, end = self.points[0], self.points[-1]
        chord = math.hypot(end[0] - start[0], end[1] - start[1])
        self.straight_deviation_m = 0.0
        if chord <= 1e-9:
            self.straight_deviation_m = 0.0
        else:
            ux, uy = (end[0] - start[0]) / chord, (end[1] - start[1]) / chord
            for x, y in self.points:
                dx, dy = x - start[0], y - start[1]
                self.straight_deviation_m = max(
                    self.straight_deviation_m, abs(-uy * dx + ux * dy))
        self.straight = self.straight_deviation_m <= float(
            straight_deviation_limit)

    def nearest(self, pose):
        """``(s, lateral)`` of the closest point on the recorded polyline.

        Every segment is projected and the *closest projection* wins, so ``s`` is
        always the arc length of the segment that was really measured.  The
        earlier version first picked the nearest vertex and then accumulated its
        own cumulative distance, which double-counted when the nearest vertex was
        an end point (plan 72 F5).

        ``lateral`` is signed in the *forward* driving convention (left
        positive while entering), so the same sign means the same physical side
        on the way back.
        """

        x, y = float(pose[0]), float(pose[1])
        best = None
        for index in range(len(self.points) - 1):
            ax, ay = self.points[index]
            bx, by = self.points[index + 1]
            segment = math.hypot(bx - ax, by - ay)
            if segment <= 1e-9:
                continue
            ux, uy = (bx - ax) / segment, (by - ay) / segment
            dx, dy = x - ax, y - ay
            projection = max(0.0, min(segment, dx * ux + dy * uy))
            offset = math.hypot(ax + ux * projection - x,
                                ay + uy * projection - y)
            if best is None or offset < best[0] - 1e-12:
                best = (offset, index, projection, -uy * dx + ux * dy)
        if best is None:
            # A degenerate path (all points identical) has no direction, so the
            # only honest answer is "at the start of the path, on the axis".
            return 0.0, 0.0
        _offset, index, projection, lateral = best
        return self.cumulative[index] + projection, lateral

    def point_at(self, s):
        s = max(0.0, min(self.length, float(s)))
        for index in range(1, len(self.points)):
            if s <= self.cumulative[index] or index == len(self.points) - 1:
                start, end = self.points[index - 1], self.points[index]
                span = self.cumulative[index] - self.cumulative[index - 1]
                if span <= 1e-9:
                    return end
                ratio = (s - self.cumulative[index - 1]) / span
                return (start[0] + (end[0] - start[0]) * ratio,
                        start[1] + (end[1] - start[1]) * ratio)
        return self.points[-1]


# ----------------------------------------------------------------------
# Dock context / mission
# ----------------------------------------------------------------------
@dataclass(frozen=True)
class DockContext:
    mission_id: str
    node_id: str
    node_x: float
    node_y: float
    map_id: str
    map_revision: int
    graph_revision: int
    profile_id: str
    profile_revision: int
    profile_source_revision: int
    profile_source_hash: str
    profile_params: dict = field(default_factory=dict)
    target_z: float = 0.0
    handover_yaw: float = 0.0
    wait_timeout_s: float = 10.0
    return_policy: dict = field(default_factory=dict)
    marker_id: object = None
    marker_size: object = None
    snapshot_hash: str = ''
    forward_strategy: str = FORWARD_STRATEGY
    entry_yaw_limit_deg: float | None = None

    @classmethod
    def from_snapshot(cls, snapshot, mission_id=''):
        validate_dock_snapshot(snapshot)
        profile = snapshot['profile']
        policy = _return_policy(snapshot['return'])
        return cls(
            mission_id=str(mission_id or ''),
            node_id=str(snapshot['node_id']),
            node_x=float(snapshot['node_x']),
            node_y=float(snapshot['node_y']),
            map_id=str(snapshot['map_id']),
            map_revision=int(snapshot['map_revision']),
            graph_revision=int(snapshot['graph_revision']),
            profile_id=str(profile['id']),
            profile_revision=int(profile.get('revision') or 0),
            profile_source_revision=int(profile.get('source_revision') or 0),
            profile_source_hash=str(profile.get('source_hash') or ''),
            profile_params=dict(profile.get('params') or {}),
            target_z=float(profile.get('target_z') or 0.0),
            handover_yaw=float(snapshot['handover']['yaw']),
            entry_yaw_limit_deg=snapshot['handover'].get('entry_yaw_limit_deg'),
            wait_timeout_s=float(snapshot['wait_timeout_s']),
            return_policy=policy,
            marker_id=(snapshot.get('marker') or {}).get('id'),
            marker_size=(snapshot.get('marker') or {}).get('size'),
            snapshot_hash=str(snapshot.get('snapshot_hash')
                              or dock_snapshot_hash(snapshot)),
            forward_strategy=profile.get('forward_strategy', FORWARD_STRATEGY),
        )

    def runtime_config(self):
        """The frozen docking parameters plus the resolved target distance."""

        config = dict(self.profile_params)
        config.setdefault(
            'line_entry_lateral_limit_m',
            DOCKING_DEFAULTS['line_entry_lateral_limit_m'])
        config['target_distance'] = float(self.target_z)
        return config

    @property
    def experimental_return(self):
        """True for the plan-79 front-camera reverse experiment."""

        return (self.forward_strategy != LINE_STRATEGY
                and self.return_policy.get('mode') == 'visual_reverse_experiment')

    @property
    def line_return_speed(self):
        return float(self.profile_params.get(
            'v2_return_speed', DOCKING_DEFAULTS['v2_return_speed']))

    @property
    def line_return_braking_distance(self):
        return brake_bound(self.line_return_speed, LINE_BRAKE)

    @property
    def turn_yaw(self):
        return self.return_policy.get('turn_yaw')

    def retreat_config(self):
        """Frozen retreat controller parameters for this mission."""

        return retreat_config_from_policy(self.return_policy,
                                          self.profile_params)


@dataclass
class ReturnPoseRecovery:
    """One reverse leg's zero-speed holds, independent of the path and its clock."""

    attempts: int = 0
    recovered: int = 0
    total_s: float = 0.
    started: float | None = None
    zero_stamp: float = 0.
    last_progress_mono: float = 0.
    last_progress_stamp: float = 0.
    first_fresh_stamp: float | None = None
    quiet_after_stamp: float = 0.
    quiet_since: float | None = None
    quiet_stamp: float = 0.


class DockMission:
    """One NAV_DOCK mission's orchestration state.

    The controller calls the phase helpers in order and checks ``failure`` after
    every call.  Nothing here writes mission state: the controller owns the
    persistence layer and the single stop state machine.
    """

    def __init__(self, snapshot, mission_id='', clock=None, now=None):
        self.context = DockContext.from_snapshot(snapshot, mission_id=mission_id)
        self.clock = clock or (lambda: 0.0)
        self.phase = 'COARSE'
        self.failure = None
        self.message = ''
        self.entered_at = self.clock() if now is None else float(now)
        self.handover_map = None      # (x, y, yaw)
        self.handover_odom = None     # (x, y, yaw)
        #: ``pre_align`` until the gate rotation is proven stopped, then
        #: ``aligned``.  The return reference is only trustworthy when it is the
        #: post-alignment pose (plan 72 F3).
        self.handover_source = 'pre_align'
        self.final_map = None
        self.final_odom = None
        self.inbound = []             # [(x, y)] odom
        self.docking_run_id = ''
        self.docking_started_at = None
        self.return_run_id = ''
        self.return_path = None
        self.return_mode = (
            LINE_STRATEGY if self.context.forward_strategy == LINE_STRATEGY
            else 'visual_reverse' if self.context.experimental_return else None)
        self.return_started_at = None
        self.return_distance = 0.0
        self._return_last = None
        #: Plan 79: the marker observation frozen at the handover, plus the
        #: map/odom pair it was captured with.  Never moved by later frames.
        self.visual_reference = None
        self.retreat_run = None
        self.retreat_distance = 0.0
        self._retreat_last = None
        self.retreat_started_at = None
        self.retreat_pose_wait_since = None
        self.retreat_pose_wait_total = 0.0
        self.retreat_pose_wait_count = 0
        self.retreat_pose_wait_reason = None
        self.turn_target = None
        self.turn_started_at = None
        self.turn_actual = None
        self._turn_deadline = None
        #: Plan 81 P2: the first *blocked* tick of the turn.  The controller's
        #: scan gate returns before ``turn_step``, so the wait has to carry the
        #: deadline itself; any real turn step clears it again.
        self._turn_blocked_since = None
        self._align_deadline = None
        self._align_near_direction = None
        self.align_trim_error = None
        self._align_trim_odom_target = None
        #: The same wait bookkeeping for the handover gate rotation, which has
        #: the same "blocked branch skips the bound" failure mode.
        self._align_blocked_since = None
        self._wait_deadline = None
        self.docking_starts = 0
        self.return_starts = 0

    # -- generic --------------------------------------------------------
    def _set_phase(self, phase, now=None):
        self.phase = phase
        self.entered_at = self.clock() if now is None else float(now)
        return phase

    def fail(self, code, message='', root_cause=None):
        """Mark the mission failed, keeping the actionable nested cause.

        Plan 112 S1: the outer code stays the task-level reason
        (``RETREAT_REFERENCE_MISSING``), while ``root_cause`` records the
        specific prerequisite that failed (``CAMERA_NOT_READY``,
        ``SEARCH_BUDGET_EXHAUSTED``, ...) so the UI and task row do not bury it
        inside a free-text message.
        """
        code = str(code or 'DOCK_INTERNAL_ERROR')
        if code not in FAILURE_CODES:
            code = 'DOCK_INTERNAL_ERROR'
        self.failure = {'code': code, 'message': str(message or code),
                        'phase': self.phase,
                        'root_cause': (str(root_cause) if root_cause else '')}
        self.phase = 'FAILED'
        self.message = str(message or code)
        return self.failure

    # -- conditions -----------------------------------------------------
    def entry_conditions(self, *, goal_is_dock, stopped, mission_kind,
                         marker_ok):
        """The four business conditions (plan 70 §3), evaluated once.

        Returns ``(ok, missing)``; ``missing`` names what is absent so the
        controller can report a specific failure instead of a generic one.
        """

        missing = []
        if not goal_is_dock:
            missing.append('goal_not_dock')
        if not stopped:
            missing.append('dock_not_stopped')
        if mission_kind != 'NAV_DOCK':
            missing.append('mission_kind')
        if not marker_ok:
            missing.append('marker_not_ready')
        return (not missing), missing

    # -- phase 1: handover ---------------------------------------------
    def begin_align(self, map_pose, odom_pose, now):
        """Capture the handover in both frames and start the yaw alignment.

        This pose is provisional: the gate rotation happens *after* it, so the
        return reference is frozen again by :meth:`refreeze_handover` once that
        rotation is proven stopped (plan 72 F3).
        """

        self._set_phase('DOCK_GATE_ALIGN', now)
        self.handover_map = (float(map_pose[0]), float(map_pose[1]),
                             float(map_pose[2]))
        self.handover_odom = (float(odom_pose[0]), float(odom_pose[1]),
                              float(odom_pose[2]))
        self.handover_source = 'pre_align'
        self.inbound = [(self.handover_odom[0], self.handover_odom[1])]
        # The bound scales with the angle actually to be turned: a fixed 15 s
        # cannot cover a 90 deg gate rotation at the measured chassis rate
        # (mission-64eafb2ad36b4918 timed out 3.3 deg short of the target).
        turn = abs(wrap_angle(self.context.handover_yaw - float(map_pose[2])))
        self._align_deadline = (float(now) + ALIGN_BASE_TIMEOUT_S
                                + turn / ALIGN_MIN_EXPECTED_RATE_RAD_S)
        self._align_blocked_since = None
        self._align_near_direction = None
        self.align_trim_error = None
        self._align_trim_odom_target = None
        return self.phase

    def refreeze_handover(self, map_pose, odom_pose, now=None):
        """Freeze the *actual* handover after the gate rotation is stopped.

        Plan 72 F3: ``begin_align`` records the pose the vehicle arrived with,
        but the taught ``handover_yaw`` is reached by rotating in place.  The
        return must start from the pose that really exists when the dock phase
        begins -- otherwise the straight-reverse reference, the recorded inbound
        trajectory and the final yaw check all describe a heading the vehicle no
        longer has.

        Returns ``(ok, code, message)``.  On failure the mission is already
        marked failed and no motion may follow.
        """

        if self.phase not in ('DOCK_GATE_ALIGN', 'WAIT_MARKER'):
            self.fail('DOCK_INTERNAL_ERROR',
                      f'阶段 {self.phase} 不能重设交接位姿')
            return False, self.failure['code'], self.message
        if not _pose(map_pose) or not _pose(odom_pose):
            self.fail('RETURN_POSE_INVALID',
                      '对齐后交接位姿不可用，缺少可靠返航基准')
            return False, self.failure['code'], self.message
        error = math.hypot(float(map_pose[0]) - self.context.node_x,
                           float(map_pose[1]) - self.context.node_y)
        if error > HANDOVER_TOLERANCE_M:
            message = (f'对齐后交接位偏离示教码头 {error:.3f} m，超过 '
                       f'{HANDOVER_TOLERANCE_M:.2f} m，返航目标不可信')
            self.fail('RETURN_POSE_INVALID', message)
            return False, self.failure['code'], self.message
        self.handover_map = (float(map_pose[0]), float(map_pose[1]),
                             float(map_pose[2]))
        self.handover_odom = (float(odom_pose[0]), float(odom_pose[1]),
                              float(odom_pose[2]))
        self.handover_source = 'aligned'
        # The inbound trajectory starts *here*: the gate rotation is not part of
        # the reverse path, and a pre-rotation point would bend it.
        self.inbound = [(self.handover_odom[0], self.handover_odom[1])]
        if now is not None:
            self._align_deadline = max(float(now), self._align_deadline or 0.0)
        return True, '', ''

    def check_stopped_alignment(self, map_pose, odom_pose, now):
        """Decide on one short turn before freezing a line-dock handover."""

        if (self.phase != 'DOCK_GATE_ALIGN' or not _pose(map_pose)
                or not _pose(odom_pose) or not _pose(self.handover_map)
                or not _pose(self.handover_odom)):
            self.fail('RETURN_POSE_INVALID', '交接停稳复核缺少可靠的地图和融合位姿')
            return {'action': 'reject'}
        error = wrap_angle(self.context.handover_yaw - map_pose[2])
        # Compare increments: the map and odom frames can have different origins.
        correction = wrap_angle(map_pose[2] - self.handover_map[2]
                                - odom_pose[2] + self.handover_odom[2])
        result = {'error_deg': round(math.degrees(error), 3),
                  'map_odom_delta_deg': round(math.degrees(correction), 3),
                  'after_trim': self.align_trim_error is not None}
        distance = math.hypot(map_pose[0] - self.context.node_x,
                              map_pose[1] - self.context.node_y)
        if distance > HANDOVER_TOLERANCE_M:
            self.fail('RETURN_POSE_INVALID', f'交接停稳偏离示教码头 {distance:.3f} m')
        elif (self.align_trim_error is None
              and ALIGN_TRIM_TRIGGER_RAD < abs(error) <= ALIGN_TRIM_LIMIT_RAD
              and abs(correction) <= ALIGN_TOLERANCE_RAD
              and now < self._align_deadline):
            self.align_trim_error = error
            self._align_trim_odom_target = wrap_angle(odom_pose[2] + error)
            self._align_deadline = min(self._align_deadline, now + ALIGN_TRIM_TIMEOUT_S)
            return dict(result, action='trim')
        elif abs(error) > ALIGN_TOLERANCE_RAD:
            self.fail('DOCK_ENTRY_NOT_MET',
                      f'交接停稳后朝向偏差 {math.degrees(error):.2f}° 超过 2°，'
                      f'地图与融合转角差 {math.degrees(correction):.2f}°')
        return dict(result, action='reject' if self.failure else 'accept')

    def align_step(self, now, yaw, max_rate=RETURN_MAX_ANGULAR_RAD_S,
                   *, odom_yaw=None, wheel_wz=0.):
        """``(w, done, code)`` for the handover yaw alignment.

        This is the only place the mission may rotate at standstill: it happens
        at the handover point *before* entering the dock, not during the return.
        """

        self._align_blocked_since = None
        error = wrap_angle(self.context.handover_yaw - float(yaw))
        if not math.isfinite(error):
            return 0., False, 'RETURN_POSE_INVALID'
        if self.align_trim_error is not None:
            if not _finite(odom_yaw):
                return 0., False, 'RETURN_POSE_INVALID'
            local_error = wrap_angle(self._align_trim_odom_target - odom_yaw)
            if (abs(wrap_angle(error - local_error)) > ALIGN_TOLERANCE_RAD
                    or max(abs(error), abs(local_error)) > ALIGN_TRIM_LIMIT_RAD):
                return 0., False, 'DOCK_ENTRY_NOT_MET'
            # Stop at the first frame reaching the band or crossing the target
            # in either frame. Never chase a sign reversal on the trim.
            direction = math.copysign(1., self.align_trim_error)
            if min(error * direction, local_error * direction) <= ALIGN_TRIM_STOP_RAD:
                return 0., True, ''
        elif abs(error) <= ALIGN_TOLERANCE_RAD:
            return 0., True, ''
        if now >= (self._align_deadline or 0.0):
            return 0.0, False, 'DOCK_ALIGN_TIMEOUT'
        rate = max_rate if abs(error) > math.radians(10.0) else max_rate * 0.4
        if self.context.forward_strategy == LINE_STRATEGY:
            # Keep breakaway torque for the casters, then slow near the goal.
            if self.align_trim_error is not None:
                rate = min(rate, .07 if abs(wheel_wz) > .03 else .085)
            elif abs(error) <= math.radians(10.):
                # A late TF update can skip the entire stop band. Stop and
                # recheck instead of reversing while the wheels are moving.
                if self._align_near_direction is None:
                    self._align_near_direction = math.copysign(1., error)
                elif error * self._align_near_direction < 0.:
                    return 0., True, ''
                if abs(wheel_wz) > .03:
                    rate = min(rate, .07 + .03 * abs(error) / math.radians(6.))
        return (rate if error > 0 else -rate), False, ''

    def align_wait(self, now, reason=''):
        """One *blocked* handover-alignment tick: zero, but the bound runs.

        Same failure mode as :meth:`turn_wait` (plan 81 P2): the controller's
        scan gate returns before :meth:`align_step`, so ``DOCK_ALIGN_TIMEOUT``
        was unreachable while an obstacle persisted and the mission waited
        forever with the slot owned.  The alignment stays resumable until
        ``_align_deadline`` and then fails with the existing timeout code.
        """

        result = {'phase': self.phase, 'code': '', 'message': '',
                  'blocked': True, 'w': 0.0,
                  'reason': str(reason or ''), 'waiting_s': 0.0}
        if self.failure is not None:
            result.update(code=self.failure['code'],
                          message=self.failure['message'])
            return result
        if self.phase != 'DOCK_GATE_ALIGN':
            self.fail('DOCK_INTERNAL_ERROR', f'阶段 {self.phase} 不能对齐')
            result.update(code=self.failure['code'],
                          message=self.failure['message'])
            return result
        now = float(now)
        if self._align_blocked_since is None:
            self._align_blocked_since = now
        result['waiting_s'] = round(now - self._align_blocked_since, 3)
        if now >= (self._align_deadline or 0.0):
            self.fail('DOCK_ALIGN_TIMEOUT',
                      '交接朝向对齐等待转动净空超时：'
                      f'{result["waiting_s"]:.1f} s 受阻，'
                      f'{result["reason"] or "雷达未给出净空"}')
            result.update(code=self.failure['code'],
                          message=self.failure['message'])
        return result

    def begin_wait(self, now):
        self._set_phase('WAIT_MARKER', now)
        self._wait_deadline = float(now) + self.context.wait_timeout_s
        return self.phase

    def wait_expired(self, now):
        return now >= (self._wait_deadline or 0.0)

    # -- phase 2: docking ----------------------------------------------
    def begin_docking(self, run_id, now):
        self._set_phase('DOCKING', now)
        self.docking_run_id = str(run_id or '')
        self.docking_started_at = float(now)
        self.docking_starts += 1
        return self.phase

    def note_inbound(self, odom_pose, odom_valid=True):
        """Record the actual inbound trajectory (bounded, deduplicated)."""

        if not odom_valid or odom_pose is None:
            return
        x, y = float(odom_pose[0]), float(odom_pose[1])
        if not (math.isfinite(x) and math.isfinite(y)):
            return
        if self.inbound:
            px, py = self.inbound[-1]
            if math.hypot(x - px, y - py) < 0.01:
                return
        if len(self.inbound) >= RETURN_MAX_POINTS:
            # Keep the handover end (return goal) and thin the rest, so a long
            # approach can never grow the recorder without bound.
            del self.inbound[1:2]
        self.inbound.append((x, y))

    def dock_stop_confirming(self):
        self._set_phase('DOCK_STOP_CONFIRM')
        return self.phase

    # -- plan 79: frozen visual reference ------------------------------
    def freeze_visual_reference(self, sample, map_pose, odom_pose, *,
                                odom_stamp_delta_s=None, map_stamp=None,
                                now=None):
        """Freeze the handover observation the retreat must return to.

        Plan 79 §5.1: the reference is a *fresh* marker observation captured
        after the alignment stop, paired with the map and odom poses that exist
        at the same instant.  Once frozen it never follows a later frame, and
        the last touchdown pose never overwrites it.

        Returns ``(ok, code, message)``.  A refusal is not a mission failure:
        the caller keeps approaching/waiting and may retry with a newer pair.
        """

        if not self.context.experimental_return:
            return False, 'DOCK_CONFIG_INVALID', '本任务不是视觉退出实验模式'
        if self.phase != 'WAIT_MARKER':
            return False, 'DOCK_INTERNAL_ERROR', f'阶段 {self.phase} 不能冻结退出参考'
        if self.visual_reference is not None:
            return True, '', ''
        if self.handover_source != 'aligned' or self.handover_map is None \
                or self.handover_odom is None:
            return False, 'RETREAT_POSE_INVALID', '交接位姿尚未冻结，不能记录退出参考'
        if not isinstance(sample, dict):
            return False, 'RETREAT_REFERENCE_MISSING', '缺少标签观测，不能记录退出参考'
        try:
            distance = float(sample['distance'])
            lateral = float(sample['lateral'])
            yaw_deg = float(sample['yaw_deg'])
        except (KeyError, TypeError, ValueError):
            return False, 'RETREAT_REFERENCE_MISSING', '标签观测数值无效'
        if not all(math.isfinite(value)
                   for value in (distance, lateral, yaw_deg)) or distance <= 0:
            return False, 'RETREAT_REFERENCE_MISSING', '标签观测数值无效'
        if not _pose(map_pose) or not _pose(odom_pose):
            return False, 'RETREAT_POSE_INVALID', '配对位姿无效，不能记录退出参考'
        map_error = math.hypot(float(map_pose[0]) - self.handover_map[0],
                               float(map_pose[1]) - self.handover_map[1])
        if map_error > HANDOVER_TOLERANCE_M:
            return (False, 'RETREAT_POSE_INVALID',
                    f'记录退出参考时交接位已偏离 {map_error:.3f} m，'
                    f'超过 {HANDOVER_TOLERANCE_M:.2f} m')
        self.visual_reference = {
            'distance': distance,
            'lateral': lateral,
            'yaw_deg': yaw_deg,
            'stamp_str': str(sample.get('stamp_str') or sample.get('stamp') or ''),
            'range': (float(sample['range'])
                      if _finite(sample.get('range')) else None),
            'map': [float(map_pose[0]), float(map_pose[1]), float(map_pose[2])],
            'odom': [float(odom_pose[0]), float(odom_pose[1]),
                     float(odom_pose[2])],
            'odom_stamp_delta_s': (None if odom_stamp_delta_s is None
                                   else float(odom_stamp_delta_s)),
            'map_stamp': (None if map_stamp is None else float(map_stamp)),
            'frozen_at': (float(now) if now is not None else 0.0),
            'source': 'handover',
        }
        return True, '', ''

    # -- plan 79: visual reverse retreat -------------------------------
    def begin_visual_retreat(self, now, final_map, final_odom):
        """Validate the experiment return and start the visual retreat run.

        The reference is the handover observation frozen during ``WAIT_MARKER``;
        the docked pose is only the start of the segment.  Returns
        ``(ok, code, message)`` and fails the mission on refusal.
        """

        if not self.context.experimental_return:
            self.fail('DOCK_CONFIG_INVALID', '本任务不是视觉退出实验模式')
            return False, self.failure['code'], self.message
        if self.phase not in ('DOCKING', 'DOCK_STOP_CONFIRM', 'CONVEYOR_TASK'):
            return False, 'DOCK_INTERNAL_ERROR', f'阶段 {self.phase} 不能开始视觉退出'
        if self.handover_source != 'aligned':
            self.fail('RETREAT_POSE_INVALID', '交接朝向对齐后未重新冻结交接位姿，'
                                              '视觉退出基准不可信')
            return False, self.failure['code'], self.message
        if self.visual_reference is None:
            self.fail('RETREAT_REFERENCE_MISSING',
                      '本次任务没有冻结交接视觉参考，不能倒退回 n2')
            return False, self.failure['code'], self.message
        if not _pose(final_map) or not _pose(final_odom):
            self.fail('RETREAT_POSE_INVALID', '精停后位姿无效，禁止倒退')
            return False, self.failure['code'], self.message
        self.final_map = (float(final_map[0]), float(final_map[1]),
                          float(final_map[2]))
        self.final_odom = (float(final_odom[0]), float(final_odom[1]),
                           float(final_odom[2]))
        self.note_inbound(self.final_odom)
        policy = self.context.return_policy
        reference = self.visual_reference
        entry_max_range = self.context.profile_params.get('entry_max_range')
        ref_range = math.hypot(reference['distance'], reference['lateral'])
        if _finite(entry_max_range) and ref_range > float(entry_max_range) + 1e-9:
            message = (f'退出参考距离 ρ={ref_range:.3f} m 超出已验证识别距离 '
                       f'{float(entry_max_range):.2f} m：请调整 n2 交接点')
            self.fail('RETREAT_OUTSIDE_ENVELOPE', message)
            return False, self.failure['code'], self.message
        travel = reference['distance'] - self.context.target_z
        if travel < RETREAT_MIN_TRAVEL_M:
            message = (f'退出参考距离 {reference["distance"]:.3f} m 与精停目标 '
                       f'{self.context.target_z:.3f} m 几乎相同，没有可退出行程')
            self.fail('RETREAT_REFERENCE_MISSING', message)
            return False, self.failure['code'], self.message
        if travel > policy['max_distance_m'] + 1e-9:
            message = (f'预计退出距离 {travel:.3f} m 超过上限 '
                       f'{policy["max_distance_m"]:.3f} m：请检查 n2 与返航上限')
            self.fail('RETREAT_DISTANCE_LIMIT', message)
            return False, self.failure['code'], self.message
        try:
            config = self.context.retreat_config()
        except ValueError as error:
            self.fail('DOCK_CONFIG_INVALID', f'视觉退出参数无效: {error}')
            return False, self.failure['code'], self.message
        self.return_mode = 'visual_reverse'
        self.return_run_id = 'retreat-' + uuid.uuid4().hex[:12]
        self.return_starts += 1
        self.retreat_started_at = float(now)
        self.retreat_distance = 0.0
        self._retreat_last = None
        self.retreat_run = VisualRetreatRun(
            config, dict(reference), float(now), run_id=self.return_run_id)
        self._set_phase('VISUAL_RETREAT', now)
        return True, '', ''

    def retreat_pose_wait(self, now, reason):
        """Zero-motion, bounded recovery; never renew the retreat deadline."""
        if self.retreat_pose_wait_since is None:
            self.retreat_pose_wait_since = float(now)
            self.retreat_pose_wait_count += 1
        elapsed = max(0.0, now - self.retreat_pose_wait_since)
        total = self.retreat_pose_wait_total + elapsed
        self.retreat_pose_wait_reason = reason
        code = ''
        if now - self.retreat_started_at > self.context.return_policy['timeout_s']:
            code = 'RETREAT_TIMEOUT'
        elif elapsed >= 1.0 or total >= 5.0:
            code = 'RETREAT_POSE_INVALID'
        message = (f'视觉退出里程计等待恢复：{reason}；本次 {elapsed:.2f}s，'
                   f'累计 {total:.2f}s（单次上限1s，累计5s）')
        self.message = message
        if code:
            self.fail(code, message + '，已停止退出')
        return {'code': code, 'message': message, 'waiting': not bool(code),
                'v': 0.0, 'w': 0.0, 'done': False,
                'wait_s': elapsed, 'wait_total_s': total,
                'wait_count': self.retreat_pose_wait_count}

    def retreat_pose_ready(self, now):
        """A late recovery cannot sneak past either recovery budget."""
        if self.retreat_pose_wait_since is None:
            return None
        result = self.retreat_pose_wait(now, '配对已恢复')
        if result['code']:
            return result
        self.retreat_pose_wait_total = result['wait_total_s']
        self.retreat_pose_wait_since = None
        self.retreat_pose_wait_reason = None
        self.message = '里程计时间配对已恢复，继续视觉退出'
        # Previously collected visual stillness/progress cannot bridge a gap.
        self.retreat_run._reset_stability()
        self.retreat_run._reset_progress()
        return None

    def retreat_step(self, now, map_pose, odom_pose, *, odom_fresh=True,
                     sample=None, ready=True):
        """One reverse control step against the frozen visual reference.

        Returns a dict with ``code`` ('' while healthy), ``v``/``w``, ``done``
        and the visual residuals.  ``done`` means the reference was reached and
        the handover position still matches; the caller must run the shared
        stop confirmation before writing ``AT_DOCK`` / starting the turn.
        """

        result = {
            'phase': self.phase, 'code': '', 'message': '',
            'v': 0.0, 'w': 0.0, 'done': False,
            'distance': round(self.retreat_distance, 4),
            'mode': self.return_mode, 'error': None,
        }
        policy = self.context.return_policy
        if self.failure is not None:
            result.update(phase=self.phase, code=self.failure['code'],
                          message=self.failure['message'])
            return result
        if self.phase != 'VISUAL_RETREAT':
            self.fail('DOCK_INTERNAL_ERROR', f'视觉退出阶段错误: {self.phase}')
        if self.failure is not None:
            result.update(code=self.failure['code'],
                          message=self.failure['message'])
            return result
        run = self.retreat_run
        if run is None:
            self.fail('DOCK_INTERNAL_ERROR', '视觉退出运行未创建')
            result.update(code=self.failure['code'],
                          message=self.failure['message'])
            return result
        if not odom_fresh or not _pose(odom_pose):
            self.fail('RETREAT_POSE_INVALID', '里程计位姿无效或过期，已停止视觉退出')
            result.update(code=self.failure['code'],
                          message=self.failure['message'])
            return result
        if not _pose(map_pose):
            self.fail('RETREAT_POSE_INVALID', '地图位姿无效，已停止视觉退出')
            result.update(code=self.failure['code'],
                          message=self.failure['message'])
            return result
        odom = (float(odom_pose[0]), float(odom_pose[1]), float(odom_pose[2]))
        if self._retreat_last is not None:
            step = math.hypot(odom[0] - self._retreat_last[0],
                              odom[1] - self._retreat_last[1])
            yaw_step = abs(wrap_angle(odom[2] - self._retreat_last[2]))
            if step > RETURN_ODOM_JUMP_M or yaw_step > RETURN_ODOM_JUMP_RAD:
                self.fail('RETURN_ODOM_JUMP',
                          f'里程计跳变 {step:.3f} m / {yaw_step:.2f} rad，'
                          '视觉退出已停止')
            else:
                self.retreat_distance += step
        self._retreat_last = odom
        if self.failure is None:
            if self.retreat_distance > policy['max_distance_m'] + 1e-9:
                self.fail('RETREAT_DISTANCE_LIMIT',
                          f'已倒退 {self.retreat_distance:.3f} m，超过上限 '
                          f'{policy["max_distance_m"]:.3f} m')
            elif now - self.retreat_started_at > policy['timeout_s']:
                self.fail('RETREAT_TIMEOUT',
                          f'视觉退出超过 {policy["timeout_s"]:.0f} s 未回到交接点')
        if self.failure is not None:
            result.update(code=self.failure['code'],
                          message=self.failure['message'],
                          distance=round(self.retreat_distance, 4))
            return result

        reference_odom = (self.visual_reference or {}).get('odom')
        if not _pose(reference_odom):
            self.fail('RETREAT_REFERENCE_MISSING', '退出参考缺少配对里程计朝向')
            result.update(code=self.failure['code'], message=self.failure['message'])
            return result
        heading_delta = math.degrees(wrap_angle(odom[2] - reference_odom[2]))
        phase, v, w = run.step(sample, now, ready=ready,
                              motion_distance=self.retreat_distance,
                              heading_delta_deg=heading_delta)
        result.update(phase=phase, error=run.last.get('error'),
                      distance=round(self.retreat_distance, 4),
                      remaining=(None if run.last.get('error') is None
                                 else round(-run.last['error'][
                                     'target_forward_m'], 4)))
        if phase == 'returned':
            ok, code, message = self._position_error(map_pose, odom_pose)
            if not ok:
                self.fail('RETREAT_POSITION_MISMATCH',
                          f'视觉已到参考带但交接区位置不符：{message}')
            else:
                self._set_phase('RETREAT_STOP_CONFIRM', now)
                result.update(phase=self.phase, done=True)
            if self.failure is not None:
                result.update(code=self.failure['code'],
                              message=self.failure['message'])
            return result
        if phase in RETREAT_TERMINAL_PHASES:
            mapping = {
                'lost': 'RETREAT_MARKER_LOST',
                'timeout': 'RETREAT_TIMEOUT',
                'stalled': 'RETREAT_STALLED',
                'outside_envelope': 'RETREAT_OUTSIDE_ENVELOPE',
                'past_target': 'RETREAT_POSITION_MISMATCH',
                'reference_mismatch': 'RETREAT_POSITION_MISMATCH',
            }
            code = mapping.get(phase, 'RETREAT_OUTSIDE_ENVELOPE')
            self.fail(code, run.last.get('reason') or code)
            result.update(code=self.failure['code'],
                          message=self.failure['message'])
            return result
        if phase in ('waiting', 'settling'):
            result.update(phase=phase)
            return result
        v = min(0.0, float(v))
        w = float(w) if v < 0.0 else 0.0
        result.update(phase='retreating', v=v, w=w)
        return result

    def verify_retreat_pose(self, map_pose, odom_pose):
        """Post-stop proof of the visual retreat (plan 79 §7.2).

        The handover position must still match.  When no turn is configured the
        heading must also match the reference heading; when a turn *is*
        configured the heading is checked after the turn instead.
        """

        ok, code, message = self._arrival_error(
            map_pose, odom_pose,
            check_yaw=self.context.turn_yaw is None)
        if ok:
            return True, '', ''
        if self.failure is None:
            self.failure = {'code': code, 'message': message,
                            'phase': self.phase, 'root_cause': ''}
            self.message = message
        return False, code, message

    # -- plan 79: handover-area turn -----------------------------------
    def begin_turn(self, now, yaw=None):
        """Start the optional in-place turn at the handover area."""

        policy = self.context.return_policy
        target = self.context.turn_yaw
        if not self.context.experimental_return or target is None:
            return False, 'DOCK_CONFIG_INVALID', '本任务未配置退出转向'
        if self.phase != 'RETREAT_STOP_CONFIRM':
            return False, 'DOCK_INTERNAL_ERROR', f'阶段 {self.phase} 不能开始转向'
        if yaw is not None and not _finite(yaw):
            self.fail('RETURN_TURN_FAILED', '转向起始朝向无效')
            return False, self.failure['code'], self.message
        self.turn_target = float(target)
        self.turn_started_at = float(now)
        self.turn_actual = None if yaw is None else float(yaw)
        delta = (math.pi if yaw is None
                 else abs(wrap_angle(self.turn_target - float(yaw))))
        budget = max(float(policy['turn_timeout_s']),
                     delta / float(policy['turn_rate_rad_s']) * 1.5
                     + RETURN_TURN_MIN_BUDGET_S)
        self._turn_deadline = float(now) + budget
        self._turn_blocked_since = None
        self._set_phase('RETURN_TURN', now)
        return True, '', ''

    def turn_step(self, now, yaw):
        """One in-place turn step; ``v`` is always zero."""

        result = {'phase': self.phase, 'code': '', 'message': '',
                  'v': 0.0, 'w': 0.0, 'done': False,
                  'target_deg': (None if self.turn_target is None
                                 else round(math.degrees(self.turn_target), 3)),
                  'error_deg': None}
        if self.failure is not None:
            result.update(code=self.failure['code'],
                          message=self.failure['message'])
            return result
        if self.phase != 'RETURN_TURN':
            self.fail('DOCK_INTERNAL_ERROR', f'转向阶段错误: {self.phase}')
        policy = self.context.return_policy
        if self.failure is None and (not _finite(yaw)
                                     or self.turn_target is None):
            self.fail('RETURN_TURN_FAILED', '转向所需位姿或目标缺失')
        if self.failure is not None:
            result.update(code=self.failure['code'],
                          message=self.failure['message'])
            return result
        self.turn_actual = float(yaw)
        # A real step means the rotation space is available again: the blocked
        # wait (plan 81 P2) restarts from the next obstacle, not from this one.
        self._turn_blocked_since = None
        error = wrap_angle(self.turn_target - float(yaw))
        result['error_deg'] = round(math.degrees(error), 3)
        if abs(error) <= RETURN_TURN_TOLERANCE_RAD:
            self._set_phase('RETURN_STOP_CONFIRM', now)
            result.update(phase=self.phase, done=True)
            return result
        if now >= (self._turn_deadline or 0.0):
            self.fail('RETURN_TURN_TIMEOUT',
                      f'交接区转向超过时限仍未到 '
                      f'{math.degrees(self.turn_target):.1f}°')
            result.update(code=self.failure['code'],
                          message=self.failure['message'])
            return result
        rate = float(policy['turn_rate_rad_s'])
        if abs(error) < math.radians(10.0):
            rate *= 0.4
        result.update(w=(rate if error > 0 else -rate))
        return result

    def turn_wait(self, now, reason=''):
        """One *blocked* turn tick: no motion, but the bound keeps running.

        Plan 81 P2: when the controller's scan gate hides the rotation space it
        returns before :meth:`turn_step`, so the deadline check inside
        ``turn_step`` never ran and a permanently blocked turn waited forever
        while the mission slot stayed owned.  The wait therefore stays a real
        control step: it commands zero, keeps the turn resumable while the
        obstacle lasts, and ends the mission once ``_turn_deadline`` passes.

        A block is reported as ``RETURN_TURN_BLOCKED`` rather than the generic
        ``RETURN_TURN_TIMEOUT``: the chassis did not fail to reach the angle, an
        obstacle (or a stale scan) never let it start, and only that distinction
        tells the operator to clear the area instead of re-checking the gains.
        """

        result = {'phase': self.phase, 'code': '', 'message': '',
                  'v': 0.0, 'w': 0.0, 'done': False, 'blocked': True,
                  'reason': str(reason or ''), 'waiting_s': 0.0,
                  'target_deg': (None if self.turn_target is None
                                 else round(math.degrees(self.turn_target), 3)),
                  'error_deg': None}
        if self.failure is not None:
            result.update(code=self.failure['code'],
                          message=self.failure['message'])
            return result
        if self.phase != 'RETURN_TURN':
            self.fail('DOCK_INTERNAL_ERROR', f'转向阶段错误: {self.phase}')
            result.update(code=self.failure['code'],
                          message=self.failure['message'])
            return result
        now = float(now)
        if self._turn_blocked_since is None:
            self._turn_blocked_since = now
        result['waiting_s'] = round(now - self._turn_blocked_since, 3)
        if now >= (self._turn_deadline or 0.0):
            started = (now if self.turn_started_at is None
                       else float(self.turn_started_at))
            elapsed = now - started
            self.fail(
                'RETURN_TURN_BLOCKED',
                f'交接区转向等待转动净空超时：受阻 '
                f'{result["waiting_s"]:.1f} s / 共 {elapsed:.1f} s，'
                f'{result["reason"] or "雷达未给出净空"}')
            result.update(code=self.failure['code'],
                          message=self.failure['message'])
        return result

    def turn_remaining_s(self, now):
        """Seconds left before the turn bound expires; ``None`` before it starts."""

        if self._turn_deadline is None:
            return None
        return round(float(self._turn_deadline) - float(now), 3)

    def verify_turn_pose(self, map_pose, odom_pose):
        """Final ``AT_DOCK`` proof after the handover-area turn."""

        if not _pose(map_pose) or not _pose(odom_pose):
            return False, 'RETURN_POSE_INVALID', '转向后位姿无效，不能确认终态'
        ok, code, message = self._position_error(map_pose, odom_pose)
        if not ok:
            if self.failure is None:
                self.failure = {'code': code, 'message': message,
                                'phase': self.phase, 'root_cause': ''}
                self.message = message
            return False, code, message
        if self.turn_target is None:
            return False, 'RETURN_POSE_INVALID', '转向目标缺失，不能确认终态'
        yaw_error = wrap_angle(float(map_pose[2]) - self.turn_target)
        if abs(yaw_error) > RETURN_TURN_VERIFY_TOLERANCE_RAD:
            message = (f'转向后朝向偏差 {math.degrees(yaw_error):+.1f}°，未达 '
                       f'{math.degrees(RETURN_TURN_VERIFY_TOLERANCE_RAD):.1f}°')
            if self.failure is None:
                self.failure = {'code': 'RETURN_POSE_INVALID',
                                'message': message, 'phase': self.phase}
                self.message = message
            return False, 'RETURN_POSE_INVALID', message
        if self.handover_map is not None and self.handover_odom is not None:
            expected_odom_yaw = wrap_angle(
                self.handover_odom[2]
                + wrap_angle(self.turn_target - self.handover_map[2]))
            odom_yaw_error = wrap_angle(float(odom_pose[2])
                                        - expected_odom_yaw)
            if abs(odom_yaw_error) > RETURN_TURN_VERIFY_TOLERANCE_RAD:
                message = (f'转向后里程计朝向偏差 '
                           f'{math.degrees(odom_yaw_error):+.1f}°，未达 '
                           f'{math.degrees(RETURN_TURN_VERIFY_TOLERANCE_RAD):.1f}°')
                if self.failure is None:
                    self.failure = {'code': 'RETURN_POSE_INVALID',
                                    'message': message, 'phase': self.phase}
                    self.message = message
                return False, 'RETURN_POSE_INVALID', message
        return True, '', ''

    # -- phase 3: return ------------------------------------------------
    def begin_return(self, now, final_map, final_odom):
        """Build the reverse path and validate the return is executable.

        Returns ``(ok, code, message)``.  On failure the mission is already
        marked failed and no motion may follow.
        """

        if self.phase not in ('DOCKING', 'DOCK_STOP_CONFIRM', 'CONVEYOR_TASK'):
            return False, 'DOCK_INTERNAL_ERROR', f'阶段 {self.phase} 不能开始返航'
        if self.handover_source != 'aligned':
            # A return reference taken before the gate rotation describes a
            # heading the vehicle no longer has (plan 72 F3).  Refusing here is
            # the safe alternative to steering a real reverse with it.
            message = '交接朝向对齐后未重新冻结交接位姿，返航基准不可信'
            self.fail('RETURN_POSE_INVALID', message)
            return False, 'RETURN_POSE_INVALID', message
        if not _pose(final_map) or not _pose(final_odom):
            self.fail('RETURN_POSE_INVALID', '返航起点位姿无效，禁止倒车')
            return False, 'RETURN_POSE_INVALID', self.message
        self.final_map = (float(final_map[0]), float(final_map[1]),
                          float(final_map[2]))
        self.final_odom = (float(final_odom[0]), float(final_odom[1]),
                           float(final_odom[2]))
        self.note_inbound(self.final_odom)
        points = list(self.inbound)
        if len(points) < 2:
            points = [(self.handover_odom[0], self.handover_odom[1]),
                      (self.final_odom[0], self.final_odom[1])]
        try:
            path = ReversePath(points)
        except DockMissionError as error:
            self.fail('RETURN_POSE_INVALID', str(error))
            return False, 'RETURN_POSE_INVALID', str(error)
        if path.length > self.context.return_policy['max_distance_m'] + 1e-9:
            message = (f'实际入港位移 {path.length:.3f} m 超过返航上限 '
                       f'{self.context.return_policy["max_distance_m"]:.3f} m')
            self.fail('RETURN_DISTANCE_LIMIT', message)
            return False, 'RETURN_DISTANCE_LIMIT', message
        handover_error = math.hypot(
            self.handover_map[0] - self.context.node_x,
            self.handover_map[1] - self.context.node_y)
        if handover_error > HANDOVER_TOLERANCE_M:
            message = (f'交接位姿距示教码头 {handover_error:.3f} m，超过 '
                       f'{HANDOVER_TOLERANCE_M:.2f} m，返航目标不可信')
            self.fail('RETURN_POSE_INVALID', message)
            return False, 'RETURN_POSE_INVALID', message
        self.return_path = path
        dx = path.points[-1][0]-path.points[0][0]
        dy = path.points[-1][1]-path.points[0][1]
        chord_heading = math.atan2(dy, dx)
        # A nearly straight chord need not point along the frozen handover
        # heading after terminal-pose docking. Holding that old heading while
        # reversing would leave the recorded path even when its sag is small.
        aligned_chord = abs(wrap_angle(chord_heading-self.handover_odom[2])) <= math.radians(2.)
        self.return_mode = 'straight' if path.straight and aligned_chord else 'path_follow'
        self._return_pose_capture = None
        if self.context.forward_strategy == LINE_STRATEGY:
            self.return_mode = LINE_STRATEGY
            axis_offset = abs(wrap_angle(chord_heading - self.handover_odom[2]))
            if not path.straight or axis_offset > math.radians(10.):
                self.fail('RETURN_POSE_INVALID', '入港轨迹偏离交接轴线，无法直线倒车')
                return False, 'RETURN_POSE_INVALID', self.message
        elif path.straight and not aligned_chord:
            # Terminal-pose docking can leave a shallow S curve whose chord
            # passes the straightness test but whose endpoint headings differ.
            # Reverse a checked pose path instead of holding the old heading
            # or a point-pursuit law that cannot meet the final yaw gate.
            angle = self.final_odom[2]+math.pi
            dx = self.handover_odom[0]-self.final_odom[0]
            dy = self.handover_odom[1]-self.final_odom[1]
            gx = math.cos(angle)*dx+math.sin(angle)*dy
            gy = -math.sin(angle)*dx+math.cos(angle)*dy
            gh = wrap_angle(self.handover_odom[2]-self.final_odom[2])
            capture = CubicCapture.between(gx, 0., 0., gy, gh)
            valid = capture is not None and capture.feasible(curvature=4.,
                heading=math.radians(25.), lateral=self.context.return_policy['max_lateral_error_m'])
            if valid:
                for x, y, _heading, _curvature in capture.samples():
                    wx = self.final_odom[0]+math.cos(angle)*x-math.sin(angle)*y
                    wy = self.final_odom[1]+math.sin(angle)*x+math.cos(angle)*y
                    if abs(path.nearest((wx, wy))[1]) > self.context.return_policy['max_lateral_error_m']:
                        valid = False
                        break
            if not valid:
                self.fail('RETURN_POSE_INVALID', '精停后的航向变化无法在记录走廊内形成有界倒退姿态路径')
                return False, 'RETURN_POSE_INVALID', self.message
            self._return_pose_capture = (capture, angle)
            self.return_mode = 'pose_capture'
        self._return_last = None
        self._line_return_near = False
        self._line_return_braking = False
        self.return_distance = 0.0
        self.return_started_at = float(now)
        self.return_pose_recovery = ReturnPoseRecovery()
        self._return_close_check = None
        self.return_run_id = 'return-' + uuid.uuid4().hex[:12]
        self.return_starts += 1
        self._set_phase('RETURN_REVERSE', now)
        return True, '', ''

    def return_step(self, now, map_pose, odom_pose, *, odom_fresh=True,
                    rear_clear=True, rear_reason='',
                    rear_code='RETURN_BLOCKED', measured_vx=None,
                    hold_for_pose=False):
        """One reverse-return control step.

        The returned dict always contains ``code`` ('' while healthy), ``v`` and
        ``w``.  ``done`` means the path is complete and the caller must run the
        shared stop confirmation before writing ``AT_DOCK``.

        ``rear_code`` names *why* the rear sweep is not clear: an obstacle is
        ``RETURN_BLOCKED``, while missing coverage or unusable rear data is
        ``RETURN_OBSERVATION_INVALID`` (plan 72 F2).  The caller may not collapse
        the two into "obstacle".
        """

        result = {
            'phase': self.phase, 'code': '', 'message': '',
            'v': 0.0, 'w': 0.0, 'done': False, 'remaining': None,
            'lateral': None, 'distance': round(self.return_distance, 4),
            'mode': self.return_mode,
        }
        policy = self.context.return_policy
        if self.failure is not None:
            # A terminal failure is sticky: a later tick must report the same
            # cause, never overwrite it with a generic phase error.
            result.update(phase=self.phase, code=self.failure['code'],
                          message=self.failure['message'])
            return result
        if self.phase != 'RETURN_REVERSE':
            self.fail('DOCK_INTERNAL_ERROR', f'返航阶段错误: {self.phase}')
        if self.failure is not None:
            result.update(code=self.failure['code'],
                          message=self.failure['message'])
            return result
        path = self.return_path
        if path is None:
            self.fail('DOCK_INTERNAL_ERROR', '返航路径未生成')
            result.update(code=self.failure['code'],
                          message=self.failure['message'])
            return result
        if now - self.return_started_at > policy['timeout_s']:
            self.fail('RETURN_TIMEOUT',
                      f'返航超过 {policy["timeout_s"]:.0f} s 未回到交接点')
        elif not rear_clear:
            code = str(rear_code or 'RETURN_BLOCKED')
            if code not in FAILURE_CODES:
                code = 'RETURN_BLOCKED'
            self.fail(code, rear_reason or '后方保护范围内有障碍或后方观测无效')
        elif not _pose(map_pose):
            self.fail('RETURN_POSE_INVALID', '地图位姿无效，已停止返航')
        elif not odom_fresh or not _pose(odom_pose):
            if hold_for_pose and self.return_mode == LINE_STRATEGY and not odom_fresh:
                result['return_stage'] = 'pose_wait'
                return result
            self.fail('RETURN_POSE_INVALID', '里程计位姿无效或过期，已停止返航')
        if self.failure is not None:
            result.update(code=self.failure['code'],
                          message=self.failure['message'])
            return result
        odom = (float(odom_pose[0]), float(odom_pose[1]), float(odom_pose[2]))
        previous = self._return_last
        if previous is None and hold_for_pose:
            previous = self.final_odom
        if previous is not None:
            step = math.hypot(odom[0] - previous[0], odom[1] - previous[1])
            yaw_step = abs(wrap_angle(odom[2] - previous[2]))
            if step > RETURN_ODOM_JUMP_M or yaw_step > RETURN_ODOM_JUMP_RAD:
                self.fail('RETURN_ODOM_JUMP',
                          f'里程计跳变 {step:.3f} m / {yaw_step:.2f} rad，'
                          '返航已停止')
            else:
                self.return_distance += step
        self._return_last = odom
        if self.failure is None and self.return_distance > policy['max_distance_m'] + 1e-9:
            self.fail('RETURN_DISTANCE_LIMIT',
                      f'已倒车 {self.return_distance:.3f} m，超过上限 '
                      f'{policy["max_distance_m"]:.3f} m')
        if self.failure is not None:
            result.update(code=self.failure['code'],
                          message=self.failure['message'],
                          distance=round(self.return_distance, 4))
            return result

        s, lateral = path.nearest(odom)
        # ``s`` is measured from the handover, so the distance *back to the
        # handover* is s itself: the car starts at s=length (docked) and must
        # reverse until s is inside the tolerance.
        remaining = max(0.0, s)
        tolerance = policy['tolerance_m']
        result.update(remaining=round(remaining, 4),
                      lateral=round(lateral, 4),
                      distance=round(self.return_distance, 4))
        if abs(lateral) > policy['max_lateral_error_m']:
            self.fail('RETURN_CORRIDOR_DEVIATION',
                      f'偏离记录轨迹 {lateral:+.3f} m，超过 '
                      f'{policy["max_lateral_error_m"]:.3f} m')
            result.update(code=self.failure['code'],
                          message=self.failure['message'])
            return result

        if self.return_mode == LINE_STRATEGY:
            # Account for braking travel and check every fresh pose, including
            # the first recovered sample, before allowing another command.
            if hold_for_pose:
                result['return_stage'] = 'pose_wait'
                return result
            return self._return_line_step(result, odom, now, measured_vx)

        if remaining <= tolerance:
            ok, code, message = self._arrival_error(map_pose, odom_pose)
            if ok:
                self._set_phase('RETURN_STOP_CONFIRM', now)
                result.update(phase=self.phase, done=True)
                return result
            # A polyline projection can enter its along-path band a few mm
            # before the actual position enters the radial acceptance band.
            # Continue only this small forward-on-the-recorded-reverse-path
            # correction. All radial/yaw gates remain unchanged; a map jump,
            # yaw mismatch, large cross error or exhausted budget still fails.
            radial_limit = max(float(tolerance), RETURN_ARRIVAL_TOLERANCE_M)
            map_distance = math.hypot(map_pose[0]-self.handover_map[0], map_pose[1]-self.handover_map[1])
            odom_distance = math.hypot(odom[0]-self.handover_odom[0], odom[1]-self.handover_odom[1])
            small_position_gap = (
                remaining > .01 and abs(lateral) <= .02
                and radial_limit < max(map_distance, odom_distance) <= radial_limit+.02
                and abs(map_distance-odom_distance) <= .02
                and abs(wrap_angle(map_pose[2]-self.handover_map[2])) <= RETURN_YAW_TOLERANCE_RAD
                and abs(wrap_angle(odom[2]-self.handover_odom[2])) <= RETURN_YAW_TOLERANCE_RAD)
            close = getattr(self, '_return_close_check', None)
            if close is None and small_position_gap:
                close = self._return_close_check = (now, self.return_distance)
            within_budget = (close is not None and now-close[0] < 5.
                             and self.return_distance-close[1] <= .025)
            if not small_position_gap or not within_budget:
                self.fail(code, message)
                result.update(code=self.failure['code'],
                              message=self.failure['message'])
                return result
            result['arrival_refinement'] = {'map_distance': map_distance,
                'odom_distance': odom_distance, 'elapsed_s': now-close[0],
                'distance_m': self.return_distance-close[1]}

        # Reverse-only steering: a negative linear command is always present,
        # so a heading correction can never become an in-place rotation.
        if self.return_mode == 'straight':
            # The recorded approach was straight enough for a minimum straight
            # reverse: hold the recorded handover heading.
            yaw_reference = self.handover_odom[2] if self.handover_odom \
                else odom[2]
        else:
            target_s = max(0.0, s - RETURN_LOOKAHEAD_M)
            tx, ty = path.point_at(target_s)
            # Moving backwards means the travel direction is yaw + pi.
            yaw_reference = math.atan2(ty - odom[1], tx - odom[0]) - math.pi
        error = wrap_angle(yaw_reference - odom[2])
        w = RETURN_HEADING_GAIN * error
        w = max(-RETURN_MAX_ANGULAR_RAD_S,
                min(RETURN_MAX_ANGULAR_RAD_S, w))
        speed = policy['speed_m_s']
        taper = min(1.0, remaining / max(tolerance * 3.0, 0.05))
        magnitude = max(RETURN_MIN_SPEED_M_S, speed * taper)
        if abs(error) > 0.6:
            # Large heading error: creep while steering, never rotate in place.
            magnitude = max(RETURN_MIN_SPEED_M_S, magnitude * 0.5)
        if self.return_mode == 'pose_capture':
            capture, angle = self._return_pose_capture
            dx, dy = odom[0]-self.final_odom[0], odom[1]-self.final_odom[1]
            x = math.cos(angle)*dx+math.sin(angle)*dy
            y = -math.sin(angle)*dx+math.cos(angle)*dy
            yref, heading, curvature = capture.at(x)
            desired = heading-math.atan(4.*(y-yref))
            error = wrap_angle(desired-wrap_angle(odom[2]-self.final_odom[2]))
            w = magnitude*curvature+RETURN_HEADING_GAIN*error
            bound = min(RETURN_MAX_ANGULAR_RAD_S, 4.*magnitude)
            w = max(-bound, min(bound, w))
        result.update(v=-magnitude, w=w)
        return result

    def _return_line_step(self, result, odom, now, measured_vx):
        policy = self.context.return_policy
        cruise_speed = self.context.line_return_speed
        near_speed = min(cruise_speed, LINE_RETURN_NEAR_SPEED_M_S)
        start = self.final_odom[:2]
        goal = self.handover_odom[:2]
        length = math.dist(start, goal)
        direction = math.atan2(goal[1]-start[1], goal[0]-start[0])
        dx, dy = odom[0] - start[0], odom[1] - start[1]
        along = dx * math.cos(direction) + dy * math.sin(direction)
        remaining = length - along
        measured_speed = abs(measured_vx) if _finite(measured_vx) else None
        effective_speed = max(near_speed, measured_speed or 0.0)
        terminal_stop_distance = max(
            policy['tolerance_m'] * .5, brake_bound(near_speed, LINE_BRAKE))
        stop_distance = max(terminal_stop_distance,
                            brake_bound(effective_speed, LINE_BRAKE))
        if self._line_return_braking:
            self._line_return_braking = measured_speed is None or measured_speed > near_speed
        elif terminal_stop_distance < remaining <= stop_distance:
            self._line_return_braking = True
        self._line_return_near |= (remaining <= LINE_RETURN_NEAR_DISTANCE_M
                                   or self._line_return_braking
                                   or measured_speed is None)
        near = self._line_return_near
        speed = near_speed
        if not near:
            # Limit the command from the first tick. The difference between
            # this speed's brake envelope and the near-speed envelope must
            # fit in the distance to the start of the near zone.
            deceleration = LINE_BRAKE.a_brake_min
            delay_speed = deceleration * LINE_BRAKE.tau_bound_s
            usable_distance = (remaining - LINE_RETURN_NEAR_DISTANCE_M
                               + brake_bound(near_speed, LINE_BRAKE)
                               - LINE_BRAKE.distance_reserve_m)
            speed_cap = (math.sqrt(delay_speed ** 2 + 2 * deceleration * usable_distance)
                         - delay_speed)
            speed = min(cruise_speed, speed_cap)
        reference = (goal[0]+.18*math.cos(direction), goal[1]+.18*math.sin(direction))
        corridor = min(.05, policy['max_lateral_error_m'])
        segment = track_segment(
            (odom[0], odom[1], wrap_angle(odom[2]+math.pi)), start, reference,
            SegmentConfig(lookahead_m=.18, approach_radius_m=0.,
                          max_linear_m_s=speed,
                          max_angular_rad_s=policy['max_angular_rad_s'],
                          corridor_m=corridor))
        result.update(remaining=round(remaining, 4),
                      lateral=round(segment.cross_track_m, 4),
                      return_stage='near' if near else 'cruise',
                      measured_vx=measured_vx,
                      speed_limit_m_s=round(speed, 4),
                      terminal_stop_distance_m=round(terminal_stop_distance, 4),
                      stop_distance_m=round(stop_distance, 4))
        if segment.failed or abs(segment.heading_error_rad) > math.radians(25.):
            self.fail('RETURN_CORRIDOR_DEVIATION', '直线返航偏差超限，已停车')
            result.update(code=self.failure['code'], message=self.failure['message'])
        elif remaining <= terminal_stop_distance:
            self._set_phase('RETURN_STOP_CONFIRM', now)
            result.update(phase=self.phase, done=True, return_stage='terminal')
        elif self._line_return_braking:
            # A speed-dependent brake trigger can fire well before the
            # handover. Hold zero until the measured speed is low enough.
            result['return_stage'] = 'braking'
        else:
            # The reverse travel heading has the same angular sign as body yaw.
            result.update(v=-segment.linear, w=segment.angular)
        return result

    def _position_error(self, map_pose, odom_pose):
        """Position-only "back at the handover?" check, shared by both modes."""

        if self.handover_map is None or self.handover_odom is None:
            return False, 'RETURN_POSE_INVALID', '交接基准未记录，不能判定返航到位'
        if not _pose(map_pose) or not _pose(odom_pose):
            return False, 'RETURN_POSE_INVALID', '返航位姿无效，不能判定回到交接点'
        tolerance = max(float(self.context.return_policy['tolerance_m']),
                        RETURN_ARRIVAL_TOLERANCE_M)
        map_error = math.hypot(float(map_pose[0]) - self.handover_map[0],
                               float(map_pose[1]) - self.handover_map[1])
        odom_error = math.hypot(float(odom_pose[0]) - self.handover_odom[0],
                                float(odom_pose[1]) - self.handover_odom[1])
        if map_error > tolerance:
            return (False, 'RETURN_POSE_INVALID',
                    f'距交接点 {map_error:.3f} m，超过 {tolerance:.3f} m')
        if odom_error > tolerance:
            return (False, 'RETURN_POSE_INVALID',
                    f'里程计距交接点 {odom_error:.3f} m，超过 {tolerance:.3f} m')
        return True, '', ''

    def _arrival_error(self, map_pose, odom_pose, *, check_yaw=True):
        """``(ok, code, message)`` for "is the vehicle back at the handover?".

        Shared by the driving check (``remaining`` inside the band) and the
        post-stop verification, so both use one envelope instead of drifting
        apart.  Map position is the physical truth; the odom comparison catches a
        localisation step that moved the map pose while the odom pose still says
        "home".  ``check_yaw=False`` is used when a configured turn will replace
        the reference heading.
        """

        ok, code, message = self._position_error(map_pose, odom_pose)
        if not ok:
            return ok, code, message
        yaw_error = wrap_angle(float(map_pose[2]) - self.handover_map[2])
        odom_yaw_error = wrap_angle(
            float(odom_pose[2]) - self.handover_odom[2])
        if not check_yaw:
            return True, '', ''
        if abs(yaw_error) > RETURN_YAW_TOLERANCE_RAD:
            return (False, 'RETURN_POSE_INVALID',
                    f'朝向偏差 {math.degrees(yaw_error):+.1f}°，未达 '
                    f'{math.degrees(RETURN_YAW_TOLERANCE_RAD):.1f}°')
        if abs(odom_yaw_error) > RETURN_YAW_TOLERANCE_RAD:
            return (False, 'RETURN_POSE_INVALID',
                    f'里程计朝向偏差 '
                    f'{math.degrees(odom_yaw_error):+.1f}°，未达 '
                    f'{math.degrees(RETURN_YAW_TOLERANCE_RAD):.1f}°')
        return True, '', ''

    def verify_return_pose(self, map_pose, odom_pose):
        """Final ``AT_DOCK`` proof, evaluated *after* the stop is confirmed.

        Plan 72 F4: the driving check only proves the pose at the moment the
        reverse ended.  The stop that follows can creep, slip or be pushed, and a
        quiet-odometry confirmation says nothing about *where* the vehicle came to
        rest.  Success therefore requires a fresh, valid, same-time map/odom pair
        still inside the handover envelope.
        """

        ok, code, message = self._arrival_error(map_pose, odom_pose)
        if ok:
            return True, '', ''
        if self.failure is None:
            self.failure = {'code': code, 'message': message,
                            'phase': self.phase, 'root_cause': ''}
            self.message = message
        return False, code, message

    def complete(self, now):
        self._set_phase('AT_DOCK', now)
        return self.phase

    # -- reporting ------------------------------------------------------
    def snapshot(self):
        length = None if self.return_path is None else round(
            self.return_path.length, 4)
        return {
            'phase': self.phase,
            'failure': self.failure,
            'message': self.message,
            'mission_id': self.context.mission_id,
            'node_id': self.context.node_id,
            'snapshot_hash': self.context.snapshot_hash,
            'profile': {
                'id': self.context.profile_id,
                'revision': self.context.profile_revision,
                'source_revision': self.context.profile_source_revision,
                'source_hash': self.context.profile_source_hash,
                'forward_strategy': self.context.forward_strategy,
            },
            'handover': {
                'yaw_deg': round(math.degrees(self.context.handover_yaw), 3),
                'source': self.handover_source,
                'map': _pose_dict(self.handover_map),
                'odom': _pose_dict(self.handover_odom),
            },
            'final': {
                'map': _pose_dict(self.final_map),
                'odom': _pose_dict(self.final_odom),
            },
            'docking_run_id': self.docking_run_id,
            'docking_starts': self.docking_starts,
            'return_run_id': self.return_run_id,
            'return_starts': self.return_starts,
            'return_mode': self.return_mode,
            'visual_reference': (
                None if self.visual_reference is None else {
                    'stamp': self.visual_reference.get('stamp_str'),
                    'distance_m': round(self.visual_reference['distance'], 4),
                    'lateral_m': round(self.visual_reference['lateral'], 4),
                    'yaw_deg': round(self.visual_reference['yaw_deg'], 3),
                    'map': _pose_dict(self.visual_reference.get('map')),
                    'odom': _pose_dict(self.visual_reference.get('odom')),
                    'odom_stamp_delta_s': self.visual_reference.get(
                        'odom_stamp_delta_s'),
                    'map_stamp': self.visual_reference.get('map_stamp'),
                }),
            'retreat': {
                'run_id': self.return_run_id if self.return_mode ==
                'visual_reverse' else None,
                'distance_m': round(self.retreat_distance, 4),
                'pose_waiting': self.retreat_pose_wait_since is not None,
                'pose_wait_reason': self.retreat_pose_wait_reason,
                'pose_wait_total_s': round(self.retreat_pose_wait_total, 4),
                'pose_wait_count': self.retreat_pose_wait_count,
            },
            'turn': {
                'target_deg': (None if self.turn_target is None
                               else round(math.degrees(self.turn_target), 3)),
                'actual_deg': (None if self.turn_actual is None
                               else round(math.degrees(self.turn_actual), 3)),
                # Plan 81 P2: a scan-blocked turn stays visible instead of
                # looking like a slow or stuck final phase.
                'waiting_s': (None if self._turn_blocked_since is None
                              else round(max(0.0,
                                             self.clock()
                                             - self._turn_blocked_since), 3)),
                'deadline_in_s': self.turn_remaining_s(self.clock()),
            },
            'inbound': {
                'points': len(self.inbound),
                'length_m': length,
                'straight_deviation_m': (None if self.return_path is None
                                         else round(
                                             self.return_path.straight_deviation_m,
                                             4)),
            },
            'return_distance_m': round(self.return_distance, 4),
        }


def _pose(value):
    if value is None:
        return False
    try:
        x, y, yaw = float(value[0]), float(value[1]), float(value[2])
    except (TypeError, ValueError, IndexError):
        return False
    return math.isfinite(x) and math.isfinite(y) and math.isfinite(yaw)


def _pose_dict(value):
    if not _pose(value):
        return None
    return {'x': round(float(value[0]), 4),
            'y': round(float(value[1]), 4),
            'yaw': round(float(value[2]), 4)}


def rear_scan_status(ranges, angle_min, angle_increment, range_min, range_max,
                     distance=0.30, half_angle=math.radians(60.0),
                     min_usable_ratio=REAR_MIN_USABLE_RATIO,
                     min_usable_samples=REAR_MIN_USABLE_SAMPLES,
                     key_half_angle=REAR_KEY_HALF_ANGLE_RAD,
                     max_blind_gap=REAR_MAX_BLIND_GAP_RAD,
                     key_max_blind_gap=REAR_KEY_MAX_BLIND_GAP_RAD):
    """Can the reverse sweep behind the vehicle be judged at all, and is it clear?

    Plan 72 F2 / plan-76 recheck R1: "the scan message is fresh", "the sector
    has some usable returns" and "the reverse corridor is observed" are three
    different facts.  A front-only scan, a scan whose rear edge alone is valid,
    or a 360 deg scan whose centre is a contiguous ``NaN`` block must all be
    refused -- an aggregate ratio cannot see any of them.

    The verdict is therefore computed per beam and per angular gap:

    * **field of view** -- the declared beams must span the whole rear sector
      without a gap larger than one beam step (a scan that only reaches the
      sector edge is not coverage);
    * **key corridor** -- every contiguous unobserved arc inside
      ``key_half_angle`` (straight back, the corridor the vehicle actually
      reverses through) must be shorter than ``key_max_blind_gap``;
    * **outer sweep** -- any contiguous unobserved arc in the rest of the sector
      must be shorter than ``max_blind_gap``;
    * **clearance** -- enough usable beams exist (sample/ratio floor) and none of
      the *measured* returns is inside ``distance``.

    Sensor semantics (``sensor_msgs/LaserScan``): a value above ``range_max`` or
    ``+inf`` means "no return within range" and therefore no obstacle, while
    ``NaN`` and values below ``range_min`` mean "no measurement" and are *not*
    evidence of free space.  A single dropped beam is not a blind region; a
    contiguous arc is.

    The lidar frame convention is the same one ``scan_has_obstacle`` uses
    (angle 0 = forward, +pi = behind).  Returns a dict with ``ok`` (the sector can
    be judged), ``blocked`` (an obstacle is inside the sweep), ``code``
    (``''``/``RETURN_OBSERVATION_INVALID``/``RETURN_BLOCKED``), ``reason``,
    ``nearest`` (nearest measured distance), the coverage/gap metrics used by
    the evidence trace, and the sample counters.
    """

    angle_min = float(angle_min)
    increment = float(angle_increment)
    step = abs(increment)
    range_min = float(range_min)
    range_max = float(range_max)
    half_angle = abs(float(half_angle))
    key_half_angle = min(abs(float(key_half_angle)), half_angle)
    samples = usable = measured = invalid = 0
    nearest = None
    blocked = False
    beams = []
    if math.isfinite(increment) and step > 0.0:
        for index, raw in enumerate(ranges or ()):
            angle = angle_min + index * increment
            rel = wrap_angle(angle - math.pi)
            if abs(rel) > half_angle:
                continue
            samples += 1
            beam_usable = False
            try:
                value = float(raw)
            except (TypeError, ValueError):
                value = None
            if value is None or math.isnan(value):
                invalid += 1
            elif math.isinf(value):
                if value > 0:
                    beam_usable = True   # no return within range: nothing to hit
                else:
                    invalid += 1         # -inf is not a physical measurement
            elif value > range_max:
                beam_usable = True       # beyond the declared range: no return
            elif value < range_min:
                invalid += 1             # below blind range (0.0 is "no data")
            else:
                beam_usable = True
                measured += 1
                if nearest is None or value < nearest:
                    nearest = value
                if value <= distance:
                    blocked = True
            if beam_usable:
                usable += 1
            beams.append((rel, beam_usable))
    beams.sort(key=lambda beam: beam[0])
    ratio = (usable / samples) if samples else 0.0

    # Field of view: the beams inside the sector must be contiguous at the
    # declared angular step, and must reach both sector edges.
    coverage_gaps = []
    if beams:
        if beams[0][0] - (-half_angle) > step + 1e-9:
            coverage_gaps.append((-half_angle, beams[0][0]))
        for left, right in zip(beams, beams[1:]):
            if right[0] - left[0] > step * 1.5 + 1e-9:
                coverage_gaps.append((left[0], right[0]))
        if half_angle - beams[-1][0] > step + 1e-9:
            coverage_gaps.append((beams[-1][0], half_angle))

    # Contiguous unobserved arcs (all beams in the run are unusable).  Runs are
    # measured from beam midpoints so a single dropped beam spans one step, not
    # a whole sector.
    blind_gap = 0.0
    key_blind_gap = 0.0
    index = 0
    while index < len(beams):
        if beams[index][1]:
            index += 1
            continue
        end = index
        while end + 1 < len(beams) and not beams[end + 1][1]:
            end += 1
        left = max(-half_angle, beams[index][0] - step / 2.0)
        right = min(half_angle, beams[end][0] + step / 2.0)
        if right > left:
            blind_gap = max(blind_gap, right - left)
            key_left = max(left, -key_half_angle)
            key_right = min(right, key_half_angle)
            if key_right > key_left:
                key_blind_gap = max(key_blind_gap, key_right - key_left)
        index = end + 1

    status = {
        'ok': True, 'blocked': False, 'code': '', 'reason': '',
        'nearest': (None if nearest is None else round(nearest, 4)),
        'samples': samples, 'usable': usable, 'measured': measured,
        'invalid': invalid, 'usable_ratio': round(ratio, 4),
        'covered': bool(beams) and not coverage_gaps,
        'coverage_gap_deg': (
            None if not coverage_gaps else round(math.degrees(max(
                right - left for left, right in coverage_gaps)), 3)),
        'coverage_gaps_deg': [
            [round(math.degrees(left), 2), round(math.degrees(right), 2)]
            for left, right in coverage_gaps],
        'blind_gap_deg': round(math.degrees(blind_gap), 3),
        'key_blind_gap_deg': round(math.degrees(key_blind_gap), 3),
        'key_half_angle_deg': round(math.degrees(key_half_angle), 3),
        'max_blind_gap_deg': round(math.degrees(max_blind_gap), 3),
        'key_max_blind_gap_deg': round(math.degrees(key_max_blind_gap), 3),
        'half_angle_deg': round(math.degrees(half_angle), 3),
        'distance_m': round(float(distance), 4),
    }
    if not math.isfinite(increment) or step <= 0.0:
        status.update(
            ok=False, code='RETURN_OBSERVATION_INVALID',
            reason='雷达角度增量无效，无法判定后方视场覆盖')
        return status
    if samples == 0:
        status.update(
            ok=False, code='RETURN_OBSERVATION_INVALID',
            reason=f'雷达视场不覆盖后方 ±{math.degrees(half_angle):.0f}°，'
                   '无法证明倒车返航安全')
        return status
    if coverage_gaps:
        status.update(
            ok=False, code='RETURN_OBSERVATION_INVALID',
            reason=f'雷达视场未覆盖后方 ±{math.degrees(half_angle):.0f}°'
                   f'（最大缺口 {status["coverage_gap_deg"]:.1f}°），'
                   '无法证明倒车返航安全')
        return status
    if usable < min_usable_samples or ratio < min_usable_ratio:
        status.update(
            ok=False, code='RETURN_OBSERVATION_INVALID',
            reason=f'后方观测有效样本不足（{usable}/{samples}，需要至少 '
                   f'{min_usable_samples} 个且不低于 '
                   f'{min_usable_ratio * 100:.0f}%），不能判定后方净空')
        return status
    if key_blind_gap > key_max_blind_gap + 1e-9:
        status.update(
            ok=False, code='RETURN_OBSERVATION_INVALID',
            reason=f'后方关键方向（±{status["key_half_angle_deg"]:.0f}°）'
                   f'连续缺测 {status["key_blind_gap_deg"]:.1f}°，超过 '
                   f'{status["key_max_blind_gap_deg"]:.0f}°，不能判定倒车走廊')
        return status
    if blind_gap > max_blind_gap + 1e-9:
        status.update(
            ok=False, code='RETURN_OBSERVATION_INVALID',
            reason=f'后方连续缺测 {status["blind_gap_deg"]:.1f}°，超过 '
                   f'{status["max_blind_gap_deg"]:.0f}°，不能判定后方净空')
        return status
    if blocked:
        status.update(
            blocked=True, code='RETURN_BLOCKED',
            reason=f'后方 {nearest:.2f} m 有障碍物，倒车已停止')
    return status


def rear_scan_blocked(ranges, angle_min, angle_increment, range_min, range_max,
                      distance=0.30, half_angle=math.radians(60.0)):
    """``(blocked, nearest_m)`` wrapper over :func:`rear_scan_status`.

    Kept for callers that only ask "may I reverse?".  Missing coverage and
    unusable observations answer ``True`` (refused), never ``False``.
    """

    status = rear_scan_status(ranges, angle_min, angle_increment, range_min,
                              range_max, distance=distance,
                              half_angle=half_angle)
    return (status['blocked'] or not status['ok']), status['nearest']
