"""Ordinary-node arrival policy ``incoming_heading_v1`` (report 44).

Why this module exists
----------------------
The V3 (S2) pilot only knows an arrival *tolerance*: it stops inside a box and
accepts the heading it happens to have.  A plain topology node has no taught
``approach_yaw``, so the vehicle keeps stopping "in the box but skewed" (the
defect report 43/44 describes).  Report 44 asks for a per-node, closed-loop
stop: arrive along the frozen incoming edge, prove the robot is really stopped,
correct a *small* heading error in place, and only then report the node as
reached.

This module is the pure, ROS-free half of that contract:

* the policy name and failure codes (one definition shared by the route
  compiler, the web service, the pilot and the station node);
* the single set of candidate motion/verification parameters (plan 3.3);
* the on-site permission configuration (which nodes may stop, which may spin)
  loaded from an absolute path, plus its canonical ``config_hash``;
* :class:`MotionSample` and :class:`StopWindow`, the "is it really stopped"
  evidence that a zero command alone can never provide.

Nothing here publishes, sleeps or imports ROS: the caller decides when a zero
command is sent, this module only says whether the *feedback* proves it worked.
"""

from dataclasses import dataclass, field
import hashlib
import json
import math
import os
import re
import stat
import tempfile
from typing import Optional

POLICY_INCOMING_HEADING_V1 = 'incoming_heading_v1'
#: Plan 50: path-axis guidance plus a fixed incoming-heading stop.  A distinct
#: policy name (not a V1 flag) is what makes "which law ran" auditable in every
#: frozen snapshot, event and export.
POLICY_INCOMING_HEADING_V2 = 'incoming_heading_v2'
ARRIVAL_POLICIES = (POLICY_INCOMING_HEADING_V1, POLICY_INCOMING_HEADING_V2)
#: Versioned execution profile: pilot + guidance + arrival + contract in one
#: stable name.  ``legacy_v1`` is the explicit *compatibility* choice and is
#: labelled as "not accepted under this version" everywhere.
EXECUTION_PROFILE_NAV_LINE_STOP_V2 = 'nav_line_stop_v2'
EXECUTION_PROFILE_NAV_LINE_STOP_V25 = 'nav_line_stop_v25'
LINE_STOP_PROFILES = (EXECUTION_PROFILE_NAV_LINE_STOP_V2,
                      EXECUTION_PROFILE_NAV_LINE_STOP_V25)
EXECUTION_PROFILE_INCOMING_HEADING_V1 = 'incoming_heading_v1'
EXECUTION_PROFILE_LEGACY = 'legacy_v1'
EXECUTION_PROFILES = (
    *LINE_STOP_PROFILES,
    EXECUTION_PROFILE_INCOMING_HEADING_V1,
    EXECUTION_PROFILE_LEGACY,
)
PROFILE_LABELS = {
    EXECUTION_PROFILE_NAV_LINE_STOP_V2: '路径引导与正向停车 V2',
    EXECUTION_PROFILE_NAV_LINE_STOP_V25: '路径引导与正向停车 V2.5',
    EXECUTION_PROFILE_INCOMING_HEADING_V1: '旧版按驶入方向停车 V1（兼容，未按本版验收）',
    EXECUTION_PROFILE_LEGACY: '旧模式：仅按原条件到达（未按本版验收）',
}
CONTRACT_VERSION = '50.1'
SUPPORTED_CONTRACTS = (CONTRACT_VERSION,)
GUIDANCE_POLICY_LINE_CAPTURE_V1 = 'line_capture_v1'
SCHEMA_VERSION_V2 = 2
#: Absolute path of the on-site permission file.  Empty/missing means
#: "not configured": old missions keep working, the new policy is refused.
CONFIG_ENV = 'STATION_ORDINARY_STOP_CONFIG'
SCHEMA_VERSION = 1

ROLE_START_ANCHOR = 'start_anchor'
ROLE_PASS_THROUGH = 'pass_through'
ROLE_ORDINARY_STOP = 'ordinary_stop'
YAW_SOURCE_NONE = 'none'
YAW_SOURCE_INCOMING = 'incoming_edge'

#: Failure codes (plan section 9).  They are stable API values: the mission row,
#: the web page and the evidence rows all use these exact strings.
FAIL_POLICY_UNSUPPORTED = 'ARRIVAL_POLICY_UNSUPPORTED'
FAIL_CONFIG_INVALID = 'ORDINARY_STOP_CONFIG_INVALID'
FAIL_CONFIG_STALE = 'ORDINARY_STOP_CONFIG_STALE'
FAIL_TURN_NOT_ALLOWED = 'NODE_TURN_NOT_ALLOWED'
FAIL_FIXED_YAW_CONFLICT = 'ARRIVAL_FIXED_YAW_CONFLICT'
FAIL_START_ANCHOR = 'START_ANCHOR_MISMATCH'
FAIL_STOP_NOT_CONFIRMED = 'NODE_STOP_NOT_CONFIRMED'
FAIL_FEEDBACK_STALE = 'MOTION_FEEDBACK_STALE'
FAIL_POSE_STALE = 'ARRIVAL_POSE_STALE'
FAIL_YAW_LIMIT = 'ARRIVAL_YAW_LIMIT'
FAIL_DRIFT = 'ARRIVAL_DRIFT'
FAIL_YAW_UNCONFIRMED = 'ARRIVAL_YAW_UNCONFIRMED'
FAIL_TIMEOUT = 'NODE_ARRIVAL_TIMEOUT'
FAIL_INTERRUPTED = 'ARRIVAL_INTERRUPTED'
#: Plan 50 codes.  They are HTTP error codes *and* mission reason codes, so the
#: page, the trace and the export never disagree about why a mission stopped.
FAIL_PROFILE_REQUIRED = 'EXECUTION_PROFILE_REQUIRED'
FAIL_PROFILE_UNSUPPORTED = 'EXECUTION_PROFILE_UNSUPPORTED'
FAIL_PROFILE_MISMATCH = 'EXECUTION_PROFILE_MISMATCH'
FAIL_CONTRACT_UNSUPPORTED = 'EXECUTION_CONTRACT_UNSUPPORTED'
FAIL_IMPLEMENTATION_MISMATCH = 'IMPLEMENTATION_MISMATCH'
FAIL_IMPLEMENTATION_INCOMPLETE = 'IMPLEMENTATION_INCOMPLETE'
FAIL_REQUEST_CONFLICT = 'REQUEST_ID_CONFLICT'
FAIL_PREVIEW_STALE = 'PREVIEW_STALE'
FAIL_APPROACH_NOT_CAPTURED = 'APPROACH_NOT_CAPTURED'
FAIL_SEGMENT_TOO_SHORT = 'SEGMENT_TOO_SHORT'
FAIL_TERMINAL_ENVELOPE = 'TERMINAL_ENVELOPE_EXCEEDED'
FAIL_STOP_POSITION = 'STOP_POSITION_OUTSIDE'
FAIL_BRAKING_UNVERIFIED = 'BRAKING_MODEL_UNVERIFIED'
FAIL_YAW_STALLED = 'YAW_RESPONSE_STALLED'
FAIL_YAW_REVERSED = 'YAW_RESPONSE_REVERSED'

_ID_PATTERN = re.compile(r'^[A-Za-z0-9][A-Za-z0-9_.-]{0,63}$')
_CONFIG_KEYS = {
    'schema_version', 'enabled', 'config_id', 'map_id', 'map_revision',
    'graph_revision', 'robot_geometry_hash', 'clearance_evidence_id',
    'ordinary_node_ids', 'spin_node_ids', 'robot_radius_m',
    'clearance_margin_m', 'notes',
}


class OrdinaryStopError(ValueError):
    """A policy, configuration or snapshot violation with a stable code."""

    def __init__(self, code, message):
        super().__init__(message)
        self.code = code
        self.message = message


def _finite(*values):
    return all(
        isinstance(value, (int, float)) and not isinstance(value, bool)
        and math.isfinite(float(value))
        for value in values)


def _clean_id(value, what):
    if not isinstance(value, str) or not _ID_PATTERN.fullmatch(value.strip()):
        raise OrdinaryStopError(
            FAIL_CONFIG_INVALID,
            f'{what} 只能包含字母、数字、下划线、点或连字符')
    return value.strip()


def normalize_arrival_policy(value):
    """``None`` for the legacy policy, else the only supported policy string.

    An unknown non-empty value is rejected instead of falling back: a typo must
    never quietly run the old semantics while the mission claims the new one
    (plan section 4.1).
    """

    if value is None:
        return None
    if not isinstance(value, str):
        raise OrdinaryStopError(
            FAIL_POLICY_UNSUPPORTED, 'arrival_policy 必须是字符串')
    text = value.strip().lower()
    if not text:
        return None
    if text not in ARRIVAL_POLICIES:
        raise OrdinaryStopError(
            FAIL_POLICY_UNSUPPORTED,
            'arrival_policy 只能是 ' + '/'.join(ARRIVAL_POLICIES)
            + f'（收到 {value!r}）')
    return text


def policy_error_code(error):
    """Map any exception from this module to a stable mission reason code."""

    if isinstance(error, OrdinaryStopError):
        return error.code
    return FAIL_CONFIG_INVALID


# ----------------------------------------------------------------------
# parameters
# ----------------------------------------------------------------------
@dataclass(frozen=True)
class OrdinaryStopParams:
    """Candidate values of plan section 3.3: one definition, hashed.

    These are *candidate* numbers, not measured vehicle parameters.  Changing
    any of them changes ``config_hash`` so an old mission snapshot can no longer
    be executed with new tolerances (plan section 4.3).
    """

    # trigger band (same as S2): stop within the band on the same cycle
    stop_long_m: float = 0.02
    stop_lat_m: float = 0.03
    # acceptance box: per-axis, NOT radial (plan 3.3 note)
    arrival_long_m: float = 0.05
    arrival_lat_m: float = 0.05
    # stop correcting at 1 deg, accept at 3 deg (hysteresis)
    stop_yaw_rad: float = math.radians(1.0)
    accept_yaw_rad: float = math.radians(3.0)
    # provable stillness
    quiet_s: float = 0.5
    quiet_min_odom_stamps: int = 5
    stable_s: float = 1.0
    stable_min_pose_stamps: int = 5
    stable_min_odom_stamps: int = 5
    motion_linear_m_s: float = 0.01
    motion_angular_rad_s: float = 0.01
    source_stale_s: float = 0.5
    # bounded in-place correction
    max_correction_yaw_rad: float = math.radians(15.0)
    correction_gain: float = 1.8
    correction_min_rad_s: float = 0.06
    correction_max_rad_s: float = 0.15
    max_linear_m_s: float = 0.05
    approach_linear_m_s: float = 0.03
    max_angular_accel_rad_s2: float = 0.30
    # budgets (never reset by a retry inside one node)
    brake_timeout_s: float = 3.0
    verify_timeout_s: float = 3.0
    correction_total_s: float = 20.0
    correction_entries: int = 2
    node_total_s: float = 30.0
    start_anchor_tolerance_m: float = 0.05
    start_check_timeout_s: float = 3.0

    def to_dict(self):
        return {
            name: (round(float(value), 9)
                   if isinstance(value, float) else int(value))
            for name, value in self.__dict__.items()
        }

    def validate(self):
        positive = (
            'stop_long_m', 'stop_lat_m', 'arrival_long_m', 'arrival_lat_m',
            'stop_yaw_rad', 'accept_yaw_rad', 'quiet_s', 'stable_s',
            'motion_linear_m_s', 'motion_angular_rad_s', 'source_stale_s',
            'max_correction_yaw_rad', 'correction_gain',
            'correction_min_rad_s', 'correction_max_rad_s',
            'max_linear_m_s', 'approach_linear_m_s',
            'max_angular_accel_rad_s2', 'brake_timeout_s', 'verify_timeout_s',
            'correction_total_s', 'node_total_s', 'start_anchor_tolerance_m',
            'start_check_timeout_s')
        for name in positive:
            value = getattr(self, name)
            if not _finite(value) or value <= 0.0:
                raise OrdinaryStopError(
                    FAIL_CONFIG_INVALID, f'参数 {name} 必须是正有限数值')
        for name in ('quiet_min_odom_stamps', 'stable_min_pose_stamps',
                     'stable_min_odom_stamps', 'correction_entries'):
            value = getattr(self, name)
            if (isinstance(value, bool) or not isinstance(value, int)
                    or value <= 0):
                raise OrdinaryStopError(
                    FAIL_CONFIG_INVALID, f'参数 {name} 必须是正整数')
        if self.stop_yaw_rad >= self.accept_yaw_rad:
            raise OrdinaryStopError(
                FAIL_CONFIG_INVALID, '纠偏停止角必须小于到站验收角')
        if self.correction_min_rad_s > self.correction_max_rad_s:
            raise OrdinaryStopError(
                FAIL_CONFIG_INVALID, '最小角速度不能大于最大角速度')
        return self


# ----------------------------------------------------------------------
# on-site permission configuration
# ----------------------------------------------------------------------
@dataclass(frozen=True)
class OrdinaryStopConfig:
    """Parsed ``STATION_ORDINARY_STOP_CONFIG`` file (plan section 4.2).

    ``enabled`` is the on-site switch.  The lists name the nodes that were
    *verified on site* to be ordinary stop points / to have full-body spin
    clearance.  This class never invents them: an empty list means "not
    approved", not "all nodes".
    """

    enabled: bool
    config_id: str
    map_id: str
    map_revision: int
    graph_revision: int
    robot_geometry_hash: str
    clearance_evidence_id: str
    ordinary_node_ids: tuple = ()
    spin_node_ids: tuple = ()
    robot_radius_m: float = 0.0
    clearance_margin_m: float = 0.0
    params: OrdinaryStopParams = field(default_factory=OrdinaryStopParams)
    source_path: str = ''
    schema_version: int = SCHEMA_VERSION

    def to_dict(self):
        return {
            'schema_version': int(self.schema_version),
            'enabled': bool(self.enabled),
            'config_id': self.config_id,
            'map_id': self.map_id,
            'map_revision': int(self.map_revision),
            'graph_revision': int(self.graph_revision),
            'robot_geometry_hash': self.robot_geometry_hash,
            'clearance_evidence_id': self.clearance_evidence_id,
            'ordinary_node_ids': list(self.ordinary_node_ids),
            'spin_node_ids': list(self.spin_node_ids),
            'robot_radius_m': round(float(self.robot_radius_m), 9),
            'clearance_margin_m': round(float(self.clearance_margin_m), 9),
            'params': self.params.to_dict(),
        }

    def config_hash(self):
        return _canonical_hash({
            'policy': POLICY_INCOMING_HEADING_V1,
            'config': self.to_dict(),
        })

    def to_snapshot(self):
        """Immutable route snapshot: everything the executor needs to re-check.

        The file path is deliberately *not* part of the snapshot: the executor
        must not re-read a mutable file, and a board path is site data.
        """

        data = self.to_dict()
        data.pop('enabled', None)
        data['policy'] = POLICY_INCOMING_HEADING_V1
        data['config_hash'] = self.config_hash()
        return data

    def ready(self, allow_test_evidence=False):
        """``(bool, code, message)``: may a new-policy route be created?

        ``allow_test_evidence`` is accepted for interface parity with the plan 50
        configuration; the report 44 file has no test-only evidence concept.
        """

        del allow_test_evidence

        if not self.enabled:
            return (False, FAIL_CONFIG_INVALID,
                    '普通节点停车配置未启用（enabled=false）')
        if not self.ordinary_node_ids:
            return (False, FAIL_CONFIG_INVALID, '普通节点清单为空，未批准任何节点')
        if not self.spin_node_ids:
            return (False, FAIL_CONFIG_INVALID, '转动净空节点清单为空')
        if self.robot_radius_m <= 0.0 or self.clearance_margin_m < 0.0:
            return (False, FAIL_CONFIG_INVALID,
                    '未提供实测车体半径或净空余量')
        return True, '', ''

    def readiness(self, allow_test_evidence=False):
        ready, code, message = self.ready(
            allow_test_evidence=allow_test_evidence)
        return {
            'configured': True,
            'enabled': bool(self.enabled),
            'ready': bool(ready),
            'reason_code': code,
            'message': message,
            'config_id': self.config_id,
            'config_hash': self.config_hash(),
            'policy': POLICY_INCOMING_HEADING_V1,
            'map_id': self.map_id,
            'map_revision': self.map_revision,
            'graph_revision': self.graph_revision,
            'ordinary_node_ids': list(self.ordinary_node_ids),
            'spin_node_ids': list(self.spin_node_ids),
        }

    def node_spin_allowed(self, node_id):
        return bool(self.enabled
                    and node_id in self.ordinary_node_ids
                    and node_id in self.spin_node_ids)


def unconfigured_readiness(message='未配置普通节点停车许可'):
    return {
        'configured': False,
        'enabled': False,
        'ready': False,
        'reason_code': FAIL_CONFIG_INVALID,
        'message': message,
        'config_id': None,
        'config_hash': None,
        'policy': POLICY_INCOMING_HEADING_V1,
        'ordinary_node_ids': [],
        'spin_node_ids': [],
    }


def _canonical_hash(payload):
    encoded = json.dumps(
        payload, sort_keys=True, separators=(',', ':'),
        ensure_ascii=False, allow_nan=False).encode('utf-8')
    return hashlib.sha256(encoded).hexdigest()


def _require_int(data, key, minimum=0):
    value = data.get(key)
    if isinstance(value, bool) or not isinstance(value, int) or value < minimum:
        raise OrdinaryStopError(
            FAIL_CONFIG_INVALID, f'{key} 必须是 >= {minimum} 的整数')
    return value


def _require_str(data, key):
    value = data.get(key)
    if not isinstance(value, str) or not value.strip():
        raise OrdinaryStopError(FAIL_CONFIG_INVALID, f'{key} 必须是非空字符串')
    return value.strip()


def _node_list(data, key):
    value = data.get(key)
    if not isinstance(value, list):
        raise OrdinaryStopError(FAIL_CONFIG_INVALID, f'{key} 必须是数组')
    cleaned = []
    for item in value:
        node_id = _clean_id(item, key)
        if node_id in cleaned:
            raise OrdinaryStopError(
                FAIL_CONFIG_INVALID, f'{key} 中存在重复节点 {node_id}')
        cleaned.append(node_id)
    return tuple(sorted(cleaned))


def _optional_positive(data, key):
    value = data.get(key)
    if value is None:
        return 0.0
    if not _finite(value) or value < 0.0:
        raise OrdinaryStopError(
            FAIL_CONFIG_INVALID, f'{key} 必须是非负有限数值或 null')
    return float(value)


def config_from_dict(data, source_path=''):
    """Validate one permission file.  Unknown keys are refused, not ignored.

    ``schema_version`` selects the parser: 1 is the report 44 file (unchanged),
    2 is the plan 50 grouped file.  An unknown schema is refused instead of
    being read with one of the two.
    """

    if not isinstance(data, dict):
        raise OrdinaryStopError(FAIL_CONFIG_INVALID, '配置必须是 JSON 对象')
    schema = data.get('schema_version')
    if schema == SCHEMA_VERSION_V2 and not isinstance(schema, bool):
        return line_stop_config_from_dict(data, source_path=source_path)
    unknown = sorted(set(data) - _CONFIG_KEYS)
    if unknown:
        raise OrdinaryStopError(
            FAIL_CONFIG_INVALID, f'配置包含未知字段: {", ".join(unknown)}')
    if schema != SCHEMA_VERSION or isinstance(schema, bool):
        raise OrdinaryStopError(
            FAIL_CONFIG_INVALID,
            f'schema_version 必须为 {SCHEMA_VERSION} 或 {SCHEMA_VERSION_V2}')
    enabled = data.get('enabled')
    if not isinstance(enabled, bool):
        raise OrdinaryStopError(FAIL_CONFIG_INVALID, 'enabled 必须是布尔值')
    config = OrdinaryStopConfig(
        enabled=enabled,
        config_id=_clean_id(_require_str(data, 'config_id'), 'config_id'),
        map_id=_require_str(data, 'map_id'),
        map_revision=_require_int(data, 'map_revision'),
        graph_revision=_require_int(data, 'graph_revision'),
        robot_geometry_hash=_require_str(data, 'robot_geometry_hash'),
        clearance_evidence_id=_require_str(data, 'clearance_evidence_id'),
        ordinary_node_ids=_node_list(data, 'ordinary_node_ids'),
        spin_node_ids=_node_list(data, 'spin_node_ids'),
        robot_radius_m=_optional_positive(data, 'robot_radius_m'),
        clearance_margin_m=_optional_positive(data, 'clearance_margin_m'),
        source_path=str(source_path or ''),
    )
    config.params.validate()
    if config.enabled:
        missing = [
            node for node in config.ordinary_node_ids
            if node not in config.spin_node_ids
        ]
        if missing:
            raise OrdinaryStopError(
                FAIL_CONFIG_INVALID,
                '普通节点缺少转动许可: ' + ', '.join(missing))
    return config


def load_config(path=None, environ=None):
    """Load the permission file, or ``None`` when the path is unset/missing.

    Missing file and empty path are *not* hard errors: they mean "not
    configured", which keeps old missions working and makes the new policy
    refuse to start with ``ORDINARY_STOP_CONFIG_INVALID`` (plan section 4.2).
    A file that exists but is malformed *is* an error.
    """

    environ = os.environ if environ is None else environ
    raw = path if path is not None else environ.get(CONFIG_ENV, '')
    raw = str(raw or '').strip()
    if not raw:
        return None
    expanded = os.path.expanduser(raw)
    if not os.path.isabs(expanded):
        # A relative path would resolve against the service working directory,
        # which is not a stable site configuration (plan section 4.2).
        raise OrdinaryStopError(
            FAIL_CONFIG_INVALID,
            f'{CONFIG_ENV} 必须是绝对路径（收到 {raw!r}）')
    resolved = os.path.abspath(expanded)
    if not os.path.isfile(resolved):
        return None
    try:
        with open(resolved, 'r', encoding='utf-8') as handle:
            data = json.load(handle)
    except (OSError, json.JSONDecodeError) as error:
        raise OrdinaryStopError(
            FAIL_CONFIG_INVALID, f'读取普通节点停车配置失败: {error}') from error
    return config_from_dict(data, source_path=resolved)


# ----------------------------------------------------------------------
# route / snapshot validation
# ----------------------------------------------------------------------
def incoming_yaw(previous, point):
    """Heading of the frozen directed edge ``previous -> point``.

    ``atan2(0, 0)`` is not a heading: coincident or too-short points return
    ``None`` so the caller can refuse the route instead of demanding "+x".
    """

    dx = float(point[0]) - float(previous[0])
    dy = float(point[1]) - float(previous[1])
    if not (_finite(dx) and _finite(dy)):
        return None
    if math.hypot(dx, dy) < 1e-6:
        return None
    return math.atan2(dy, dx)


def validate_route(config, *, map_id, map_revision, graph_revision,
                   node_ids, node_facts):
    """Refuse a new-policy route that has no on-site permission (plan 4.2).

    ``node_facts`` is a sequence of ``{'id', 'approach_yaw', 'dock_mode'}``
    dicts.  Keeping it a plain mapping avoid importing the graph module here.
    """

    if config is None:
        raise OrdinaryStopError(
            FAIL_CONFIG_INVALID, '未配置普通节点停车许可，无法创建新策略路线')
    ready, code, message = config.ready()
    if not ready:
        raise OrdinaryStopError(code, message)
    if (str(map_id) != config.map_id
            or int(map_revision) != config.map_revision
            or int(graph_revision) != config.graph_revision):
        raise OrdinaryStopError(
            FAIL_CONFIG_STALE,
            '配置绑定的地图/图版本与当前活动图不一致，请重新核查并更新配置')
    if len(node_ids) < 2:
        raise OrdinaryStopError(
            FAIL_POLICY_UNSUPPORTED, '新策略路线至少需要起点和终点两个节点')
    facts = {str(item['id']): item for item in node_facts}
    for node_id in node_ids:
        fact = facts.get(str(node_id))
        if fact is None:
            raise OrdinaryStopError(
                FAIL_CONFIG_STALE, f'节点 {node_id} 不在当前图中')
        if str(node_id) not in config.ordinary_node_ids:
            raise OrdinaryStopError(
                FAIL_TURN_NOT_ALLOWED,
                f'节点 {node_id} 未列入已确认的普通停车节点清单')
        if str(node_id) not in config.spin_node_ids:
            raise OrdinaryStopError(
                FAIL_TURN_NOT_ALLOWED,
                f'节点 {node_id} 未核查原地转动净空')
        if fact.get('approach_yaw') is not None:
            raise OrdinaryStopError(
                FAIL_FIXED_YAW_CONFLICT,
                f'节点 {node_id} 配置了固定终点朝向，与按驶入方向停车冲突')
        # Plan 72 P2: a *dock* node's visual-docking intent is the dock
        # profile, not a conflict with the ordinary stop policy; only a normal
        # node carrying a legacy visual-dock mode is still refused.
        if (str(fact.get('dock_mode') or '') == 'aruco'
                and str(fact.get('kind') or '') != 'dock'):
            raise OrdinaryStopError(
                FAIL_FIXED_YAW_CONFLICT,
                f'节点 {node_id} 使用视觉精停，与普通节点停车策略冲突')
    return True


def validate_snapshot(policy, snapshot, points, node_ids, config):
    """Re-check a frozen route at execution time (plan section 4.3).

    Checks the hash, the field complete-ness, the point/node order and that the
    frozen yaw really is the heading of the frozen edge.  It never recomputes
    targets from the *active* graph.
    """

    policy = normalize_arrival_policy(policy)
    if policy == POLICY_INCOMING_HEADING_V2:
        raise OrdinaryStopError(
            FAIL_POLICY_UNSUPPORTED,
            'incoming_heading_v2 不能由 V1 快照校验器执行')
    if config is None:
        raise OrdinaryStopError(
            FAIL_CONFIG_INVALID, '板端未配置普通节点停车许可')
    ready, code, message = config.ready()
    if not ready:
        raise OrdinaryStopError(code, message)
    if not isinstance(snapshot, dict):
        raise OrdinaryStopError(FAIL_CONFIG_INVALID, '路线缺少 arrival_config 快照')
    expected = config.config_hash()
    if snapshot.get('config_hash') != expected:
        raise OrdinaryStopError(
            FAIL_CONFIG_STALE, '路线冻结的配置与当前板端配置不一致')
    if (snapshot.get('config_id') != config.config_id
            or str(snapshot.get('map_id')) != config.map_id
            or snapshot.get('map_revision') != config.map_revision
            or snapshot.get('graph_revision') != config.graph_revision):
        raise OrdinaryStopError(
            FAIL_CONFIG_STALE, '路线快照的地图/图/配置绑定与当前配置不一致')
    if len(points) != len(node_ids) or len(points) < 2:
        raise OrdinaryStopError(
            FAIL_CONFIG_INVALID, '路线点数量与节点顺序不一致')
    first = points[0]
    if (getattr(first, 'stop_role', None) != ROLE_START_ANCHOR
            or getattr(first, 'yaw', None) is not None
            or getattr(first, 'yaw_source', None) != YAW_SOURCE_NONE
            or getattr(first, 'spin_allowed', False) is not True
            or getattr(first, 'node_id', None) != str(node_ids[0])):
        raise OrdinaryStopError(
            FAIL_CONFIG_INVALID, '起点必须只是无朝向锚点且带明确转动许可')
    for index, point in enumerate(points[1:], start=1):
        node_id = str(node_ids[index])
        if getattr(point, 'node_id', None) != node_id:
            raise OrdinaryStopError(
                FAIL_CONFIG_INVALID, f'第 {index + 1} 点节点顺序与快照不一致')
        if getattr(point, 'stop_role', None) != ROLE_ORDINARY_STOP:
            raise OrdinaryStopError(
                FAIL_CONFIG_INVALID, f'节点 {node_id} 不是普通停车点')
        if getattr(point, 'yaw_source', None) != YAW_SOURCE_INCOMING:
            raise OrdinaryStopError(
                FAIL_CONFIG_INVALID, f'节点 {node_id} 的朝向来源不是驶入边')
        yaw = getattr(point, 'yaw', None)
        if not _finite(yaw):
            raise OrdinaryStopError(
                FAIL_CONFIG_INVALID, f'节点 {node_id} 缺少冻结的驶入朝向')
        frozen = incoming_yaw(
            (points[index - 1].x, points[index - 1].y), (point.x, point.y))
        if frozen is None:
            raise OrdinaryStopError(
                FAIL_CONFIG_INVALID, f'节点 {node_id} 与上一点重合，无驶入朝向')
        if abs(math.atan2(math.sin(yaw - frozen), math.cos(yaw - frozen))) > 1e-6:
            raise OrdinaryStopError(
                FAIL_CONFIG_INVALID,
                f'节点 {node_id} 的冻结朝向与冻结坐标不一致')
        if getattr(point, 'spin_allowed', False) is not True:
            raise OrdinaryStopError(
                FAIL_TURN_NOT_ALLOWED, f'节点 {node_id} 缺少原地转动许可')
        if node_id not in config.ordinary_node_ids:
            raise OrdinaryStopError(
                FAIL_TURN_NOT_ALLOWED, f'节点 {node_id} 不在普通停车节点清单')
        if node_id not in config.spin_node_ids:
            raise OrdinaryStopError(
                FAIL_TURN_NOT_ALLOWED, f'节点 {node_id} 未核查转动净空')
    return True


# ----------------------------------------------------------------------
# stop feedback
# ----------------------------------------------------------------------
@dataclass(frozen=True)
class MotionSample:
    """One底盘 odom sample: measured twist plus both clocks.

    ``source_stamp`` is the ROS header stamp of the odometry message and
    ``received_mono`` the local monotonic receive time.  A repeated (frozen)
    source stamp must not be able to advance any window.
    """

    vx: float
    vy: float
    wz: float
    source_stamp: float
    received_mono: float


class StopWindow:
    """Prove "actually stopped", not "commanded zero" (plan sections 3.3, 6).

    The window counts *distinct* pose and odom source stamps, refuses a frozen
    or regressing source, and drops the accumulated evidence as soon as the
    measured twist exceeds the stillness threshold.  It never uses the
    commanded velocity and never treats a missing sample as zero.
    """

    def __init__(self, duration_s, params=None, min_pose_stamps=0,
                 min_odom_stamps=5, label=''):
        self.params = params or OrdinaryStopParams()
        self.duration_s = float(duration_s)
        self.min_pose_stamps = int(min_pose_stamps)
        self.min_odom_stamps = int(min_odom_stamps)
        self.label = label
        self._pose_stamps = set()
        self._odom_stamps = set()
        self._since = None
        self._last_pose = None
        self._last_odom = None
        self._pose_advance = None
        self._odom_advance = None
        self._last = self._empty()

    def _empty(self):
        return {
            'ok': False, 'reason': '', 'held_s': 0.0,
            'pose_stamps': 0, 'odom_stamps': 0,
            'vx': None, 'vy': None, 'wz': None,
            'odom_age': None, 'pose_age': None, 'quiet': False,
        }

    def reset(self):
        """Full reset: used when a new stop phase starts."""

        self._pose_stamps.clear()
        self._odom_stamps.clear()
        self._since = None
        self._last_pose = None
        self._last_odom = None
        self._pose_advance = None
        self._odom_advance = None
        self._last = self._empty()

    def _clear(self, reason=''):
        """Keep source liveness, drop the accumulated stillness evidence."""

        self._pose_stamps.clear()
        self._odom_stamps.clear()
        self._since = None
        result = dict(self._last)
        result.update({'ok': False, 'reason': reason, 'held_s': 0.0,
                       'pose_stamps': 0, 'odom_stamps': 0})
        self._last = result
        return result

    def update(self, now, pose_stamp, motion):
        params = self.params
        result = dict(self._empty())
        if not _finite(now):
            return self._fail(result, FAIL_FEEDBACK_STALE, '控制时钟无效')
        if motion is None:
            return self._fail(result, FAIL_FEEDBACK_STALE, '缺少底盘 odom 反馈')
        if not _finite(motion.vx, motion.vy, motion.wz,
                       motion.source_stamp, motion.received_mono):
            return self._fail(result, FAIL_FEEDBACK_STALE, 'odom 反馈不是有限数值')
        if motion.received_mono > now + 1e-3:
            return self._fail(result, FAIL_FEEDBACK_STALE, 'odom 接收时刻在未来')
        age = now - motion.received_mono
        if age > params.source_stale_s:
            return self._fail(result, FAIL_FEEDBACK_STALE,
                              f'odom 接收已过期 {age:.2f}s')
        if not _finite(pose_stamp):
            return self._fail(result, FAIL_POSE_STALE, '位姿时间戳无效')

        stamp = float(motion.source_stamp)
        if self._last_odom is None or stamp > self._last_odom + 1e-9:
            self._last_odom = stamp
            self._odom_advance = now
        elif stamp < self._last_odom - 1e-9:
            return self._fail(result, FAIL_FEEDBACK_STALE, 'odom 源时戳回退')
        if self._odom_advance is None:
            self._odom_advance = now
        if now - self._odom_advance > params.source_stale_s:
            return self._fail(result, FAIL_FEEDBACK_STALE,
                              'odom 源时戳停止推进')

        pose = float(pose_stamp)
        if self._last_pose is None or pose > self._last_pose + 1e-9:
            self._last_pose = pose
            self._pose_advance = now
        elif pose < self._last_pose - 1e-9:
            return self._fail(result, FAIL_POSE_STALE, '位姿时间戳回退')
        if self._pose_advance is None:
            self._pose_advance = now
        if now - self._pose_advance > params.source_stale_s:
            return self._fail(result, FAIL_POSE_STALE, '位姿时间戳停止推进')

        quiet = (abs(motion.vx) <= params.motion_linear_m_s
                 and abs(motion.vy) <= params.motion_linear_m_s
                 and abs(motion.wz) <= params.motion_angular_rad_s)
        result.update({
            'vx': float(motion.vx), 'vy': float(motion.vy),
            'wz': float(motion.wz), 'odom_age': round(age, 4),
            'pose_age': round(now - self._pose_advance, 4),
            'quiet': bool(quiet),
        })
        if not quiet:
            cleared = self._clear('')
            cleared.update({key: result[key] for key in
                            ('vx', 'vy', 'wz', 'odom_age', 'pose_age',
                             'quiet')})
            return cleared

        if self._since is None:
            self._since = now
            self._pose_stamps.clear()
            self._odom_stamps.clear()
        self._pose_stamps.add(pose)
        self._odom_stamps.add(stamp)
        held = now - self._since
        result.update({
            'held_s': round(held, 4),
            'pose_stamps': len(self._pose_stamps),
            'odom_stamps': len(self._odom_stamps),
            'ok': bool(held >= self.duration_s
                       and len(self._pose_stamps) >= self.min_pose_stamps
                       and len(self._odom_stamps) >= self.min_odom_stamps),
        })
        self._last = result
        return result

    def _fail(self, result, code, message):
        self._pose_stamps.clear()
        self._odom_stamps.clear()
        self._since = None
        result.update({'ok': False, 'reason': code, 'detail': message})
        self._last = result
        return result

    def snapshot(self):
        data = dict(self._last)
        data['label'] = self.label
        data['duration_s'] = self.duration_s
        return data


# ======================================================================
# Plan 50: ``nav_line_stop_v2`` / ``incoming_heading_v2``
#
# Everything below is additive.  The V1 classes and their snapshots are
# untouched on purpose: an old mission must keep its exact hash and behaviour.
# ======================================================================
_IDENTITY_KEYS = {
    'contract_version', 'map_id', 'map_revision', 'graph_revision',
    'implementation_id',
}
_MEASUREMENT_KEYS = {
    'reference_point_id', 'reference_point_offset_m', 'robot_radius_m',
    'clearance_margin_m', 'tau_bound_s', 'a_brake_min_m_s2',
    'spin_envelope_radius_m', 'measured_at', 'measured_by', 'load_kg',
}
_EVIDENCE_KEYS = {
    'id', 'method', 'recorded_at', 'recorded_by', 'raw_data', 'test_only',
    'applicable_to',
}
#: Plan 52 R1: the *only* way an operator may replace the measured braking
#: numbers.  The override has to be at least as conservative as the measurement
#: (``tau >= measured_tau`` and ``a <= measured_a``); anything else is refused
#: instead of silently running a shorter braking envelope than was measured.
_BINDING_KEYS = ('tau_bound_s', 'a_brake_min_m_s2')
_V2_KEYS = {
    'schema_version', 'execution_profile', 'enabled', 'config_id', 'identity',
    'guidance_params', 'stop_params', 'site_measurements', 'permissions',
    'evidence', 'backup_checkpoint_id', 'notes', 'control_binding',
}
#: Measurements that must be *real* on-site numbers before ``site_ready`` may
#: be true.  ``None`` is a first-class value here: it means "not measured" and
#: must never be filled with a Python default to look approved.
_REQUIRED_MEASUREMENTS = (
    'reference_point_id', 'robot_radius_m', 'clearance_margin_m',
    'tau_bound_s', 'a_brake_min_m_s2', 'spin_envelope_radius_m',
    'measured_at', 'measured_by',
)


def effective_control_parameters(measurements, guidance, binding=None):
    """Bind the measured braking data into the one control parameter set.

    Plan 52 R1: the previous implementation validated ``site_measurements`` for
    readiness but then let the pilot read ``guidance_params``, so a fully
    measured site still drove with the candidate 0.20 s / 0.10 m/s^2 numbers.
    Two groups of numbers, one of them wrong, is worse than an unmeasured site
    because nothing looks broken.

    This function is the *only* place that decides ``tau_bound_s`` and
    ``a_brake_min`` for control.  Its result is stored in the parsed config, so
    the preview, the short-edge check, the frozen snapshot, the controller and
    the export all see the same values, and ``config_hash`` covers them.

    ``binding`` is the optional ``control_binding`` block: an operator may pick
    a *more* conservative value than measured (``tau >= measured_tau``,
    ``a <= measured_a``).  A value that would shorten the braking envelope is
    refused with ``BRAKING_MODEL_UNVERIFIED`` rather than accepted quietly.

    Returns ``(bound_guidance, report)``.  With unmeasured fields the candidate
    numbers are returned unchanged and the report says so; ``site_ready`` is
    already false in that case.
    """

    from dataclasses import replace

    binding = dict(binding or {})
    measured_tau = measurements.get('tau_bound_s')
    measured_a = measurements.get('a_brake_min_m_s2')
    report = {
        'tau_bound_s': round(float(guidance.tau_bound_s), 9),
        'a_brake_min_m_s2': round(float(guidance.a_brake_min), 9),
        'measured_tau_bound_s': measured_tau,
        'measured_a_brake_min_m_s2': measured_a,
        'candidate_tau_bound_s': round(float(guidance.tau_bound_s), 9),
        'candidate_a_brake_min_m_s2': round(float(guidance.a_brake_min), 9),
        'override_tau_bound_s': binding.get('tau_bound_s'),
        'override_a_brake_min_m_s2': binding.get('a_brake_min_m_s2'),
        'source': 'candidate_unmeasured',
        'bound': False,
        'conservative': None,
    }
    if measured_tau is None or measured_a is None:
        return guidance, report

    tau = float(measured_tau)
    deceleration = float(measured_a)
    source = 'site_measurement'
    override_tau = binding.get('tau_bound_s')
    if override_tau is not None:
        if float(override_tau) < tau - 1e-12:
            raise OrdinaryStopError(
                FAIL_BRAKING_UNVERIFIED,
                'control_binding.tau_bound_s'
                f'（{float(override_tau):.3f}s）小于实测延迟'
                f'（{tau:.3f}s），会低估制动距离，拒绝')
        tau = float(override_tau)
        source = 'conservative_override'
    override_a = binding.get('a_brake_min_m_s2')
    if override_a is not None:
        if float(override_a) > deceleration + 1e-12:
            raise OrdinaryStopError(
                FAIL_BRAKING_UNVERIFIED,
                'control_binding.a_brake_min_m_s2'
                f'（{float(override_a):.3f} m/s²）大于实测最小减速度'
                f'（{deceleration:.3f} m/s²），会低估制动距离，拒绝')
        deceleration = float(override_a)
        source = 'conservative_override'

    bound = replace(guidance, tau_bound_s=tau, a_brake_min=deceleration)
    report.update({
        'tau_bound_s': round(tau, 9),
        'a_brake_min_m_s2': round(deceleration, 9),
        'source': source,
        'bound': True,
        'conservative': bool(tau >= float(measured_tau) - 1e-12
                             and deceleration <= float(measured_a) + 1e-12),
    })
    return bound, report


def apply_reference_offset(pose, offset):
    """Control-reference-point pose from the chassis pose (plan section 4).

    ``offset`` is ``(x, y, yaw)`` from the chassis frame to the measured control
    reference point.  The frozen node coordinates and heading are expressed *at
    that same reference point*, so with a zero/absent offset the transform is
    the identity and nothing changes for the current base-frame site.

    A non-zero offset is applied here, once, to the pose the pilot measures
    against; transforming the pose but not the targets (or the other way round)
    is exactly the mixture plan section 4 forbids.
    """

    if not offset:
        return float(pose[0]), float(pose[1]), float(pose[2])
    offset_x, offset_y, offset_yaw = (float(item) for item in offset)
    if offset_x == 0.0 and offset_y == 0.0 and offset_yaw == 0.0:
        return float(pose[0]), float(pose[1]), float(pose[2])
    yaw = float(pose[2])
    cos_yaw, sin_yaw = math.cos(yaw), math.sin(yaw)
    return (float(pose[0]) + cos_yaw * offset_x - sin_yaw * offset_y,
            float(pose[1]) + sin_yaw * offset_x + cos_yaw * offset_y,
            math.atan2(math.sin(yaw + offset_yaw), math.cos(yaw + offset_yaw)))


def reference_offset(measurements):
    """Frozen ``(x, y, yaw)`` offset or ``None`` when unmeasured/absent."""

    value = (measurements or {}).get('reference_point_offset_m')
    if not value:
        return None
    if (not isinstance(value, (list, tuple)) or len(value) != 3
            or not _finite(*value)):
        return None
    return (float(value[0]), float(value[1]), float(value[2]))


def expand_execution_profile(name):
    """Expand one profile name into the frozen execution fields.

    ``None``/empty means "no profile": the historical request, byte for byte.
    An unknown name is refused: it must never fall through to the old pilot
    while the caller believes it asked for the new one (plan section 2).
    """

    if name in (None, ''):
        return None
    if not isinstance(name, str):
        raise OrdinaryStopError(
            FAIL_PROFILE_UNSUPPORTED, 'execution_profile 必须是字符串')
    text = name.strip().lower()
    if not text:
        return None
    if text in LINE_STOP_PROFILES:
        return {
            'execution_profile': text,
            'label': PROFILE_LABELS[text],
            'pilot_version': 'navigation_v3',
            'guidance_policy': GUIDANCE_POLICY_LINE_CAPTURE_V1,
            'arrival_policy': POLICY_INCOMING_HEADING_V2,
            'contract_version': CONTRACT_VERSION,
            'legacy_compat': False,
        }
    if text == EXECUTION_PROFILE_INCOMING_HEADING_V1:
        return {
            'execution_profile': text,
            'label': PROFILE_LABELS[text],
            'pilot_version': 'navigation_v3',
            'guidance_policy': None,
            'arrival_policy': POLICY_INCOMING_HEADING_V1,
            'contract_version': None,
            'legacy_compat': True,
        }
    if text == EXECUTION_PROFILE_LEGACY:
        return {
            'execution_profile': text,
            'label': PROFILE_LABELS[text],
            'pilot_version': None,
            'guidance_policy': None,
            'arrival_policy': None,
            'contract_version': None,
            'legacy_compat': True,
        }
    raise OrdinaryStopError(
        FAIL_PROFILE_UNSUPPORTED,
        'execution_profile 只能是 ' + '/'.join(EXECUTION_PROFILES)
        + f'（收到 {name!r}）')


def check_profile_consistency(profile, payload):
    """A client may repeat the expanded fields, but only identically.

    Plan section 3.2: the server owns the expansion.  Accepting a *different*
    combination would let a page claim "V2" while the frozen route runs
    something else, which is exactly the silent downgrade this plan forbids.
    """

    expanded = expand_execution_profile(profile)
    if expanded is None:
        for key in ('pilot_version', 'guidance_policy', 'arrival_policy',
                    'contract_version'):
            if payload.get(key) not in (None, ''):
                raise OrdinaryStopError(
                    FAIL_PROFILE_UNSUPPORTED,
                    f'未选择 execution_profile 时不能单独指定 {key}')
        return None
    mapping = {
        'pilot_version': expanded['pilot_version'],
        'guidance_policy': expanded['guidance_policy'],
        'arrival_policy': expanded['arrival_policy'],
        'contract_version': expanded['contract_version'],
    }
    for key, expected in mapping.items():
        supplied = payload.get(key)
        if supplied in (None, ''):
            continue
        if key == 'pilot_version':
            normalized = (None if str(supplied).strip().lower() == 'legacy'
                          else str(supplied).strip().lower())
        elif key == 'arrival_policy':
            normalized = normalize_arrival_policy(supplied)
        else:
            normalized = str(supplied).strip().lower() or None
        if normalized != expected:
            raise OrdinaryStopError(
                FAIL_PROFILE_MISMATCH,
                f'{key}={supplied!r} 与 execution_profile={profile} '
                f'展开值 {expected!r} 不一致')
    return expanded


def normalize_contract_version(value, required=False):
    if value in (None, ''):
        if required:
            raise OrdinaryStopError(
                FAIL_CONTRACT_UNSUPPORTED, '缺少 contract_version')
        return None
    if not isinstance(value, str):
        raise OrdinaryStopError(
            FAIL_CONTRACT_UNSUPPORTED, 'contract_version 必须是字符串')
    text = value.strip()
    if text not in SUPPORTED_CONTRACTS:
        raise OrdinaryStopError(
            FAIL_CONTRACT_UNSUPPORTED,
            '不支持的 contract_version: ' + text
            + '（支持 ' + '/'.join(SUPPORTED_CONTRACTS) + '）')
    return text


# ----------------------------------------------------------------------
# V2 stop parameters
# ----------------------------------------------------------------------
@dataclass(frozen=True)
class LineStopParams:
    """Timing/threshold set of the V2 stop contract (plan sections 5-6).

    These are *candidate* software values with the same status as V1's: the
    measured braking/delay numbers live in ``site_measurements`` and are the
    only thing that can make a site ready.
    """

    # stop/verify windows
    quiet_s: float = 0.5
    quiet_min_odom_stamps: int = 5
    stable_s: float = 1.0
    stable_min_pose_stamps: int = 5
    stable_min_odom_stamps: int = 5
    motion_linear_m_s: float = 0.01
    motion_angular_rad_s: float = 0.01
    source_stale_s: float = 0.5
    # yaw correction
    stop_yaw_rad: float = math.radians(1.0)
    accept_yaw_rad: float = math.radians(3.0)
    max_correction_yaw_rad: float = math.radians(15.0)
    correction_gain: float = 1.8
    #: Plan 52 R7: no fixed minimum turn rate by default.  A floor that keeps
    #: commanding 0.06 rad/s (3.44 deg/s) cannot stop below the deadband without
    #: overshooting the 1 deg exit window, and "the simulator could overcome the
    #: deadband" is not a measurement.  0.0 means purely proportional; a site
    #: that has measured a deadband may set a value here and must then provide
    #: the evidence in ``site_measurements``.  Departure alignment uses the same
    #: rule, so a deadband cannot be smuggled in through the departure path.
    correction_min_rad_s: float = 0.0
    correction_max_rad_s: float = 0.10
    max_angular_accel_rad_s2: float = 0.30
    correction_total_s: float = 20.0
    correction_entries: int = 2
    # node budget starts at the first BRAKE_CONFIRM, not at the approach
    node_total_s: float = 30.0
    brake_timeout_s: float = 3.0
    verify_timeout_s: float = 3.0
    # Start region, independent of the final 5 cm stop-accuracy box. Lateral
    # corridor and remaining-distance gates are also checked by the V2 pilot.
    start_anchor_tolerance_m: float = 0.35
    start_check_timeout_s: float = 3.0
    # departure alignment (plan 5.1): independent of the 15 deg stop limit
    departure_max_rad_s: float = 0.15
    departure_accel_rad_s2: float = 0.05
    departure_tolerance_rad: float = math.radians(1.0)
    departure_stable_s: float = 0.35
    departure_min_pose_stamps: int = 3
    departure_timeout_s: float = 30.0
    departure_position_m: float = 0.05
    # Map correction trigger is independent of final stop accuracy. Sites can
    # tolerate small localization yaw updates without stopping each turn.
    departure_map_yaw_pause_rad: float = math.radians(1.0)
    # response guards (plan 6.2)
    yaw_guard_window_s: float = 2.0
    yaw_guard_command_rad: float = math.radians(2.0)
    yaw_guard_response_rad: float = math.radians(0.25)
    yaw_guard_reverse_rad: float = math.radians(1.0)
    # per-segment budget
    segment_timeout_floor_s: float = 90.0
    segment_timeout_per_m_s: float = 50.0
    segment_timeout_margin_s: float = 30.0

    def to_dict(self):
        return {
            item.name: (int(getattr(self, item.name))
                        if isinstance(getattr(self, item.name), int)
                        else round(float(getattr(self, item.name)), 9))
            for item in _fields_of(self)
        }

    def validate(self):
        for item in _fields_of(self):
            name = item.name
            value = getattr(self, name)
            if name in ('quiet_min_odom_stamps', 'stable_min_pose_stamps',
                        'stable_min_odom_stamps', 'correction_entries',
                        'departure_min_pose_stamps'):
                if isinstance(value, bool) or not isinstance(value, int) or value <= 0:
                    raise OrdinaryStopError(
                        FAIL_CONFIG_INVALID, f'参数 {name} 必须是正整数')
                continue
            if name == 'correction_min_rad_s':
                # Plan 52 R7: zero means "no fixed floor"; anything else is an
                # explicitly declared deadband and must still be bounded.
                if not _finite(value) or value < 0.0:
                    raise OrdinaryStopError(
                        FAIL_CONFIG_INVALID,
                        '参数 correction_min_rad_s 必须是非负有限数值'
                        '（0 表示不设固定最小转速）')
                continue
            if not _finite(value) or value <= 0.0:
                raise OrdinaryStopError(
                    FAIL_CONFIG_INVALID, f'参数 {name} 必须是正有限数值')
        if self.stop_yaw_rad >= self.accept_yaw_rad:
            raise OrdinaryStopError(
                FAIL_CONFIG_INVALID, '纠偏停止角必须小于到站验收角')
        if self.accept_yaw_rad >= self.max_correction_yaw_rad:
            raise OrdinaryStopError(
                FAIL_CONFIG_INVALID, '到站验收角必须小于最大纠偏角')
        if self.correction_min_rad_s > self.correction_max_rad_s:
            raise OrdinaryStopError(
                FAIL_CONFIG_INVALID, '最小角速度不能大于最大角速度')
        if self.departure_tolerance_rad > self.accept_yaw_rad:
            raise OrdinaryStopError(
                FAIL_CONFIG_INVALID, '出发对准角不能大于到站验收角')
        if self.departure_map_yaw_pause_rad > self.max_correction_yaw_rad:
            raise OrdinaryStopError(
                FAIL_CONFIG_INVALID, '旋转定位暂停角不能大于定位修正允许角')
        return self

    @classmethod
    def from_dict(cls, data):
        if data is None:
            return cls()
        if not isinstance(data, dict):
            raise OrdinaryStopError(
                FAIL_CONFIG_INVALID, 'stop_params 必须是对象')
        known = {item.name for item in _fields_of(cls)}
        unknown = sorted(set(data) - known)
        if unknown:
            raise OrdinaryStopError(
                FAIL_CONFIG_INVALID,
                'stop_params 包含未知字段: ' + ', '.join(unknown))
        values = {}
        for item in _fields_of(cls):
            if item.name not in data:
                continue
            value = data[item.name]
            if item.name in ('quiet_min_odom_stamps', 'stable_min_pose_stamps',
                             'stable_min_odom_stamps', 'correction_entries',
                             'departure_min_pose_stamps'):
                if isinstance(value, bool) or not isinstance(value, int):
                    raise OrdinaryStopError(
                        FAIL_CONFIG_INVALID,
                        f'stop_params.{item.name} 必须是整数')
                values[item.name] = value
            else:
                if not _finite(value):
                    raise OrdinaryStopError(
                        FAIL_CONFIG_INVALID,
                        f'stop_params.{item.name} 必须是有限数值')
                values[item.name] = float(value)
        return cls(**values).validate()


def _fields_of(cls_or_instance):
    """Dataclass fields without importing ``fields`` at module top for typing."""

    from dataclasses import fields
    return fields(cls_or_instance)


# ----------------------------------------------------------------------
# V2 on-site configuration
# ----------------------------------------------------------------------
@dataclass(frozen=True)
class LineStopConfig:
    """Parsed ``schema_version=2`` site file for ``nav_line_stop_v2``.

    The file is grouped exactly like plan section 6.4 (identity, guidance,
    stop, measurements, permissions, evidence).  Unmeasured numbers stay
    ``None`` and make ``site_ready`` false; nothing here substitutes a default
    for a measurement.
    """

    enabled: bool
    config_id: str
    contract_version: str
    map_id: str
    map_revision: int
    graph_revision: int
    implementation_id: Optional[str]
    guidance: object
    stop: LineStopParams
    measurements: dict
    ordinary_node_ids: tuple = ()
    spin_node_ids: tuple = ()
    evidence: dict = field(default_factory=dict)
    #: Plan 52 R1: the declared conservative override (parsed ``control_binding``)
    #: and the resolved control numbers that every consumer must use.
    control_binding: dict = field(default_factory=dict)
    effective: dict = field(default_factory=dict)
    backup_checkpoint_id: Optional[str] = None
    source_path: str = ''
    schema_version: int = SCHEMA_VERSION_V2
    allow_graph_stops: bool = False

    # -- serialization -------------------------------------------------
    def to_dict(self):
        return {
            'schema_version': int(self.schema_version),
            'execution_profile': EXECUTION_PROFILE_NAV_LINE_STOP_V2,
            'enabled': bool(self.enabled),
            'config_id': self.config_id,
            'identity': {
                'contract_version': self.contract_version,
                'map_id': self.map_id,
                'map_revision': int(self.map_revision),
                'graph_revision': int(self.graph_revision),
                'implementation_id': self.implementation_id,
            },
            'guidance_params': self.guidance.to_dict(),
            'stop_params': self.stop.to_dict(),
            'site_measurements': dict(self.measurements),
            'control_binding': dict(self.control_binding),
            'permissions': {
                'ordinary_node_ids': list(self.ordinary_node_ids),
                'spin_node_ids': list(self.spin_node_ids),
                **({'allow_graph_stops': True} if self.allow_graph_stops else {}),
            },
            'evidence': dict(self.evidence),
            'backup_checkpoint_id': self.backup_checkpoint_id,
        }

    def config_hash(self):
        return _canonical_hash({
            'policy': POLICY_INCOMING_HEADING_V2,
            'guidance_policy': GUIDANCE_POLICY_LINE_CAPTURE_V1,
            'contract_version': self.contract_version,
            'config': self.to_dict(),
        })

    def to_snapshot(self):
        """Frozen, self-describing snapshot: no file path, no live re-read.

        The identity fields are hoisted to the top level *and* kept inside
        ``identity``: the executor compares them directly, and a reader must not
        have to know which of the two shapes a given snapshot uses.
        """

        data = self.to_dict()
        data.pop('enabled', None)
        data['policy'] = POLICY_INCOMING_HEADING_V2
        data['guidance_policy'] = GUIDANCE_POLICY_LINE_CAPTURE_V1
        data['arrival_policy'] = POLICY_INCOMING_HEADING_V2
        data['contract_version'] = self.contract_version
        data['config_hash'] = self.config_hash()
        data['implementation_id'] = self.implementation_id
        data['config_id'] = self.config_id
        data['map_id'] = self.map_id
        data['map_revision'] = int(self.map_revision)
        data['graph_revision'] = int(self.graph_revision)
        data['source'] = 'site_config'
        # Plan 52 R1: the snapshot carries the *resolved* control numbers next to
        # the file's candidates, so "which braking envelope did this mission
        # actually use" is answerable from the frozen row alone.
        data['effective_control'] = dict(self.effective)
        data['reference_point_offset_m'] = list(
            reference_offset(self.measurements) or (0.0, 0.0, 0.0))
        return data

    # -- readiness -----------------------------------------------------
    def geometry_blockers(self):
        """Geometric consistency of the measured body (plan 52 R1).

        These fields used to be "present or absent" only; a configured site
        could declare a rotation envelope smaller than the robot plus its
        clearance and still be reported ready.  The check is deliberately about
        internal consistency, not a substitute for the on-site measurement.
        """

        reasons = []
        radius = self.measurements.get('robot_radius_m')
        margin = self.measurements.get('clearance_margin_m')
        envelope = self.measurements.get('spin_envelope_radius_m')
        if _finite(radius, margin, envelope):
            minimum = float(radius) + float(margin)
            if float(envelope) < minimum - 1e-9:
                reasons.append((
                    FAIL_CONFIG_INVALID,
                    f'旋转包络半径 {float(envelope):.3f} m 小于'
                    f' 车体半径+净空 {minimum:.3f} m，现场参数自相矛盾'))
        offset = self.measurements.get('reference_point_offset_m')
        if offset is not None:
            if (not isinstance(offset, (list, tuple)) or len(offset) != 3
                    or not _finite(*offset)):
                reasons.append((FAIL_CONFIG_INVALID,
                                '参考点变换必须是 [x, y, yaw] 三个有限数值'))
            elif (abs(float(offset[0])) > 0.5 or abs(float(offset[1])) > 0.5):
                reasons.append((
                    FAIL_CONFIG_INVALID,
                    f'参考点偏移 {list(offset)[:2]} m 超出 0.5 m，'
                    '请确认使用的是同一底盘参考点'))
        return reasons

    def blockers(self, allow_test_evidence=False):
        """Every reason ``site_ready`` is false, as stable ``(code, text)``.

        ``allow_test_evidence`` exists for exactly one caller: the isolated
        application instance used by the browser acceptance test, whose evidence
        is a closed-loop fixture.  It is off by default, and the capability block
        still reports ``test_only_evidence: true`` so nobody can mistake that
        instance for a production-ready site.
        """

        reasons = []
        if not self.enabled:
            reasons.append((FAIL_CONFIG_INVALID,
                            'V2 配置未启用（enabled=false）'))
        if not self.ordinary_node_ids and not self.allow_graph_stops:
            reasons.append((FAIL_CONFIG_INVALID, '普通节点清单为空'))
        if not self.spin_node_ids and not self.allow_graph_stops:
            reasons.append((FAIL_CONFIG_INVALID, '转动净空节点清单为空'))
        missing = [key for key in _REQUIRED_MEASUREMENTS
                   if self.measurements.get(key) in (None, '')]
        if missing:
            reasons.append((
                FAIL_BRAKING_UNVERIFIED,
                '缺少现场实测参数: ' + ', '.join(missing)
                + '（不允许用候选默认值冒充实测）'))
        for key in ('robot_radius_m', 'clearance_margin_m',
                    'tau_bound_s', 'a_brake_min_m_s2',
                    'spin_envelope_radius_m'):
            value = self.measurements.get(key)
            if value in (None, ''):
                continue
            if not _finite(value) or float(value) < 0.0:
                reasons.append((FAIL_CONFIG_INVALID,
                                f'现场参数 {key} 无效: {value!r}'))
            elif key != 'clearance_margin_m' and float(value) <= 0.0:
                reasons.append((FAIL_BRAKING_UNVERIFIED,
                                f'现场参数 {key} 必须大于 0'))
        evidence = self.evidence or {}
        if not evidence.get('id') or not evidence.get('method'):
            reasons.append((FAIL_BRAKING_UNVERIFIED,
                            '缺少测量证据（evidence.id / method）'))
        if evidence.get('test_only') is True and not allow_test_evidence:
            reasons.append((FAIL_BRAKING_UNVERIFIED,
                            '证据是 test-only 夹具，不能用于生产准入'))
        missing_evidence = [key for key in ('recorded_at', 'recorded_by')
                            if not evidence.get(key)]
        if missing_evidence:
            reasons.append((FAIL_BRAKING_UNVERIFIED,
                            '证据缺少字段: ' + ', '.join(missing_evidence)))
        reasons.extend(self.geometry_blockers())
        if (self.effective or {}).get('bound') and not (
                self.effective or {}).get('conservative'):
            reasons.append((
                FAIL_BRAKING_UNVERIFIED,
                '有效控制参数没有采用实测制动数据（不保守），拒绝准入'))
        return reasons

    def ready(self, allow_test_evidence=False):
        reasons = self.blockers(allow_test_evidence=allow_test_evidence)
        if reasons:
            code, message = reasons[0]
            return False, code, message
        return True, '', ''

    def site_ready(self, allow_test_evidence=False):
        return self.ready(allow_test_evidence=allow_test_evidence)[0]

    @property
    def guidance_params(self):
        return self.guidance

    @property
    def stop_params(self):
        return self.stop

    def readiness(self, allow_test_evidence=False):
        reasons = self.blockers(allow_test_evidence=allow_test_evidence)
        ready = not reasons
        return {
            'configured': True,
            'enabled': bool(self.enabled),
            'ready': bool(ready),
            'site_ready': bool(ready),
            'test_only_evidence': bool((self.evidence or {}).get('test_only')),
            'reason_code': ('' if ready else reasons[0][0]),
            'message': ('' if ready else reasons[0][1]),
            'blockers': [{'code': code, 'message': message}
                         for code, message in reasons],
            'config_id': self.config_id,
            'config_hash': self.config_hash(),
            'policy': POLICY_INCOMING_HEADING_V2,
            'guidance_policy': GUIDANCE_POLICY_LINE_CAPTURE_V1,
            'contract_version': self.contract_version,
            'implementation_id': self.implementation_id,
            'map_id': self.map_id,
            'map_revision': self.map_revision,
            'graph_revision': self.graph_revision,
            'ordinary_node_ids': list(self.ordinary_node_ids),
            'spin_node_ids': list(self.spin_node_ids),
            'backup_checkpoint_id': self.backup_checkpoint_id,
            'evidence_id': (self.evidence or {}).get('id'),
            # Plan 52 R1: the control numbers and where they came from.
            'effective_control': dict(self.effective),
            'control_binding': dict(self.control_binding),
            'reference_point_offset_m': list(
                reference_offset(self.measurements) or (0.0, 0.0, 0.0)),
        }

    def allows_ordinary_node(self, node_id):
        return node_id in self.ordinary_node_ids or self.allow_graph_stops

    def allows_spin_node(self, node_id):
        return node_id in self.spin_node_ids or self.allow_graph_stops

    def node_spin_allowed(self, node_id):
        return bool(self.enabled and self.allows_spin_node(node_id))


def _optional_number(data, key):
    value = data.get(key)
    if value is None:
        return None
    if not _finite(value):
        raise OrdinaryStopError(
            FAIL_CONFIG_INVALID, f'{key} 必须是非负有限数值或 null')
    return float(value)


def _parse_control_binding(data):
    """The optional ``control_binding`` block: a conservative override only."""

    binding = data.get('control_binding')
    if binding is None:
        return {'tau_bound_s': None, 'a_brake_min_m_s2': None}
    if not isinstance(binding, dict):
        raise OrdinaryStopError(
            FAIL_CONFIG_INVALID, 'control_binding 必须是对象（未覆盖时写 null）')
    unknown = sorted(set(binding) - set(_BINDING_KEYS))
    if unknown:
        raise OrdinaryStopError(
            FAIL_CONFIG_INVALID,
            'control_binding 包含未知字段: ' + ', '.join(unknown))
    parsed = {}
    for key in _BINDING_KEYS:
        value = _optional_number(binding, key)
        if value is not None and value <= 0.0:
            raise OrdinaryStopError(
                FAIL_CONFIG_INVALID,
                f'control_binding.{key} 必须大于 0 或 null')
        parsed[key] = value
    return parsed


def _optional_text(data, key):
    value = data.get(key)
    if value is None:
        return None
    if not isinstance(value, str):
        raise OrdinaryStopError(FAIL_CONFIG_INVALID, f'{key} 必须是字符串或 null')
    text = value.strip()
    return text or None


def line_stop_config_from_dict(data, source_path=''):
    """Validate one ``schema_version=2`` file.  Unknown keys are refused."""

    if not isinstance(data, dict):
        raise OrdinaryStopError(FAIL_CONFIG_INVALID, '配置必须是 JSON 对象')
    unknown = sorted(set(data) - _V2_KEYS)
    if unknown:
        raise OrdinaryStopError(
            FAIL_CONFIG_INVALID, f'配置包含未知字段: {", ".join(unknown)}')
    if data.get('schema_version') != SCHEMA_VERSION_V2:
        raise OrdinaryStopError(
            FAIL_CONFIG_INVALID,
            f'V2 配置 schema_version 必须为 {SCHEMA_VERSION_V2}')
    profile = data.get('execution_profile')
    if profile is not None:
        expanded = expand_execution_profile(profile)
        if expanded is None or (expanded['execution_profile']
                                != EXECUTION_PROFILE_NAV_LINE_STOP_V2):
            raise OrdinaryStopError(
                FAIL_PROFILE_UNSUPPORTED,
                'V2 配置的 execution_profile 必须是 '
                + EXECUTION_PROFILE_NAV_LINE_STOP_V2)
    enabled = data.get('enabled')
    if not isinstance(enabled, bool):
        raise OrdinaryStopError(FAIL_CONFIG_INVALID, 'enabled 必须是布尔值')
    identity = data.get('identity')
    if not isinstance(identity, dict):
        raise OrdinaryStopError(FAIL_CONFIG_INVALID, 'identity 必须是对象')
    unknown_identity = sorted(set(identity) - _IDENTITY_KEYS)
    if unknown_identity:
        raise OrdinaryStopError(
            FAIL_CONFIG_INVALID,
            'identity 包含未知字段: ' + ', '.join(unknown_identity))
    measurements = data.get('site_measurements')
    if not isinstance(measurements, dict):
        raise OrdinaryStopError(
            FAIL_CONFIG_INVALID,
            'site_measurements 必须是对象（未测量字段写 null）')
    unknown_measurements = sorted(set(measurements) - _MEASUREMENT_KEYS)
    if unknown_measurements:
        raise OrdinaryStopError(
            FAIL_CONFIG_INVALID,
            'site_measurements 包含未知字段: '
            + ', '.join(unknown_measurements))
    parsed_measurements = {}
    for key in sorted(_MEASUREMENT_KEYS):
        if key in ('reference_point_id', 'measured_at', 'measured_by'):
            parsed_measurements[key] = _optional_text(measurements, key)
        elif key == 'reference_point_offset_m':
            value = measurements.get(key)
            if value is None:
                parsed_measurements[key] = None
            else:
                if (not isinstance(value, (list, tuple)) or len(value) != 3
                        or not _finite(*value)):
                    raise OrdinaryStopError(
                        FAIL_CONFIG_INVALID,
                        'reference_point_offset_m 必须是 [x, y, yaw] 三个有限数值'
                        '或 null')
                parsed_measurements[key] = [float(item) for item in value]
        else:
            parsed_measurements[key] = _optional_number(measurements, key)
    evidence = data.get('evidence') or {}
    if not isinstance(evidence, dict):
        raise OrdinaryStopError(FAIL_CONFIG_INVALID, 'evidence 必须是对象')
    unknown_evidence = sorted(set(evidence) - _EVIDENCE_KEYS)
    if unknown_evidence:
        raise OrdinaryStopError(
            FAIL_CONFIG_INVALID,
            'evidence 包含未知字段: ' + ', '.join(unknown_evidence))
    if not isinstance(evidence.get('test_only', False), bool):
        raise OrdinaryStopError(
            FAIL_CONFIG_INVALID, 'evidence.test_only 必须是布尔值')
    permissions = data.get('permissions')
    if not isinstance(permissions, dict):
        raise OrdinaryStopError(
            FAIL_CONFIG_INVALID, 'permissions 必须是对象')
    unknown_permissions = sorted(
        set(permissions) - {'ordinary_node_ids', 'spin_node_ids',
                            'allow_graph_stops'})
    if unknown_permissions:
        raise OrdinaryStopError(
            FAIL_CONFIG_INVALID,
            'permissions 包含未知字段: ' + ', '.join(unknown_permissions))
    ordinary_nodes = _node_list(permissions, 'ordinary_node_ids')
    spin_nodes = _node_list(permissions, 'spin_node_ids')
    allow_graph_stops = permissions.get('allow_graph_stops', False)
    if (not isinstance(allow_graph_stops, bool)
            or (allow_graph_stops and not evidence.get('test_only'))):
        raise OrdinaryStopError(
            FAIL_CONFIG_INVALID, 'allow_graph_stops 仅允许在测试配置中启用')
    binding = _parse_control_binding(data)
    guidance_data = data.get('guidance_params')
    stop_data = data.get('stop_params')
    if not isinstance(guidance_data, dict):
        raise OrdinaryStopError(
            FAIL_CONFIG_INVALID,
            'guidance_params 必须是对象（模板提供全部字段）')
    if not isinstance(stop_data, dict):
        raise OrdinaryStopError(
            FAIL_CONFIG_INVALID, 'stop_params 必须是对象（模板提供全部字段）')
    try:
        from simple_follower_ros2.path_guidance import GuidanceParams
        guidance = GuidanceParams.from_dict(guidance_data).validate()
    except ValueError as error:
        raise OrdinaryStopError(
            FAIL_CONFIG_INVALID, f'引导参数无效: {error}') from error
    # Plan 52 R1: one binding point.  From here on ``guidance`` already carries
    # the measured (or conservatively overridden) tau/deceleration, so preview,
    # short-edge check, snapshot, controller and export cannot disagree.
    guidance, effective = effective_control_parameters(
        parsed_measurements, guidance, binding)
    stop = LineStopParams.from_dict(stop_data)
    contract = normalize_contract_version(
        identity.get('contract_version'), required=True)
    config = LineStopConfig(
        enabled=enabled,
        config_id=_clean_id(_require_str(data, 'config_id'), 'config_id'),
        contract_version=contract,
        map_id=_require_str(identity, 'map_id'),
        map_revision=_require_int(identity, 'map_revision'),
        graph_revision=_require_int(identity, 'graph_revision'),
        implementation_id=_optional_text(identity, 'implementation_id'),
        guidance=guidance,
        stop=stop,
        measurements=parsed_measurements,
        ordinary_node_ids=ordinary_nodes,
        spin_node_ids=spin_nodes,
        allow_graph_stops=allow_graph_stops,
        evidence={key: evidence.get(key) for key in sorted(evidence)},
        control_binding=binding,
        effective=effective,
        backup_checkpoint_id=_optional_text(data, 'backup_checkpoint_id'),
        source_path=str(source_path or ''),
    )
    if config.enabled:
        missing = [node for node in config.ordinary_node_ids
                   if node not in config.spin_node_ids]
        if missing:
            raise OrdinaryStopError(
                FAIL_CONFIG_INVALID,
                '普通节点缺少转动许可: ' + ', '.join(missing))
    return config


CAPTURE_CROSS_MIN_M = 0.01
# Keep the operator control strictly below the terminal lateral boundary, with
# a fixed ceiling so this interface cannot consume the entire terminal margin.
CAPTURE_CROSS_MAX_M = 0.04


def _capture_cross_status(config, *, editable=True, reason=''):
    if not isinstance(config, LineStopConfig):
        return {
            'configured': config is not None,
            'editable': False,
            'value_m': None,
            'min_m': CAPTURE_CROSS_MIN_M,
            'max_m': None,
            'terminal_cross_m': None,
            'config_id': getattr(config, 'config_id', None),
            'config_hash': (config.config_hash()
                            if hasattr(config, 'config_hash') else None),
            'reason': reason or '当前配置不是路径引导 V2 配置',
        }
    terminal_reserve = max(0.005, config.guidance.lateral_reserve_m)
    max_value = min(CAPTURE_CROSS_MAX_M,
                    config.guidance.terminal_cross_m - terminal_reserve)
    ready = bool(editable and config.enabled
                 and max_value >= CAPTURE_CROSS_MIN_M)
    return {
        'configured': True,
        'editable': ready,
        'value_m': config.guidance.capture_cross_m,
        'min_m': CAPTURE_CROSS_MIN_M,
        'max_m': round(max_value, 9),
        'terminal_cross_m': config.guidance.terminal_cross_m,
        'config_id': config.config_id,
        'config_hash': config.config_hash(),
        'reason': reason or ('' if ready else
                             '配置未启用或可调范围无效'),
    }


def capture_cross_threshold_status(path=None):
    """Return the live coarse-navigation capture threshold and editability."""

    try:
        config = load_config(path=path)
    except OrdinaryStopError as error:
        return _capture_cross_status(None, editable=False,
                                     reason=error.message)
    if config is None:
        return _capture_cross_status(None, editable=False,
                                     reason='未配置粗导航现场参数文件')
    if not isinstance(config, LineStopConfig):
        return _capture_cross_status(
            config, editable=False,
            reason='粗导航门限仅适用于路径引导 V2 配置')
    return _capture_cross_status(
        config, editable=config.enabled,
        reason='' if config.enabled else '粗导航配置未启用')


def update_capture_cross_threshold(value, path=None, expected_hash=None):
    """Atomically update the live V2 capture threshold after full validation.

    Replacing the config file changes its canonical hash. The station controller
    observes that replacement and rejects snapshots frozen against old values.
    Callers must gate this operation while the vehicle and task queue are idle.
    """

    if not _finite(value):
        raise OrdinaryStopError(
            FAIL_CONFIG_INVALID, 'capture_cross_m 必须是有限数值')
    requested = float(value)
    raw_path = path if path is not None else os.environ.get(CONFIG_ENV, '')
    raw_path = str(raw_path or '').strip()
    if not raw_path or not os.path.isabs(os.path.expanduser(raw_path)):
        raise OrdinaryStopError(
            FAIL_CONFIG_INVALID, f'{CONFIG_ENV} 必须是已配置的绝对路径')

    config = load_config(path=raw_path)
    if not isinstance(config, LineStopConfig) or not config.enabled:
        raise OrdinaryStopError(
            FAIL_CONFIG_INVALID, '粗导航配置缺失、未启用或不是路径引导 V2')
    if expected_hash is not None and config.config_hash() != str(expected_hash):
        raise OrdinaryStopError(
            FAIL_CONFIG_STALE,
            '粗导航配置已变化，请刷新门限后再保存')
    terminal_reserve = max(0.005, config.guidance.lateral_reserve_m)
    upper = min(CAPTURE_CROSS_MAX_M,
                config.guidance.terminal_cross_m - terminal_reserve)
    if requested < CAPTURE_CROSS_MIN_M or requested > upper:
        raise OrdinaryStopError(
            FAIL_CONFIG_INVALID,
            f'capture_cross_m 必须在 {CAPTURE_CROSS_MIN_M:.3f} 至 '
            f'{upper:.3f} m 之间')

    config_path = config.source_path
    try:
        with open(config_path, 'rb') as handle:
            original_bytes = handle.read()
        data = json.loads(original_bytes.decode('utf-8'))
        data['guidance_params']['capture_cross_m'] = round(requested, 9)
        updated = line_stop_config_from_dict(data, source_path=config_path)
        encoded = (json.dumps(data, ensure_ascii=False, indent=2,
                              allow_nan=False) + '\n').encode('utf-8')
        with open(config_path, 'rb') as handle:
            current_bytes = handle.read()
        if current_bytes != original_bytes:
            raise OrdinaryStopError(
                FAIL_CONFIG_STALE,
                '粗导航配置已被其他操作修改，请重新读取后再保存')
        file_mode = stat.S_IMODE(os.stat(config_path).st_mode)
        temp_path = None
        try:
            with tempfile.NamedTemporaryFile(
                    mode='wb', dir=os.path.dirname(config_path),
                    prefix='.capture-cross-', suffix='.tmp',
                    delete=False) as handle:
                temp_path = handle.name
                handle.write(encoded)
                handle.flush()
                os.fsync(handle.fileno())
            os.chmod(temp_path, file_mode)
            # Re-check immediately before replace to avoid overwriting a newer
            # operator edit made while the replacement file was being written.
            with open(config_path, 'rb') as handle:
                latest_bytes = handle.read()
            if latest_bytes != original_bytes:
                raise OrdinaryStopError(
                    FAIL_CONFIG_STALE,
                    '粗导航配置已被其他操作修改，请重新读取后再保存')
            os.replace(temp_path, config_path)
            temp_path = None
        finally:
            if temp_path is not None:
                try:
                    os.unlink(temp_path)
                except OSError:
                    pass
    except OrdinaryStopError:
        raise
    except (OSError, UnicodeDecodeError, json.JSONDecodeError, KeyError,
            TypeError, AttributeError) as error:
        raise OrdinaryStopError(
            FAIL_CONFIG_INVALID, f'写入粗导航门限失败: {error}') from error

    return _capture_cross_status(updated)


def line_stop_software_readiness(implementation_id=None,
                                 supported_contracts=None,
                                 missing_files=None):
    """``software_ready``: is this build able to run the profile at all?

    Deliberately independent of the site file: "the code is wired" and "the
    site is measured" are two different claims (plan section 3.1) and the page
    must show them separately.

    ``missing_files`` is plan 52 R6: an incomplete release (a required runtime or
    web file absent) is not "software ready", however well the rest imports.
    """

    blockers = []
    try:
        from simple_follower_ros2 import line_capture_pilot  # noqa: F401
    except Exception as error:  # noqa: BLE001 - reported, not raised
        blockers.append({'code': FAIL_PROFILE_UNSUPPORTED,
                         'message': f'路径引导控制器不可导入: {error}'})
    missing = [str(name) for name in (missing_files or ()) if name]
    if missing:
        blockers.append({
            'code': FAIL_IMPLEMENTATION_INCOMPLETE,
            'message': '运行文件缺失，发布不完整: ' + ', '.join(sorted(missing)),
        })
    return {
        'software_ready': not blockers,
        'blockers': blockers,
        'supported_contracts': list(supported_contracts
                                    or SUPPORTED_CONTRACTS),
        'implementation_id': implementation_id,
        'missing_files': missing,
        'guidance_policy': GUIDANCE_POLICY_LINE_CAPTURE_V1,
        'arrival_policy': POLICY_INCOMING_HEADING_V2,
        'execution_profile': EXECUTION_PROFILE_NAV_LINE_STOP_V2,
    }


# ----------------------------------------------------------------------
# V2 route/snapshot validation
# ----------------------------------------------------------------------
def validate_line_route(config, *, map_id, map_revision, graph_revision,
                        node_ids, node_facts, points=None,
                        allow_test_evidence=False):
    """Refuse a V2 route that the site has not approved or that is too short."""

    if config is None:
        raise OrdinaryStopError(
            FAIL_CONFIG_INVALID, '未配置 V2 普通节点停车许可')
    ready, code, message = config.ready(
        allow_test_evidence=allow_test_evidence)
    if not ready:
        raise OrdinaryStopError(code, message)
    if (str(map_id) != config.map_id
            or int(map_revision) != config.map_revision
            or int(graph_revision) != config.graph_revision):
        raise OrdinaryStopError(
            FAIL_CONFIG_STALE,
            '配置绑定的地图/图版本与当前活动图不一致，请重新核查并更新配置')
    if len(node_ids) < 2:
        raise OrdinaryStopError(
            FAIL_POLICY_UNSUPPORTED, 'V2 路线至少需要起点和终点两个节点')
    facts = {str(item['id']): item for item in node_facts}
    for position, node_id in enumerate(node_ids):
        fact = facts.get(str(node_id))
        if fact is None:
            raise OrdinaryStopError(
                FAIL_CONFIG_STALE, f'节点 {node_id} 不在当前图中')
        # The start anchor is not an arrival point (it has no confirmed stop),
        # but the departure rotation happens at it, so it needs spin clearance.
        is_stop = position > 0
        if is_stop and not config.allows_ordinary_node(str(node_id)):
            raise OrdinaryStopError(
                FAIL_TURN_NOT_ALLOWED,
                f'节点 {node_id} 未列入已确认的普通停车节点清单')
        if not config.allows_spin_node(str(node_id)):
            raise OrdinaryStopError(
                FAIL_TURN_NOT_ALLOWED, f'节点 {node_id} 未核查原地转动净空')
        if fact.get('approach_yaw') is not None:
            raise OrdinaryStopError(
                FAIL_FIXED_YAW_CONFLICT,
                f'节点 {node_id} 配置了固定终点朝向，与按驶入方向停车冲突')
        # See validate_route: a dock node's visual intent is its profile.
        if (str(fact.get('dock_mode') or '') == 'aruco'
                and str(fact.get('kind') or '') != 'dock'):
            raise OrdinaryStopError(
                FAIL_FIXED_YAW_CONFLICT,
                f'节点 {node_id} 使用视觉精停，与普通节点停车策略冲突')
    if points:
        _check_segment_lengths(points, config)
    return True


def straight_through(previous, point, following):
    # Only merge adjacent edges on the same axis and in the same direction.
    before = incoming_yaw((previous.x, previous.y), (point.x, point.y))
    after = incoming_yaw((point.x, point.y), (following.x, following.y))
    if before is None or after is None:
        return False
    angle = math.atan2(math.sin(before - after), math.cos(before - after))
    return abs(angle) <= 1e-6


def _check_segment_lengths(points, config):
    """Preview-time capability check: ``SEGMENT_TOO_SHORT`` before motion."""

    from simple_follower_ros2.path_guidance import segment_capability
    params = config.guidance
    reports = []
    start = points[0]
    for goal in points[1:]:
        if getattr(goal, 'stop_role', None) == ROLE_PASS_THROUGH:
            continue
        length = math.hypot(goal.x - start.x, goal.y - start.y)
        report = segment_capability(
            length, params, v_enter=params.approach_v_max)
        report['from_node'] = getattr(start, 'node_id', None)
        report['to_node'] = getattr(goal, 'node_id', None)
        reports.append(report)
        if not report['ok']:
            raise OrdinaryStopError(
                FAIL_SEGMENT_TOO_SHORT,
                f'边 {report["from_node"]}->{report["to_node"]} 长度'
                f' {length:.3f} m 不足以完成捕获与制动'
                f'（需要 {report["needed_short_m"]:.3f} m）')
        start = goal
    return reports


def bind_line_stop_config(config, map_id, map_revision, graph_revision,
                          implementation_id, allow_test_evidence=False):
    """Bind an opted-in test config to a route without rewriting site evidence.

    The source hash preserves live revocation/parameter checks. Measured site
    configs keep their original identity and must be renewed explicitly.
    """
    if (not isinstance(config, LineStopConfig) or not allow_test_evidence
            or not config.evidence.get('test_only')):
        return config
    if config.evidence.get('runtime_binding'):
        return config
    from dataclasses import replace
    evidence = dict(config.evidence)
    evidence['runtime_binding'] = {
        'mode': 'test_route',
        'source_config_hash': config.config_hash(),
        'source_identity': config.to_dict()['identity'],
    }
    return replace(config, map_id=str(map_id), map_revision=int(map_revision),
                   graph_revision=int(graph_revision),
                   implementation_id=implementation_id, evidence=evidence)


def validate_line_snapshot(snapshot, points, node_ids, config,
                           implementation_id=None,
                           allow_test_evidence=False, execution_profile=None):
    """Re-check a frozen V2 route at execution time.

    Checks contract/profile/policy echo, the config hash, the implementation
    identity and every per-point heading.  It never recomputes a target from
    the *live* graph or from the current pose.
    """

    if not isinstance(snapshot, dict):
        raise OrdinaryStopError(
            FAIL_CONFIG_INVALID, '路线缺少 arrival_config 快照')
    policy = normalize_arrival_policy(snapshot.get('policy')
                                      or snapshot.get('arrival_policy'))
    if policy != POLICY_INCOMING_HEADING_V2:
        raise OrdinaryStopError(
            FAIL_POLICY_UNSUPPORTED,
            '快照不是 incoming_heading_v2，拒绝按 V2 执行')
    if (snapshot.get('guidance_policy')
            != GUIDANCE_POLICY_LINE_CAPTURE_V1):
        raise OrdinaryStopError(
            'GUIDANCE_POLICY_UNSUPPORTED',
            '快照的 guidance_policy 不是 line_capture_v1')
    normalize_contract_version(snapshot.get('contract_version'), required=True)
    if config is None:
        raise OrdinaryStopError(FAIL_CONFIG_INVALID, '板端未配置 V2 许可')
    if (snapshot.get('evidence') or {}).get('runtime_binding'):
        config = bind_line_stop_config(
            config, snapshot.get('map_id'), snapshot.get('map_revision'),
            snapshot.get('graph_revision'), implementation_id,
            allow_test_evidence=allow_test_evidence)
    ready, code, message = config.ready(
        allow_test_evidence=allow_test_evidence)
    if not ready:
        raise OrdinaryStopError(code, message)
    if snapshot.get('config_hash') != config.config_hash():
        raise OrdinaryStopError(
            FAIL_CONFIG_STALE, '路线冻结的配置与当前板端配置不一致')
    if (snapshot.get('config_id') != config.config_id
            or str(snapshot.get('map_id')) != config.map_id
            or snapshot.get('map_revision') != config.map_revision
            or snapshot.get('graph_revision') != config.graph_revision):
        raise OrdinaryStopError(
            FAIL_CONFIG_STALE, '路线快照的地图/图/配置绑定与当前配置不一致')
    expected_impl = implementation_id or config.implementation_id
    frozen_impl = snapshot.get('implementation_id')
    if expected_impl and frozen_impl and frozen_impl != expected_impl:
        raise OrdinaryStopError(
            FAIL_IMPLEMENTATION_MISMATCH,
            '路线冻结的实现版本与当前运行软件不一致，请重新预览创建')
    if len(points) != len(node_ids) or len(points) < 2:
        raise OrdinaryStopError(
            FAIL_CONFIG_INVALID, '路线点数量与节点顺序不一致')
    first = points[0]
    if (getattr(first, 'stop_role', None) != ROLE_START_ANCHOR
            or getattr(first, 'yaw', None) is not None
            or getattr(first, 'yaw_source', None) != YAW_SOURCE_NONE):
        raise OrdinaryStopError(
            FAIL_CONFIG_INVALID, '起点必须只是无朝向锚点')
    for index, point in enumerate(points[1:], start=1):
        node_id = str(node_ids[index])
        if getattr(point, 'node_id', None) != node_id:
            raise OrdinaryStopError(
                FAIL_CONFIG_INVALID, f'第 {index + 1} 点节点顺序与快照不一致')
        role = getattr(point, 'stop_role', None)
        if role == ROLE_PASS_THROUGH:
            if (execution_profile != EXECUTION_PROFILE_NAV_LINE_STOP_V25
                    or index == len(points) - 1
                    or not straight_through(points[index - 1], point, points[index + 1])):
                raise OrdinaryStopError(
                    FAIL_CONFIG_INVALID, f'节点 {node_id} 的连续通过条件无效')
        elif role != ROLE_ORDINARY_STOP:
            raise OrdinaryStopError(
                FAIL_CONFIG_INVALID, f'节点 {node_id} 不是普通停车点')
        if getattr(point, 'yaw_source', None) != YAW_SOURCE_INCOMING:
            raise OrdinaryStopError(
                FAIL_CONFIG_INVALID, f'节点 {node_id} 的朝向来源不是驶入边')
        yaw = getattr(point, 'yaw', None)
        if not _finite(yaw):
            raise OrdinaryStopError(
                FAIL_CONFIG_INVALID, f'节点 {node_id} 缺少冻结的驶入朝向')
        frozen = incoming_yaw(
            (points[index - 1].x, points[index - 1].y), (point.x, point.y))
        if frozen is None:
            raise OrdinaryStopError(
                FAIL_CONFIG_INVALID, f'节点 {node_id} 与上一点重合')
        if abs(math.atan2(math.sin(yaw - frozen), math.cos(yaw - frozen))) > 1e-6:
            raise OrdinaryStopError(
                FAIL_CONFIG_INVALID,
                f'节点 {node_id} 的冻结朝向与冻结坐标不一致')
        if getattr(point, 'spin_allowed', False) is not True:
            raise OrdinaryStopError(
                FAIL_TURN_NOT_ALLOWED, f'节点 {node_id} 缺少原地转动许可')
        if not config.allows_ordinary_node(node_id):
            raise OrdinaryStopError(
                FAIL_TURN_NOT_ALLOWED, f'节点 {node_id} 不在普通停车节点清单')
        if not config.allows_spin_node(node_id):
            raise OrdinaryStopError(
                FAIL_TURN_NOT_ALLOWED, f'节点 {node_id} 未核查转动净空')
    _check_segment_lengths(points, config)
    return True
