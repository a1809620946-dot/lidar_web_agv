"""Motion supervision core: permits, ownership, readiness and stop checks.

This module is pure Python (no ROS imports) so the safety rules can be tested
with injected clocks.  In P1 the ROS bridge is ``motion_policy_node.py``; in
P2 the station control thread will call the same core directly, so both paths
share one implementation and one set of semantics.

Responsibilities, matching ``lidar_web/docs/22_...`` sections 3, 4 and 5:

* one ``ControlLease`` per robot with monotonically increasing generations;
* one ``ActivitySlot`` (mission / calibration / docking debug / teleop);
* ``/motion/imu_policy`` schema v1 and its ack parsing, with strict rejection
  of stale, duplicated or multiply-published messages;
* a freeze handshake the control thread must confirm before the first
  non-zero velocity command;
* a stop confirmation that never reports success without fresh odometry;
* deterministic readiness evaluation returning *all* blockers, not the first.

Nothing here publishes velocity.  It only decides whether something may.
"""

import json
import math
import time
import uuid
from dataclasses import dataclass
from enum import Enum


POLICY_SCHEMA_VERSION = 1
POLICY_TOPIC = '/motion/imu_policy'
ACK_TOPIC = '/imu_bias/policy_ack'
POLICY_RATE_HZ = 5.0
POLICY_TTL_SECONDS = 0.6
ACK_TIMEOUT_SECONDS = 1.0
STOP_HOLD_SECONDS = 0.5
STOP_TIMEOUT_SECONDS = 2.0
STOP_LINEAR_LIMIT = 0.01
STOP_ANGULAR_LIMIT = 0.01


class MotionState(Enum):
    """Authoritative motion state (supersedes the legacy ``state`` string)."""

    IDLE = 'IDLE'
    CALIBRATING = 'CALIBRATING'
    PREPARING = 'PREPARING'
    NAVIGATING = 'NAVIGATING'
    ACQUIRING_TAG = 'ACQUIRING_TAG'
    DOCKING = 'DOCKING'
    DOCKED = 'DOCKED'
    STOPPING = 'STOPPING'
    FAULT = 'FAULT'
    ESTOP = 'ESTOP'


# Legacy station_demo strings -> authoritative state.  The legacy field stays
# readable, but it must never decide control authority again.
LEGACY_STATE_MAP = {
    'IDLE': MotionState.IDLE,
    'COARSE': MotionState.NAVIGATING,
    'FINE': MotionState.DOCKING,
    'DOCKED': MotionState.DOCKED,
    'CANCELING': MotionState.STOPPING,
    'ESTOP': MotionState.ESTOP,
}


class ProtocolError(ValueError):
    """Raised for a malformed or unauthorised supervisor message."""


class LeaseError(RuntimeError):
    """Raised when control authority cannot be taken."""


class SlotError(RuntimeError):
    """Raised when the single activity slot is already taken."""


# ----------------------------------------------------------------------
# Policy / ack wire format (schema v1, std_msgs/String carrying JSON)
# ----------------------------------------------------------------------
@dataclass(frozen=True)
class MotionPolicy:
    session: str
    seq: int
    motion_state: str
    allow_calibrate: bool
    allow_residual: bool
    calibration_request_id: str
    received_at: float

    def to_json(self):
        return json.dumps({
            'schema': POLICY_SCHEMA_VERSION,
            'supervisor_session': self.session,
            'seq': int(self.seq),
            'motion_state': self.motion_state,
            'allow_calibrate': bool(self.allow_calibrate),
            'allow_residual': bool(self.allow_residual),
            'calibration_request_id': self.calibration_request_id or '',
        }, sort_keys=True)

    def fresh(self, now, ttl=POLICY_TTL_SECONDS):
        if not _finite(now) or not _finite(self.received_at):
            return False
        age = float(now) - float(self.received_at)
        return 0.0 <= age <= float(ttl)


def parse_policy(text, now):
    """Parse one ``/motion/imu_policy`` payload; raise :class:`ProtocolError`."""

    payload = _load_object(text)
    _require(payload.get('schema') == POLICY_SCHEMA_VERSION,
             f'policy schema 必须为 {POLICY_SCHEMA_VERSION}')
    session = payload.get('supervisor_session')
    _require(isinstance(session, str) and session,
             'supervisor_session 必须为非空字符串')
    seq = payload.get('seq')
    _require(isinstance(seq, int) and not isinstance(seq, bool) and seq >= 0,
             'seq 必须为非负整数')
    state = payload.get('motion_state')
    _require(isinstance(state, str) and state, 'motion_state 必须为非空字符串')
    allow_calibrate = payload.get('allow_calibrate')
    allow_residual = payload.get('allow_residual')
    _require(isinstance(allow_calibrate, bool), 'allow_calibrate 必须为布尔')
    _require(isinstance(allow_residual, bool), 'allow_residual 必须为布尔')
    request_id = payload.get('calibration_request_id', '')
    _require(isinstance(request_id, str),
             'calibration_request_id 必须为字符串')
    return MotionPolicy(
        session=session,
        seq=seq,
        motion_state=state,
        allow_calibrate=allow_calibrate,
        allow_residual=allow_residual,
        calibration_request_id=request_id,
        received_at=float(now))


@dataclass(frozen=True)
class SupervisorAck:
    session: str
    seq: int
    bias_epoch: int
    frozen: bool
    calibration_request_id: str
    ready: bool
    state: str
    received_at: float
    attempt_request_id: str = ''


def parse_ack(text, now):
    """Parse one ``/imu_bias/policy_ack`` payload."""

    payload = _load_object(text)
    _require(payload.get('schema') == POLICY_SCHEMA_VERSION,
             f'ack schema 必须为 {POLICY_SCHEMA_VERSION}')
    session = payload.get('supervisor_session')
    _require(isinstance(session, str) and session,
             'supervisor_session 必须为非空字符串')
    seq = payload.get('seq')
    _require(isinstance(seq, int) and not isinstance(seq, bool) and seq >= 0,
             'seq 必须为非负整数')
    epoch = payload.get('bias_epoch', 0)
    _require(isinstance(epoch, int) and not isinstance(epoch, bool) and epoch >= 0,
             'bias_epoch 必须为非负整数')
    frozen = payload.get('frozen')
    _require(isinstance(frozen, bool), 'frozen 必须为布尔')
    request_id = payload.get('calibration_request_id', '')
    _require(isinstance(request_id, str),
             'calibration_request_id 必须为字符串')
    ready = payload.get('ready', False)
    _require(isinstance(ready, bool), 'ready 必须为布尔')
    state = payload.get('state', '')
    _require(isinstance(state, str), 'state 必须为字符串')
    attempt_id = payload.get('attempt_request_id', '')
    _require(isinstance(attempt_id, str),
             'attempt_request_id 必须为字符串')
    return SupervisorAck(
        session=session,
        seq=seq,
        bias_epoch=epoch,
        frozen=frozen,
        calibration_request_id=request_id,
        ready=ready,
        state=state,
        received_at=float(now),
        attempt_request_id=attempt_id)


def _load_object(text):
    if isinstance(text, (bytes, bytearray)):
        text = text.decode('utf-8', 'strict')
    if not isinstance(text, str):
        raise ProtocolError('消息必须是 JSON 字符串')
    try:
        payload = json.loads(text)
    except ValueError as error:
        raise ProtocolError(f'JSON 解析失败: {error}') from error
    if not isinstance(payload, dict):
        raise ProtocolError('JSON 顶层必须是对象')
    return payload


def _require(condition, message):
    if not condition:
        raise ProtocolError(message)


def _finite(value):
    if isinstance(value, bool):
        return False
    try:
        return math.isfinite(float(value))
    except (TypeError, ValueError):
        return False


# ----------------------------------------------------------------------
# Received-policy bookkeeping
# ----------------------------------------------------------------------
class PolicyTracker:
    """Validate and hold the newest policy from exactly one publisher.

    Rules (section 5.1): a new session forbids everything until it publishes
    its own allow flags; duplicated or regressing ``seq`` is rejected; more than
    one publisher is a conflict and invalidates the permission immediately.
    """

    def __init__(self, ttl=POLICY_TTL_SECONDS):
        self.ttl = float(ttl)
        self._policy = None
        self._last_seq = None
        self._session = None
        self._fault = ''
        self._publishers = 0

    @property
    def session(self):
        return self._session

    @property
    def fault(self):
        return self._fault

    @property
    def last_seq(self):
        return int(self._last_seq) if self._last_seq is not None else 0

    def note_publishers(self, count):
        """Record ``count_publishers(POLICY_TOPIC)``; >1 is unauthorised."""

        try:
            value = int(count)
        except (TypeError, ValueError):
            value = 0
        self._publishers = max(0, value)
        if value > 1:
            self._policy = None
            self._fault = 'policy_publisher_conflict'
            return False
        if self._fault == 'policy_publisher_conflict' and value <= 1:
            self._fault = ''
        return True

    def observe(self, policy, now):
        """Accept one parsed policy; return True when it became current."""

        if self._publishers > 1:
            self._fault = 'policy_publisher_conflict'
            return False
        if self._session is not None and policy.session != self._session:
            # A new supervisor session invalidates the old permission, but its
            # own messages start a fresh sequence.
            self._last_seq = None
            self._policy = None
        if policy.session != self._session:
            self._session = policy.session
        if self._last_seq is not None and policy.seq <= self._last_seq:
            self._fault = 'policy_seq_regressed'
            return False
        self._last_seq = policy.seq
        self._policy = MotionPolicy(
            session=policy.session,
            seq=policy.seq,
            motion_state=policy.motion_state,
            allow_calibrate=policy.allow_calibrate,
            allow_residual=policy.allow_residual,
            calibration_request_id=policy.calibration_request_id,
            received_at=float(now))
        self._fault = ''
        return True

    def current(self, now):
        policy = self._policy
        if policy is None or not policy.fresh(now, self.ttl):
            return None
        return policy

    def learning_allowed(self, now):
        policy = self.current(now)
        return bool(policy is not None and policy.allow_residual)

    def grant(self, now):
        """Return a :class:`~.imu_bias.CalibrationGrant` or ``None``."""

        policy = self.current(now)
        if policy is None or not policy.allow_calibrate:
            return None
        if not policy.calibration_request_id:
            return None
        from simple_follower_ros2.imu_bias import CalibrationGrant
        return CalibrationGrant(
            request_id=policy.calibration_request_id,
            session=policy.session,
            stationary_confirmed=True,
            issued_at=policy.received_at,
            ttl=self.ttl * 2.0)

    def snapshot(self, now):
        policy = self.current(now)
        return {
            'session': self._session,
            'seq': None if policy is None else policy.seq,
            'fresh': policy is not None,
            'allow_calibrate': bool(policy and policy.allow_calibrate),
            'allow_residual': bool(policy and policy.allow_residual),
            'calibration_request_id': (
                '' if policy is None else policy.calibration_request_id),
            'publishers': self._publishers,
            'fault': self._fault,
        }


# ----------------------------------------------------------------------
# Control authority
# ----------------------------------------------------------------------
class ControlLease:
    """One owner of the robot at a time, with monotonically increasing gens."""

    def __init__(self, clock=None):
        self._clock = clock or time.monotonic
        self._owner = None
        self._generation = 0
        self._client = None
        self._acquired_at = None

    @property
    def generation(self):
        return self._generation

    @property
    def owner(self):
        return self._owner

    def claim(self, owner, client=None, now=None):
        """Take control; return the generation that owns it."""

        if not owner:
            raise LeaseError('owner 不能为空')
        now = self._clock() if now is None else float(now)
        if self._owner is not None:
            if self._owner == owner and self._client == client:
                return self._generation
            raise LeaseError(f'控制权已被 {self._owner} 占用')
        self._owner = str(owner)
        self._client = client
        self._generation += 1
        self._acquired_at = now
        return self._generation

    def release(self, owner=None, generation=None):
        if self._owner is None:
            return False
        if owner is not None and str(owner) != self._owner:
            return False
        if generation is not None and int(generation) != self._generation:
            return False
        self._owner = None
        self._client = None
        self._acquired_at = None
        self._generation += 1
        return True

    def invalidate(self):
        """Cancel every outstanding owner and burn a generation."""

        self._owner = None
        self._client = None
        self._acquired_at = None
        self._generation += 1

    def is_owner(self, owner, generation=None):
        if self._owner is None or str(owner) != self._owner:
            return False
        return generation is None or int(generation) == self._generation

    def snapshot(self, now=None):
        now = self._clock() if now is None else float(now)
        return {
            'owner': self._owner,
            'client': self._client,
            'generation': self._generation,
            'held_seconds': (None if self._acquired_at is None
                             else round(max(0.0, now - self._acquired_at), 2)),
        }


class ActivitySlot:
    """The single activity (mission / calibration / docking / teleop)."""

    def __init__(self, clock=None):
        self._clock = clock or time.monotonic
        self._activity = None

    def claim(self, kind, ident, session=''):
        if not kind or not ident:
            raise SlotError('活动必须带 kind 和 ident')
        if self._activity is not None:
            raise SlotError(
                f'已有活动 {self._activity["kind"]}:{self._activity["ident"]}')
        self._activity = {
            'kind': str(kind),
            'ident': str(ident),
            'session': str(session),
            'claimed_at': float(self._clock()),
        }
        return dict(self._activity)

    def release(self, ident=None):
        if self._activity is None:
            return False
        if ident is not None and str(ident) != self._activity['ident']:
            return False
        self._activity = None
        return True

    def active(self):
        return dict(self._activity) if self._activity is not None else None

    def busy(self):
        return self._activity is not None


# ----------------------------------------------------------------------
# Readiness
# ----------------------------------------------------------------------
@dataclass(frozen=True)
class ReadinessBlocker:
    code: str
    phase: str
    message: str
    action: str
    retryable_without_operator: bool

    def to_dict(self):
        return {
            'code': self.code,
            'phase': self.phase,
            'message': self.message,
            'action': self.action,
            'retryable_without_operator': self.retryable_without_operator,
        }


@dataclass(frozen=True)
class ReadinessRule:
    code: str
    phase: str
    message: str
    action: str
    retryable: bool
    kinds: tuple = ('NAV_ONLY', 'NAV_DOCK', 'DOCK_DEBUG')
    key: str = ''
    # ``blocked_when_true`` inverts the meaning for "bad when set" flags.
    blocked_when_true: bool = False


READINESS_RULES = (
    ReadinessRule('ESTOP', 'PRECHECK', '急停已锁定，请先复位急停', 'RELEASE_ESTOP',
                  False, key='estop', blocked_when_true=True),
    ReadinessRule('CALIBRATION_ACTIVE', 'PRECHECK', 'IMU 校准正在进行，暂不能运动',
                  'WAIT_CALIBRATION', False, key='calibration_active',
                  blocked_when_true=True),
    ReadinessRule('TASK_BUSY', 'PRECHECK', '已有任务或活动占用，请等待或取消',
                  'WAIT_OR_CANCEL', False, key='task_busy',
                  blocked_when_true=True),
    ReadinessRule('CONTROL_SOURCE_CONFLICT', 'PRECHECK',
                  '检测到其他控制来源或 NAV2 正在发速度', 'STOP_OTHER_CONTROL',
                  False, key='control_conflict', blocked_when_true=True),
    ReadinessRule('STOP_NOT_CONFIRMED', 'PRECHECK', '上一动作尚未确认停稳',
                  'WAIT_STOP', False, key='stopping', blocked_when_true=True),
    ReadinessRule('PROCESS_RESTARTED', 'PRECHECK',
                  '服务/节点重启后需要重新确认静止与位姿', 'RECONFIRM',
                  False, key='restart_recovery', blocked_when_true=True),
    ReadinessRule('IMU_NOT_CALIBRATED', 'IMU', '请保持车辆物理静止并执行 IMU 校准',
                  'OPEN_IMU_CALIBRATION', False, key='imu_ready',
                  blocked_when_true=False),
    ReadinessRule('IMU_HEARTBEAT_STALE', 'IMU', 'IMU 去偏心跳过期，请检查去偏节点',
                  'CHECK_IMU_NODE', True, key='imu_heartbeat_fresh'),
    ReadinessRule('IMU_DATA_STALE', 'IMU', '修正后的 IMU 数据断流',
                  'CHECK_IMU_NODE', True, key='imu_data_fresh'),
    ReadinessRule('IMU_FREEZE_ACK_TIMEOUT', 'IMU',
                  '去偏节点未确认偏置冻结，禁止输出速度', 'WAIT_FREEZE_ACK',
                  True, key='freeze_ack'),
    ReadinessRule('POSE_UNCONFIRMED', 'LOCALIZATION',
                  '请先设置当前实际初始位姿并等待定位会话有效',
                  'SET_INITIAL_POSE', False, key='pose_confirmed',
                  kinds=('NAV_ONLY', 'NAV_DOCK')),
    ReadinessRule('STATUS_STALE', 'PRECHECK',
                  '控制状态快照已过期，页面与接单结论不可信', 'WAIT_STATUS', True,
                  key='status_fresh'),
    ReadinessRule('TF_STALE', 'LOCALIZATION', 'map→base 定位链不可用',
                  'CHECK_LOCALIZATION', True, key='tf_fresh',
                  kinds=('NAV_ONLY', 'NAV_DOCK')),
    ReadinessRule('MAP_REVISION_STALE', 'LOCALIZATION', '任务地图/图 revision 与活动地图不一致',
                  'REPLAN_MISSION', False, key='map_current',
                  kinds=('NAV_ONLY', 'NAV_DOCK')),
    ReadinessRule('SCAN_STALE', 'HEALTH', '雷达数据不可用或已过期',
                  'CHECK_LIDAR', True, key='scan_fresh'),
    ReadinessRule('BASE_STALE', 'HEALTH', '底盘里程计不可用',
                  'CHECK_BASE', True, key='base_fresh'),
    ReadinessRule('CONFIG_INVALID', 'HEALTH', '精停/任务配置无效，请重新保存',
                  'FIX_CONFIG', False, key='config_ok', kinds=('NAV_DOCK',)),
    ReadinessRule('DOCK_EXIT_REQUIRED', 'DOCKING',
                  '车辆仍停在工位内，须先退站并重新确认净空',
                  'EXIT_DOCK', False, key='dock_exit_done',
                  kinds=('NAV_ONLY', 'NAV_DOCK')),
    ReadinessRule('DOCKING_NOT_AVAILABLE', 'DOCKING',
                  '自动精停不可用：码头未完成配置绑定或参数复核',
                  'FIX_DOCK_CONFIG', False, key='dock_enabled',
                  kinds=('NAV_DOCK',)),
    ReadinessRule('DOCK_TAG_LOST', 'DOCKING', '没有新鲜的目标标签观测',
                  'PLACE_TAG', True, key='dock_tag_fresh',
                  kinds=('DOCK_DEBUG',)),
    ReadinessRule('DOCK_APPROACH_OUT_OF_ENVELOPE', 'DOCKING',
                  '当前位姿超出已验收的捕获区', 'MANUAL_ALIGN', False,
                  key='dock_envelope_ok', kinds=('DOCK_DEBUG',)),
)


def evaluate_readiness(kind, snapshot):
    """Return *all* blockers for ``kind`` (empty list means ready to start).

    ``snapshot`` is a flat mapping of boolean health facts; missing keys count
    as "not satisfied" so a partially wired caller fails closed.
    """

    if kind not in ('NAV_ONLY', 'NAV_DOCK', 'DOCK_DEBUG'):
        raise ValueError(f'未知任务类型: {kind}')
    blockers = []
    for rule in READINESS_RULES:
        if kind not in rule.kinds:
            continue
        value = snapshot.get(rule.key)
        ok = bool(value)
        if rule.blocked_when_true:
            ok = not ok
        if ok:
            continue
        blockers.append(ReadinessBlocker(
            code=rule.code,
            phase=rule.phase,
            message=rule.message,
            action=rule.action,
            retryable_without_operator=rule.retryable))
    return blockers


# ----------------------------------------------------------------------
# Freeze handshake and stop confirmation
# ----------------------------------------------------------------------
class FreezeHandshake:
    """Require the IMU node to confirm the bias is frozen before moving.

    The control thread sends a policy with learning disabled, notes the ``seq``
    it sent, and waits (up to ``timeout``) for an ack that covers that seq in
    the same session and reports ``frozen=true``.
    """

    def __init__(self, timeout=ACK_TIMEOUT_SECONDS, ttl=POLICY_TTL_SECONDS,
                 clock=None):
        self.timeout = float(timeout)
        self.ttl = float(ttl)
        self._clock = clock or time.monotonic
        self._session = None
        self._requested_seq = None
        self._requested_at = None
        self._ack = None
        self._status = 'IDLE'

    @property
    def status(self):
        return self._status

    @property
    def requested_seq(self):
        return self._requested_seq

    def start(self, session, seq, now=None):
        now = self._clock() if now is None else float(now)
        self._session = str(session)
        self._requested_seq = int(seq)
        self._requested_at = now
        self._status = 'PENDING'
        self._ack = None
        return self._requested_seq

    def observe(self, ack, now=None):
        """Feed an ack; return the current status."""

        now = self._clock() if now is None else float(now)
        if self._requested_seq is None:
            return self._status
        if ack.session != self._session:
            return self._status
        if ack.seq < self._requested_seq:
            return self._status
        if not ack.frozen:
            return self._status
        self._ack = ack
        self._requested_at = now
        self._status = 'CONFIRMED'
        return self._status

    def check(self, now=None):
        now = self._clock() if now is None else float(now)
        if self._status == 'CONFIRMED':
            if self._requested_at is not None and (
                    now - self._requested_at) > self.ttl * 3.0:
                self._status = 'STALE'
            return self._status
        if self._status == 'PENDING':
            if (self._requested_at is not None
                    and now - self._requested_at > self.timeout):
                self._status = 'TIMEOUT'
        return self._status

    def reset(self, reason=''):
        self._status = 'IDLE' if not reason else 'TIMEOUT'
        self._requested_seq = None
        self._ack = None


class CalibrationWatch:
    """Track one calibration request to a real outcome.

    Critical detail found on the vehicle: the IMU node keeps publishing
    ``state=READY`` after a previous success, so "ack says READY" does **not**
    mean *this* request finished.  A request only counts as finished when the
    ack belongs to the same attempt id **and** the bias epoch advanced (or the
    request was explicitly rejected with that attempt id).
    """

    def __init__(self, timeout=180.0):
        self.timeout = float(timeout)
        self.request_id = ''
        self.epoch_before = 0
        self.seq = 0
        self.started_at = None
        self.status = 'IDLE'

    def start(self, request_id, epoch_before, seq, now):
        self.request_id = str(request_id)
        self.epoch_before = int(epoch_before)
        self.seq = int(seq)
        self.started_at = float(now)
        self.status = 'PENDING'
        return self.status

    def observe(self, ack, now=None):
        if self.status != 'PENDING':
            return self.status
        if ack.seq < self.seq:
            return self.status
        if ack.attempt_request_id != self.request_id:
            return self.status
        # A rejection and an epoch bump are mutually exclusive for one attempt,
        # so the rejection is checked first: with no previous ack the epoch
        # baseline is unknown and a stale READY must not masquerade as success.
        if ack.state == 'REJECTED':
            self.status = 'REJECTED'
            return self.status
        if ack.bias_epoch > self.epoch_before:
            self.status = 'READY'
        return self.status

    def check(self, now):
        if (self.status == 'PENDING' and self.started_at is not None
                and float(now) - self.started_at > self.timeout):
            self.status = 'TIMEOUT'
        return self.status

    def reset(self):
        self.status = 'IDLE'
        self.request_id = ''
        self.started_at = None


class StopConfirmation:
    """Prove the robot is stopped before reporting a task finished.

    Zero command alone is not proof: only fresh odometry below the limits for
    ``hold`` seconds counts.  A stale stream is never "confirmed", and a
    timeout is a fault, not a quiet return to idle.
    """

    def __init__(self, linear=STOP_LINEAR_LIMIT, angular=STOP_ANGULAR_LIMIT,
                 hold=STOP_HOLD_SECONDS, timeout=STOP_TIMEOUT_SECONDS,
                 clock=None):
        self.linear = abs(float(linear))
        self.angular = abs(float(angular))
        self.hold = float(hold)
        self.timeout = float(timeout)
        self._clock = clock or time.monotonic
        self._started = None
        self._still_since = None
        self._status = 'IDLE'

    @property
    def status(self):
        return self._status

    def begin(self, now=None):
        now = self._clock() if now is None else float(now)
        self._started = now
        self._still_since = None
        self._status = 'STOPPING'
        return self._status

    def feed(self, now, vx, vy, wz, odom_fresh=True):
        if self._status != 'STOPPING':
            return self._status
        if not (odom_fresh and _finite(vx) and _finite(vy) and _finite(wz)):
            self._still_since = None
            return self.check(now)
        if (abs(vx) <= self.linear and abs(vy) <= self.linear
                and abs(wz) <= self.angular):
            if self._still_since is None:
                self._still_since = float(now)
            if float(now) - self._still_since >= self.hold:
                self._status = 'CONFIRMED'
        else:
            self._still_since = None
        return self.check(now)

    def check(self, now=None):
        now = self._clock() if now is None else float(now)
        if self._status == 'STOPPING' and self._started is not None:
            if now - self._started > self.timeout:
                self._status = 'FAULT'
        return self._status

    def reset(self):
        self._started = None
        self._still_since = None
        self._status = 'IDLE'


def parked_learning_blockers(
        state, stop_confirmed, stop_in_progress=False, pending_start=False,
        mission_active=False, route_active=False, goal_active=False,
        docking_active=False, teleop_claimed=False, odom_fresh=False,
        odom_quiet=False):
    """Reasons why a ``DOCKED`` controller may *not* learn the gyro residual.

    Plan 63 A (2026-11-05): after a mission ends the controller parks in
    ``DOCKED``, but the automatic residual learning only accepted ``IDLE``.
    The EKF therefore integrated the leftover gyro bias into a heading drift of
    1.81 deg/min while the wheels were provably still (measured 2026-11-05).

    Opening ``DOCKED`` must not turn "the state says DOCKED" into permission:
    the state is also used for a vehicle that still owns a ``NAV_DOCK`` mission,
    that is being driven from the Web, or that is in the middle of a stop.  Every
    argument here is positive evidence, and a missing fact refuses learning
    (fail closed).  Returns an empty tuple only for a finished, confirmed,
    quiet park.

    ``stop_confirmed`` is *this* controller's confirmation that the stop which
    led to ``DOCKED`` really happened; ``odom_quiet`` means a fresh chassis
    sample below the existing stop limits, not "the command was zero".
    """

    blockers = []
    if str(state) != 'DOCKED':
        blockers.append('not_docked')
    if not stop_confirmed:
        blockers.append('stop_not_confirmed')
    if stop_in_progress:
        blockers.append('stop_in_progress')
    if pending_start:
        blockers.append('pending_start')
    if mission_active:
        blockers.append('mission_active')
    if route_active:
        blockers.append('route_active')
    if goal_active:
        blockers.append('goal_active')
    if docking_active:
        blockers.append('docking_active')
    if teleop_claimed:
        blockers.append('teleop_claimed')
    if not odom_fresh:
        blockers.append('odom_stale')
    elif not odom_quiet:
        blockers.append('odom_moving')
    return tuple(blockers)


def parked_learning_ready(*args, **kwargs):
    """True when :func:`parked_learning_blockers` has nothing to report."""

    return not parked_learning_blockers(*args, **kwargs)


def make_activity_id(prefix, ident):
    """Stable activity id used by the slot and by audit events."""

    return f'{prefix}:{ident}'


class ImuPolicyBridge:
    """Controller-side owner of the IMU permit channel (P2-B2).

    The station control thread is the only publisher of ``/motion/imu_policy``
    once this bridge is wired: it holds the session, the increasing ``seq``, the
    calibration request lifecycle and the freeze handshake.  Keeping it pure
    allows the whole state machine to be tested without ROS.

    Permission rules:

    * default is deny (``allow_calibrate`` and ``allow_residual`` false);
    * calibration is one request at a time and only from ``IDLE``;
    * residual learning is allowed while the controller is safely ``IDLE`` and
      the IMU node has acknowledged a ready bias (``idle_residual``), because a
      frozen bias leaves a residual of about 1e-4 rad/s that the EKF integrates
      into 0.6 deg/min of heading drift (measured 2026-11-03: 6.06 deg/10 min);
    * the same auto-learning is also allowed in a ``DOCKED`` state, but *only*
      when the caller passes ``parked=True`` -- its own proof that the task is
      over, the stop is confirmed and nothing else owns motion (plan 63 A);
      ``parked`` defaults to false so a caller that cannot prove it keeps the
      old deny;
    * an explicit operator grant is still available and is time limited;
    * an explicit operator revoke suppresses the idle auto-learning until the
      next grant or task start, so the manual control keeps its meaning;
    * learning is dropped the moment a task starts;
    * a mission may only move after the IMU node acknowledged a policy with
      learning disabled (``FreezeHandshake``).
    """

    def __init__(self, clock=None, ack_timeout=ACK_TIMEOUT_SECONDS,
                 calibration_timeout=180.0, residual_seconds=900.0,
                 idle_residual=True):
        self._clock = clock or time.monotonic
        self.session = uuid.uuid4().hex[:16]
        self.seq = 0
        self.mode = 'IDLE'
        self.request_id = ''
        self.residual_until = 0.0
        self.calibration_timeout = float(calibration_timeout)
        self.residual_seconds = float(residual_seconds)
        self.idle_residual = bool(idle_residual)
        self._idle_residual_suppressed = False
        self._last_motion_state = 'IDLE'
        # Plan 63 A: the controller's own "parked" verdict travels with the
        # policy, so ``snapshot()`` can report the same decision it published.
        self._last_parked = False
        self.freeze = FreezeHandshake(
            timeout=ack_timeout, clock=self._clock)
        self.watch = CalibrationWatch(timeout=calibration_timeout)
        self.last_ack = None
        self.last_ack_at = 0.0
        self.armed = False
        self.message = ''
        self._request_started = 0.0

    # -- publishing ----------------------------------------------------
    def next_policy(self, motion_state, now=None, parked=False):
        """Build the next policy message and remember the seq that was sent.

        ``parked`` is the controller's proof that a ``DOCKED`` vehicle is a
        finished, confirmed, still park (see :func:`parked_learning_blockers`).
        It defaults to false: a caller that has not proven it cannot open
        learning by accident.
        """

        now = self._clock() if now is None else float(now)
        self._expire(now)
        self._last_motion_state = str(motion_state)
        self._last_parked = bool(parked)
        policy = MotionPolicy(
            session=self.session,
            seq=self.seq,
            motion_state=str(motion_state),
            allow_calibrate=self.mode == 'CALIBRATING',
            allow_residual=self._residual_allowed(now, motion_state),
            calibration_request_id=self.request_id,
            received_at=now)
        self.seq += 1
        return policy

    def _residual_allowed(self, now, motion_state=None, parked=None):
        if self.mode == 'RESIDUAL' and now < self.residual_until:
            return True
        state = self._last_motion_state if motion_state is None else str(motion_state)
        if parked is None:
            parked = self._last_parked
        if not self.idle_residual or self._idle_residual_suppressed:
            return False
        if self.mode != 'IDLE':
            return False
        if state == 'DOCKED':
            # Plan 63 A: a parked vehicle is the normal end of a mission, so
            # the same verified learning is allowed there -- but only with the
            # controller's explicit proof, never from the state alone.
            if not bool(parked):
                return False
        elif state != 'IDLE':
            return False
        ack = self.last_ack
        if ack is None or not bool(getattr(ack, 'ready', False)):
            return False
        if str(getattr(ack, 'state', '')) != 'READY':
            return False
        return self.ack_fresh(now)

    def _expire(self, now):
        if self.mode == 'RESIDUAL' and now >= self.residual_until:
            self.mode = 'IDLE'
            self.message = '残差学习授权已到期'
        if self.mode == 'CALIBRATING':
            if now - self._request_started > self.calibration_timeout:
                self.mode = 'IDLE'
                self.request_id = ''
                self.armed = False
                self.message = '校准授权超时'
                self.watch.reset()

    # -- acks ----------------------------------------------------------
    def on_ack(self, ack, now=None):
        now = self._clock() if now is None else float(now)
        self.last_ack = ack
        self.last_ack_at = now
        self.freeze.observe(ack, now)
        if self.mode == 'CALIBRATING':
            self.watch.observe(ack, now)

    def ack_fresh(self, now=None, ttl=POLICY_TTL_SECONDS):
        now = self._clock() if now is None else float(now)
        return (self.last_ack is not None
                and now - self.last_ack_at <= ttl)

    # -- calibration ---------------------------------------------------
    def request_calibration(self, now=None):
        now = self._clock() if now is None else float(now)
        if self.mode == 'CALIBRATING':
            return False, f'校准已在进行中（{self.request_id}）', self.request_id
        if self.mode == 'RESIDUAL':
            return False, '请先撤销残差学习授权', ''
        self.mode = 'CALIBRATING'
        self.request_id = uuid.uuid4().hex[:12]
        self._request_started = now
        self.armed = False
        self.watch.start(
            self.request_id,
            (self.last_ack.bias_epoch if self.last_ack else 0),
            self.seq,
            now)
        self.message = '已授权一次校准；请保持车辆物理静止'
        return True, self.message, self.request_id

    def cancel_calibration(self, now=None):
        was = self.mode == 'CALIBRATING'
        self.mode = 'IDLE'
        self.request_id = ''
        self.armed = False
        self.watch.reset()
        self.message = '校准授权已撤销'
        return was

    def calibration_status(self, now=None):
        if self.mode != 'CALIBRATING':
            return 'IDLE'
        return self.watch.check(self._clock() if now is None else now)

    def mark_armed(self, now=None):
        self.armed = True

    def complete_calibration(self, now=None):
        self.mode = 'IDLE'
        self.request_id = ''
        self.armed = False
        self.watch.reset()
        self.message = '校准完成'

    def fail_calibration(self, reason):
        self.mode = 'IDLE'
        self.request_id = ''
        self.armed = False
        self.watch.reset()
        self.message = str(reason)

    # -- residual learning ---------------------------------------------
    def allow_residual(self, now=None):
        now = self._clock() if now is None else float(now)
        if self.mode == 'CALIBRATING':
            return False, '校准进行中，不能同时允许残差学习'
        ack = self.last_ack
        if ack is None or not ack.ready or not self.ack_fresh(now):
            return False, 'IMU 尚未完成有效校准，不能允许残差学习'
        self.mode = 'RESIDUAL'
        self._idle_residual_suppressed = False
        self.residual_until = now + self.residual_seconds
        self.message = (
            f'已允许残差学习 {self.residual_seconds:.0f}s；'
            '出现任务、接管或运动迹象时必须撤销')
        return True, self.message

    def revoke_residual(self):
        was = self.mode == 'RESIDUAL'
        self._idle_residual_suppressed = True
        if was:
            self.mode = 'IDLE'
            self.message = '残差学习授权已撤销'
        return was

    def idle_residual_active(self, now=None):
        """True when the *IDLE* auto-learning (not the operator grant) is on.

        A parked ``DOCKED`` vehicle is reported through
        ``snapshot()['parked_residual_active']`` instead, so the two sources of
        automatic learning stay distinguishable in the status page.
        """

        now = self._clock() if now is None else float(now)
        return (self._last_motion_state == 'IDLE'
                and self._residual_allowed(now)
                and not (self.mode == 'RESIDUAL' and now < self.residual_until))

    # -- freeze handshake ----------------------------------------------
    def begin_freeze(self, now=None):
        """Ask for a freeze covering the next policy seq (learning disabled)."""

        now = self._clock() if now is None else float(now)
        if self.mode != 'IDLE':
            # A task never starts while a calibration or learning session owns
            # the IMU permission.
            self.mode = 'IDLE'
            self.request_id = ''
        self.freeze.start(self.session, self.seq, now)
        return self.seq

    def freeze_status(self, now=None):
        return self.freeze.check(self._clock() if now is None else now)

    def snapshot(self, now=None):
        now = self._clock() if now is None else float(now)
        ack = self.last_ack
        allowed = self._residual_allowed(now)
        manual_grant = (self.mode == 'RESIDUAL' and now < self.residual_until)
        return {
            'session': self.session,
            'seq': self.seq,
            'mode': self.mode,
            'request_id': self.request_id,
            'armed': self.armed,
            'allow_residual': allowed,
            'residual_remaining': (max(0.0, self.residual_until - now)
                                   if allowed else 0.0),
            'idle_residual_enabled': bool(self.idle_residual),
            'idle_residual_active': self.idle_residual_active(now),
            'idle_residual_suppressed': bool(self._idle_residual_suppressed),
            # Plan 63 A: what the controller claimed for the last policy and
            # whether that claim (not a manual grant) is what enables learning.
            'parked_learning_requested': bool(self._last_parked),
            'parked_residual_active': bool(
                self._last_parked and allowed and not manual_grant),
            'residual_state': self._last_motion_state,
            'freeze': self.freeze_status(now),
            'calibration': self.calibration_status(now),
            'ack_fresh': self.ack_fresh(now),
            'bias_epoch': None if ack is None else ack.bias_epoch,
            'imu_ready': None if ack is None else ack.ready,
            'frozen': None if ack is None else ack.frozen,
            'message': self.message,
        }
