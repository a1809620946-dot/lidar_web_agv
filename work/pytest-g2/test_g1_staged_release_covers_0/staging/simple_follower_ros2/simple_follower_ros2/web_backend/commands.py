"""Bounded command port between HTTP threads and the ROS control thread.

HTTP handlers never touch ``StationController``.  They submit immutable
commands to this bus; the ROS spin thread drains a fixed number of ordinary
commands per tick and always drains safety commands first.  That prevents an
ESTOP or cancel request from waiting behind a normal navigation task or a
blocking Nav2 readiness check.
"""

from collections import deque
from dataclasses import dataclass
import math
import threading
import time
import uuid


HIGH_PRIORITY_ACTIONS = frozenset(('cancel', 'estop', 'reset_estop'))
COMMAND_ACTIONS = frozenset((
    'navigate',
    'route',
    'mission',
    'fine',
    'docking_config',
    'docking_start',
    'docking_detector',
    'docking_calibration',
    'cancel',
    'estop',
    'reset_estop',
    'initial_pose',
    'save_map',
    'mapping_started',
    'imu_calibrate',
    'imu_cancel',
    'imu_residual_allow',
    'imu_residual_revoke',
))
DEFAULT_NORMAL_CAPACITY = 32
DEFAULT_HIGH_CAPACITY = 8
DEFAULT_TICK_LIMIT = 8
MAX_ACTION_LENGTH = 32
MAX_VALUE_LENGTH = 128


class CommandError(RuntimeError):
    """Base error with a stable machine-readable code."""

    def __init__(self, code, message):
        super().__init__(message)
        self.code = code


class CommandQueueFull(CommandError):
    """Raised when the bounded ordinary-command queue is full."""

    def __init__(self, message='命令队列已满，请稍后重试'):
        super().__init__('command_queue_full', message)


class InvalidCommand(CommandError):
    """Raised for unknown actions or unsafe/oversized values."""

    def __init__(self, message='无效的控制命令'):
        super().__init__('invalid_command', message)


@dataclass(frozen=True)
class Command:
    """One accepted command with an operation id for idempotent clients."""

    action: str
    value: object
    operation_id: str
    high_priority: bool
    accepted_at: float


def _validate_action(action):
    if not isinstance(action, str) or not action:
        raise InvalidCommand('控制命令必须是非空字符串')
    if len(action) > MAX_ACTION_LENGTH:
        raise InvalidCommand('控制命令过长')
    if action not in COMMAND_ACTIONS:
        raise InvalidCommand(f'未知的控制命令: {action}')
    return action


def _validate_value(value):
    if value is None:
        return None
    if isinstance(value, bool):
        return value
    if isinstance(value, int):
        return value
    if isinstance(value, float):
        if not math.isfinite(value):
            raise InvalidCommand('控制参数必须是有限数值')
        return value
    if isinstance(value, str):
        if len(value) > MAX_VALUE_LENGTH:
            raise InvalidCommand('控制参数过长')
        return value
    raise InvalidCommand('控制参数类型不受支持')


class CommandBus:
    """Thread-safe bounded queue with a dedicated safety channel."""

    def __init__(self, normal_capacity=DEFAULT_NORMAL_CAPACITY,
                 high_capacity=DEFAULT_HIGH_CAPACITY,
                 tick_limit=DEFAULT_TICK_LIMIT, clock=None,
                 id_factory=None):
        for name, value in (
                ('normal_capacity', normal_capacity),
                ('high_capacity', high_capacity),
                ('tick_limit', tick_limit)):
            if (isinstance(value, bool) or not isinstance(value, int)
                    or value <= 0):
                raise ValueError(f'{name} must be a positive integer')
        self._normal_capacity = normal_capacity
        self._high_capacity = high_capacity
        self._tick_limit = tick_limit
        self._clock = clock or time.monotonic
        self._id_factory = id_factory or (lambda: uuid.uuid4().hex)
        self._lock = threading.Lock()
        self._normal = deque()
        self._high = deque()
        self._accepted = 0
        self._rejected = 0
        self._dropped = 0
        self._consumed = 0

    def submit(self, action, value=None):
        """Accept one command atomically and return it.

        Ordinary commands are rejected when the bounded queue is full.
        Safety commands are never rejected: when their small channel is full,
        the oldest safety command is dropped because ESTOP/cancel/reset are
        idempotent and the newest request is the most relevant.

        ESTOP and cancel also discard queued ordinary work.  Otherwise a
        navigation command submitted just before the stop could still start
        after the stop was handled, because the safety channel is drained
        first.
        """

        action = _validate_action(action)
        if action in ('docking_config', 'docking_calibration'):
            if not isinstance(value, str) or len(value) > 4096:
                raise InvalidCommand('精停参数必须为不超过 4096 字符的 JSON')
        else:
            value = _validate_value(value)
        high_priority = action in HIGH_PRIORITY_ACTIONS
        with self._lock:
            command = Command(
                action=action,
                value=value,
                operation_id=str(self._id_factory()),
                high_priority=high_priority,
                accepted_at=float(self._clock()),
            )
            if high_priority:
                if action in ('cancel', 'estop') and self._normal:
                    self._dropped += len(self._normal)
                    self._normal.clear()
                if len(self._high) >= self._high_capacity:
                    self._high.popleft()
                    self._dropped += 1
                self._high.append(command)
            else:
                if len(self._normal) >= self._normal_capacity:
                    self._rejected += 1
                    raise CommandQueueFull()
                self._normal.append(command)
            self._accepted += 1
            return command

    def drain(self, normal_limit=None):
        """Return one tick's batch: all safety commands, then normal ones."""

        limit = self._tick_limit if normal_limit is None else normal_limit
        if (isinstance(limit, bool) or not isinstance(limit, int)
                or limit < 0):
            raise ValueError('normal_limit must be a non-negative integer')
        with self._lock:
            batch = []
            while self._high:
                batch.append(self._high.popleft())
            for _index in range(limit):
                if not self._normal:
                    break
                batch.append(self._normal.popleft())
            self._consumed += len(batch)
            return tuple(batch)

    def pending(self):
        with self._lock:
            return len(self._high) + len(self._normal)

    def pending_high(self):
        with self._lock:
            return len(self._high)

    def pending_normal(self):
        with self._lock:
            return len(self._normal)

    def stats(self):
        with self._lock:
            return {
                'accepted': self._accepted,
                'rejected': self._rejected,
                'dropped_high_priority': self._dropped,
                'consumed': self._consumed,
                'pending': len(self._high) + len(self._normal),
                'pending_high_priority': len(self._high),
                'pending_normal': len(self._normal),
                'normal_capacity': self._normal_capacity,
                'high_capacity': self._high_capacity,
                'tick_limit': self._tick_limit,
            }

    def clear(self):
        with self._lock:
            self._normal.clear()
            self._high.clear()
