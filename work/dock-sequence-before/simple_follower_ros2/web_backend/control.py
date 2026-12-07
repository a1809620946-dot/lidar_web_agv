"""Motion ownership, profile/mode state, and readiness rules.

These classes are intentionally independent of ROS and aiohttp.  They define
the single-owner rule and the mode transition transaction template used by the
HTTP layer and the ROS controller.
"""

from dataclasses import dataclass
import threading
import time


OWNERS = ('teleop', 'topology', 'fine', 'legacy_nav', 'mapping')
MODES = ('IDLE', 'MAPPING', 'LOCALIZATION', 'TOPOLOGY', 'LEGACY_NAV')
PROFILE_NAMES = ('mapping', 'localization', 'topology', 'legacy_nav')
PROFILE_UNITS = {
    'mapping': ('s100-slam.service',),
    'localization': ('s100-localization.service',),
    'topology': ('s100-localization.service',),
    'legacy_nav': ('s100-nav2.service',),
}
ALL_PROFILE_UNITS = (
    's100-slam.service',
    's100-localization.service',
    's100-nav2.service',
)
PROFILE_READINESS = {
    'mapping': ('base_available', 'lidar_available'),
    'localization': (
        'base_available', 'lidar_available', 'amcl_available'),
    'topology': (
        'base_available', 'lidar_available', 'amcl_available'),
    'legacy_nav': ('base_available', 'lidar_available', 'nav_available'),
}
PROFILE_START_REQUIREMENTS = {
    'mapping': ('base_available', 'lidar_available'),
    'localization': ('base_available', 'lidar_available'),
    'topology': ('base_available', 'lidar_available'),
    'legacy_nav': ('base_available', 'lidar_available'),
}
ACTIVE_ROBOT_STATES = ('COARSE', 'FINE', 'CANCELING')


class ControlError(RuntimeError):
    def __init__(self, code, message, status=409):
        super().__init__(message)
        self.code = code
        self.status = status


@dataclass(frozen=True)
class Lease:
    owner: str
    generation: int
    client_id: str
    acquired_at: float
    expires_at: float


@dataclass(frozen=True)
class ModePlan:
    target: str
    profile: str
    stop_units: tuple
    start_units: tuple
    previous: str


@dataclass(frozen=True)
class ModeState:
    mode: str
    profile: str
    generation: int


class ControlArbiter:
    """One motion owner at a time, with a server-issued generation."""

    def __init__(self, clock=None, default_ttl=300.0):
        self._clock = clock or time.monotonic
        self._default_ttl = float(default_ttl)
        self._lock = threading.Lock()
        self._lease = None
        self._generation = 0

    def claim(self, owner, client_id='', ttl=None, now=None):
        if owner not in OWNERS:
            raise ControlError('invalid_owner', f'未知控制所有者: {owner}', 400)
        timestamp = self._clock() if now is None else float(now)
        lifetime = float(ttl or self._default_ttl)
        if lifetime <= 0:
            raise ControlError('invalid_ttl', '租约时间必须为正', 400)
        with self._lock:
            current = self._lease
            if (current is not None and current.expires_at > timestamp
                    and current.owner != owner):
                raise ControlError(
                    'control_busy',
                    f'{current.owner} 正在占用运动控制',
                    409)
            if (current is not None and current.expires_at > timestamp
                    and current.owner == owner
                    and current.client_id != client_id):
                raise ControlError(
                    'control_busy',
                    '同一控制类型已被另一个客户端占用',
                    409)
            self._generation += 1
            lease = Lease(
                owner=owner,
                generation=self._generation,
                client_id=str(client_id or ''),
                acquired_at=timestamp,
                expires_at=timestamp + lifetime,
            )
            self._lease = lease
            return lease

    def renew(self, owner, generation, now=None):
        timestamp = self._clock() if now is None else float(now)
        with self._lock:
            lease = self._lease
            if lease is None or lease.owner != owner:
                raise ControlError('control_not_owned', '控制租约不存在', 409)
            if lease.generation != generation:
                raise ControlError('stale_generation', '控制租约已过期', 409)
            renewed = Lease(
                owner=lease.owner,
                generation=lease.generation,
                client_id=lease.client_id,
                acquired_at=lease.acquired_at,
                expires_at=timestamp + self._default_ttl,
            )
            self._lease = renewed
            return renewed

    def release(self, owner, generation=None):
        with self._lock:
            lease = self._lease
            if lease is None or lease.owner != owner:
                return False
            if generation is not None and lease.generation != generation:
                return False
            self._lease = None
            return True

    def revoke(self, reason='safety_interlock'):
        with self._lock:
            lease = self._lease
            self._lease = None
            return (lease, reason)

    def snapshot(self, now=None):
        timestamp = self._clock() if now is None else float(now)
        with self._lock:
            lease = self._lease
            if lease is not None and lease.expires_at <= timestamp:
                self._lease = None
                lease = None
            if lease is None:
                return {
                    'owner': None,
                    'generation': self._generation,
                    'free': True,
                }
            return {
                'owner': lease.owner,
                'generation': lease.generation,
                'client_id': lease.client_id,
                'expires_at': lease.expires_at,
                'free': False,
            }

    def require(self, owner, generation, now=None):
        timestamp = self._clock() if now is None else float(now)
        with self._lock:
            lease = self._lease
            if lease is None or lease.expires_at <= timestamp:
                self._lease = None
                raise ControlError('control_not_owned', '没有运动控制租约', 409)
            if lease.owner != owner or lease.generation != generation:
                raise ControlError('stale_generation', '控制租约已过期', 409)
            return lease


class ModeManager:
    """Validate a profile transition before touching systemd."""

    def __init__(self, initial='IDLE', clock=None):
        if initial not in MODES:
            raise ValueError(f'unknown mode: {initial}')
        self._clock = clock or time.monotonic
        self._lock = threading.Lock()
        self._mode = initial
        self._profile = None
        self._generation = 0

    @property
    def mode(self):
        with self._lock:
            return self._mode

    def snapshot(self):
        with self._lock:
            return {
                'mode': self._mode,
                'profile': self._profile,
                'generation': self._generation,
            }

    def plan(self, target, status, control_owner=None):
        if target not in MODES:
            raise ControlError('invalid_mode', f'未知模式: {target}', 400)
        status = status or {}
        if target != 'IDLE' and status.get('estop_active'):
            raise ControlError('estop_active', '急停锁定中不能切换模式', 409)
        if status.get('state') in ACTIVE_ROBOT_STATES:
            raise ControlError('robot_busy', '车辆有活动任务，不能切换模式', 409)
        lease = control_owner or status.get('control_owner')
        if lease and lease not in (None, 'mapping'):
            raise ControlError('control_busy', '运动控制被占用，不能切换模式', 409)
        if target == self.mode:
            return ModePlan(target, target.lower(), (), (), self.mode)
        if target == 'IDLE':
            return ModePlan(target, 'IDLE', ALL_PROFILE_UNITS, (), self.mode)

        profile = target.lower()
        if profile not in PROFILE_UNITS:
            raise ControlError('invalid_mode', f'{target} 没有对应 profile', 400)
        stop_units = tuple(
            unit for unit in ALL_PROFILE_UNITS
            if unit not in PROFILE_UNITS[profile])
        missing = [
            key for key in PROFILE_START_REQUIREMENTS[profile]
            if not status.get(key)
        ]
        if missing:
            raise ControlError(
                'profile_not_ready',
                f'{profile} 缺少条件: {", ".join(missing)}',
                409)
        return ModePlan(
            target=target,
            profile=profile,
            stop_units=stop_units,
            start_units=PROFILE_UNITS[profile],
            previous=self.mode,
        )

    def commit(self, target, profile=None):
        if target not in MODES:
            raise ValueError(f'unknown mode: {target}')
        with self._lock:
            self._mode = target
            self._profile = profile if profile is not None else (
                target.lower() if target != 'IDLE' else None)
            self._generation += 1
            return ModeState(self._mode, self._profile, self._generation)


def profile_ready(profile, status):
    status = status or {}
    return all(status.get(key) for key in PROFILE_READINESS.get(profile, ()))


def transition_summary(plan):
    return {
        'target': plan.target,
        'profile': plan.profile,
        'previous': plan.previous,
        'stop_units': list(plan.stop_units),
        'start_units': list(plan.start_units),
    }
