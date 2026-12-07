"""Bounded state and output decisions for Web manual driving."""

import json
import math
import os
from pathlib import Path
import threading
import time


MAX_CLIENT_SEQUENCE = 9_007_199_254_740_991
DEFAULT_WATCHDOG_SECONDS = 0.3
DEFAULT_MESSAGE_RATE = 30.0
DEFAULT_MESSAGE_BURST = 20.0
DEFAULT_LINEAR_SPEED = 0.10
DEFAULT_ANGULAR_SPEED = 0.35
MAX_LINEAR_SPEED = 0.20
MAX_ANGULAR_SPEED = 0.60
DEFAULT_STOP_FRAMES = 3
DEFAULT_CONFIG_PATH = Path.home() / '.config' / 's100' / 'teleop.json'
MAX_CONFIG_BYTES = 4096


class TeleopError(RuntimeError):
    """Protocol or lease error with a stable machine-readable code."""

    def __init__(self, code, message):
        super().__init__(message)
        self.code = code


class TeleopRateLimiter:
    """Per-connection token bucket that rejects sustained message floods."""

    def __init__(self, rate=DEFAULT_MESSAGE_RATE,
                 burst=DEFAULT_MESSAGE_BURST, clock=None):
        if rate <= 0 or burst < 1:
            raise ValueError('rate and burst must be positive')
        self._rate = float(rate)
        self._capacity = float(burst)
        self._tokens = float(burst)
        self._clock = clock or time.monotonic
        self._updated_at = self._clock()

    def allow(self, now=None):
        """Consume one token, returning false when the budget is exhausted."""

        timestamp = self._clock() if now is None else float(now)
        timestamp = max(timestamp, self._updated_at)
        elapsed = timestamp - self._updated_at
        self._updated_at = timestamp
        self._tokens = min(
            self._capacity,
            self._tokens + elapsed * self._rate,
        )
        if self._tokens < 1.0:
            return False
        self._tokens -= 1.0
        return True


class TeleopManager:
    """Keep one client's latest intent with an explicit output gate."""

    def __init__(self, watchdog_seconds=DEFAULT_WATCHDOG_SECONDS, clock=None,
                 output_enabled=False, linear_speed=DEFAULT_LINEAR_SPEED,
                 angular_speed=DEFAULT_ANGULAR_SPEED):
        if watchdog_seconds <= 0:
            raise ValueError('watchdog_seconds must be positive')
        if not isinstance(output_enabled, bool):
            raise ValueError('output_enabled must be a boolean')
        self._watchdog_seconds = float(watchdog_seconds)
        self._clock = clock or time.monotonic
        self.output_enabled = output_enabled
        self.mode = 'live' if output_enabled else 'dry_run'
        self.linear_speed = self._validated_speed(
            'linear_speed', linear_speed, MAX_LINEAR_SPEED)
        self.angular_speed = self._validated_speed(
            'angular_speed', angular_speed, MAX_ANGULAR_SPEED)
        self._lock = threading.Lock()
        self._owner = None
        self._last_seen_at = None
        self._last_seq = -1
        self._forward = 0
        self._turn = 0
        self._deadman = False
        self._revision = 0
        self._last_reason = 'not_claimed'

    @classmethod
    def from_environment(cls, environ=None, config_path=None, **kwargs):
        """Create a manager with live output enabled only by explicit opt-in."""

        settings = {}
        if config_path is not None:
            settings.update(cls._read_config(config_path))
        elif environ is None:
            settings.update(cls._read_config(DEFAULT_CONFIG_PATH))

        environment = os.environ if environ is None else environ
        output_mode = str(
            environment.get(
                'STATION_TELEOP_OUTPUT', settings.get('output', 'disabled'))
        ).strip().lower()
        if output_mode not in ('disabled', 'enabled'):
            raise RuntimeError(
                'STATION_TELEOP_OUTPUT must be disabled or enabled'
            )
        options = {
            'output_enabled': output_mode == 'enabled',
            'linear_speed': environment.get(
                'STATION_TELEOP_LINEAR_SPEED',
                settings.get('linear_speed', DEFAULT_LINEAR_SPEED)),
            'angular_speed': environment.get(
                'STATION_TELEOP_ANGULAR_SPEED',
                settings.get('angular_speed', DEFAULT_ANGULAR_SPEED)),
            **kwargs,
        }
        return cls(**options)

    @staticmethod
    def _read_config(config_path):
        path = Path(config_path).expanduser()
        try:
            if not path.exists():
                return {}
            if path.stat().st_size > MAX_CONFIG_BYTES:
                raise RuntimeError('Web teleop config is too large')
            payload = json.loads(path.read_text(encoding='utf-8'))
        except (OSError, json.JSONDecodeError) as error:
            raise RuntimeError(f'Cannot read Web teleop config: {error}') from error
        if not isinstance(payload, dict):
            raise RuntimeError('Web teleop config must be a JSON object')
        allowed = {'output', 'linear_speed', 'angular_speed'}
        unknown = set(payload) - allowed
        if unknown:
            raise RuntimeError(
                f'Unknown Web teleop config keys: {sorted(unknown)}')
        return payload

    @property
    def watchdog_seconds(self):
        return self._watchdog_seconds

    def claim(self, client_id, now=None):
        """Claim the single controller lease for ``client_id``."""

        self._validate_client_id(client_id)
        timestamp = self._timestamp(now)
        with self._lock:
            self._expire_locked(timestamp)
            if self._owner not in (None, client_id):
                raise TeleopError(
                    'controller_busy',
                    'manual controls are already held by another client',
                )
            if self._owner is None:
                self._owner = client_id
                self._last_seq = -1
                self._set_intent_locked(0, 0, False)
                self._revision += 1
            self._last_seen_at = timestamp
            self._last_reason = 'claimed'
            return self._snapshot_locked(client_id)

    def apply_input(self, client_id, seq, forward, turn, deadman, now=None):
        """Store one validated input, replacing the previous intent."""

        self._validate_client_id(client_id)
        self._validate_sequence(seq)
        self._validate_axis('forward', forward)
        self._validate_axis('turn', turn)
        if not isinstance(deadman, bool):
            raise TeleopError('invalid_deadman', 'deadman must be a boolean')

        timestamp = self._timestamp(now)
        with self._lock:
            self._expire_locked(timestamp)
            self._require_owner_locked(client_id)
            self._accept_sequence_locked(seq)
            effective_forward = forward if deadman else 0
            effective_turn = turn if deadman else 0
            changed = self._set_intent_locked(
                effective_forward, effective_turn, deadman)
            self._last_seen_at = timestamp
            self._last_reason = 'input'
            if changed:
                self._revision += 1
            return self._snapshot_locked(client_id)

    def heartbeat(self, client_id, seq, now=None):
        """Renew a lease without changing the current intent."""

        self._validate_client_id(client_id)
        self._validate_sequence(seq)
        timestamp = self._timestamp(now)
        with self._lock:
            self._expire_locked(timestamp)
            self._require_owner_locked(client_id)
            self._accept_sequence_locked(seq)
            self._last_seen_at = timestamp
            self._last_reason = 'heartbeat'
            return self._snapshot_locked(client_id)

    def release(self, client_id, reason='released'):
        """Release ``client_id`` if it owns the lease; otherwise do nothing."""

        self._validate_client_id(client_id)
        with self._lock:
            if self._owner != client_id:
                return False
            self._release_locked(reason)
            return True

    def revoke(self, reason='safety_interlock'):
        """Release the current owner regardless of its private identifier."""

        with self._lock:
            if self._owner is None:
                return False
            self._release_locked(reason)
            return True

    def expire(self, now=None):
        """Release a lease that has missed its watchdog deadline."""

        timestamp = self._timestamp(now)
        with self._lock:
            return self._expire_locked(timestamp)

    def snapshot(self, client_id=None, now=None):
        """Return a public snapshot without exposing the owner's identifier."""

        if client_id is not None:
            self._validate_client_id(client_id)
        timestamp = self._timestamp(now)
        with self._lock:
            self._expire_locked(timestamp)
            return self._snapshot_locked(client_id)

    def _timestamp(self, now):
        return self._clock() if now is None else float(now)

    @staticmethod
    def _validated_speed(name, value, maximum):
        try:
            speed = float(value)
        except (TypeError, ValueError) as error:
            raise ValueError(f'{name} must be a finite number') from error
        if not math.isfinite(speed) or not 0.0 < speed <= maximum:
            raise ValueError(
                f'{name} must be greater than 0 and at most {maximum}')
        return speed

    @staticmethod
    def _validate_client_id(client_id):
        if not isinstance(client_id, str) or not client_id:
            raise TeleopError(
                'invalid_client',
                'client_id must be a non-empty string',
            )

    @staticmethod
    def _validate_axis(name, value):
        if (isinstance(value, bool) or not isinstance(value, int)
                or value not in (-1, 0, 1)):
            raise TeleopError(
                'invalid_input', f'{name} must be one of -1, 0, or 1')

    @staticmethod
    def _validate_sequence(seq):
        if (isinstance(seq, bool) or not isinstance(seq, int)
                or not 0 <= seq <= MAX_CLIENT_SEQUENCE):
            raise TeleopError(
                'invalid_sequence', 'seq must be a non-negative safe integer')

    def _require_owner_locked(self, client_id):
        if self._owner != client_id:
            raise TeleopError(
                'lease_required',
                'manual-control lease is not held',
            )

    def _accept_sequence_locked(self, seq):
        if seq <= self._last_seq:
            raise TeleopError(
                'stale_sequence',
                'seq must be greater than the previous value',
            )
        self._last_seq = seq

    def _set_intent_locked(self, forward, turn, deadman):
        values = (forward, turn, deadman)
        changed = values != (self._forward, self._turn, self._deadman)
        self._forward, self._turn, self._deadman = values
        return changed

    def _expire_locked(self, now):
        if (self._owner is None or self._last_seen_at is None
                or now - self._last_seen_at < self._watchdog_seconds):
            return False
        self._release_locked('watchdog_timeout')
        return True

    def _release_locked(self, reason):
        self._owner = None
        self._last_seen_at = None
        self._last_seq = -1
        self._set_intent_locked(0, 0, False)
        self._last_reason = str(reason)
        self._revision += 1

    def _snapshot_locked(self, client_id):
        owner = self._owner is not None
        return {
            'mode': self.mode,
            'output_enabled': self.output_enabled,
            'available': not owner,
            'claimed': owner,
            'owner': owner and self._owner == client_id,
            'forward': self._forward,
            'turn': self._turn,
            'deadman': self._deadman,
            'active': self._deadman and bool(self._forward or self._turn),
            'last_seq': self._last_seq,
            'revision': self._revision,
            'last_reason': self._last_reason,
            'watchdog_ms': round(self._watchdog_seconds * 1000),
            'linear_speed': self.linear_speed,
            'angular_speed': self.angular_speed,
        }


class TeleopVelocityController:
    """Convert live intent into bounded velocities and finite stop frames."""

    def __init__(self, manager, stop_frames=DEFAULT_STOP_FRAMES):
        if (isinstance(stop_frames, bool) or not isinstance(stop_frames, int)
                or stop_frames < 1):
            raise ValueError('stop_frames must be a positive integer')
        self._manager = manager
        self._stop_frames = stop_frames
        self._remaining_stop_frames = 0
        self._was_active = False

    def next_velocity(self, safe=True, unsafe_reason='safety_interlock'):
        """Return ``(linear_x, angular_z)`` or ``None`` when idle."""

        if not isinstance(safe, bool):
            raise ValueError('safe must be a boolean')
        state = self._manager.snapshot()
        if not self._manager.output_enabled:
            self._was_active = False
            self._remaining_stop_frames = 0
            return None

        if state['claimed'] and not safe:
            self._manager.revoke(unsafe_reason)
            state = self._manager.snapshot()

        if state['active']:
            self._was_active = True
            self._remaining_stop_frames = self._stop_frames
            return (
                state['forward'] * self._manager.linear_speed,
                state['turn'] * self._manager.angular_speed,
            )

        if self._was_active:
            self._was_active = False
        if self._remaining_stop_frames > 0:
            self._remaining_stop_frames -= 1
            return (0.0, 0.0)
        return None

// plan54 identity probe
