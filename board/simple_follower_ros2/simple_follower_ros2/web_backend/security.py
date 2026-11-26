"""Session, role, CSRF, and Origin/Host checks for the Web console.

Passwords and role assignments live in a board-local JSON file (never Git).
The module has no aiohttp dependency so it can be tested offline.
"""

from dataclasses import dataclass
import base64
import hashlib
import hmac
import json
import os
from pathlib import Path
import secrets
import threading
import time


ROLE_LEVEL = {'viewer': 1, 'operator': 2, 'admin': 3}
ROLES = ('viewer', 'operator', 'admin')
DEFAULT_SESSION_TTL = 12 * 60 * 60
MAX_LOGIN_ATTEMPTS = 5
LOGIN_WINDOW_SECONDS = 60
DEFAULT_CONFIG_PATH = Path.home() / '.config' / 's100' / 'auth.json'
PASSWORD_SCHEME = 'scrypt'


class SecurityError(RuntimeError):
    def __init__(self, code, message, status=401):
        super().__init__(message)
        self.code = code
        self.status = status


class SecurityConfigError(RuntimeError):
    pass


@dataclass(frozen=True)
class Session:
    token: str
    user: str
    role: str
    csrf: str
    created_at: float
    expires_at: float

def hash_password(password, salt=None):
    if not isinstance(password, str) or len(password) < 8:
        raise ValueError('password must be at least 8 characters')
    salt = salt or secrets.token_bytes(16)
    derived = hashlib.scrypt(
        password.encode('utf-8'), salt=salt, n=2 ** 14, r=8, p=1, dklen=32)
    return '$'.join((
        PASSWORD_SCHEME,
        base64.b64encode(salt).decode('ascii'),
        base64.b64encode(derived).decode('ascii'),
    ))


def verify_password(password, encoded):
    try:
        scheme, salt_text, digest_text = encoded.split('$', 2)
        if scheme != PASSWORD_SCHEME:
            return False
        salt = base64.b64decode(salt_text)
        expected = base64.b64decode(digest_text)
    except (AttributeError, ValueError):
        return False
    if not isinstance(password, str):
        return False
    actual = hashlib.scrypt(
        password.encode('utf-8'), salt=salt, n=2 ** 14, r=8, p=1,
        dklen=len(expected))
    return hmac.compare_digest(actual, expected)


def _role(value):
    role = str(value or '').lower()
    if role not in ROLE_LEVEL:
        raise SecurityConfigError(f'unknown role: {value}')
    return role


class SecurityManager:
    def __init__(self, config=None, clock=None, token_factory=None,
                 csrf_factory=None):
        config = config or {}
        self._clock = clock or time.monotonic
        self._token_factory = token_factory or (lambda: secrets.token_urlsafe(32))
        self._csrf_factory = csrf_factory or (lambda: secrets.token_urlsafe(24))
        self._lock = threading.Lock()
        self._sessions = {}
        self._failures = {}
        self.enabled = bool(config.get('enabled', False))
        self.session_ttl = float(config.get('session_ttl', DEFAULT_SESSION_TTL))
        self.allowed_origins = {
            str(item) for item in config.get('allowed_origins', [])
        }
        self.allowed_hosts = {
            str(item) for item in config.get('allowed_hosts', [])
        }
        self.cookie_name = str(config.get('cookie_name', 's100_session'))
        self.cookie_secure = bool(config.get('cookie_secure', False))
        self.users = {}
        for name, item in (config.get('users') or {}).items():
            if not isinstance(item, dict):
                raise SecurityConfigError(f'user {name} must be an object')
            password_hash = item.get('password_hash')
            if not isinstance(password_hash, str):
                raise SecurityConfigError(
                    f'user {name} lacks password_hash')
            self.users[str(name)] = {
                'role': _role(item.get('role')),
                'password_hash': password_hash,
            }
        if self.enabled and not self.users:
            raise SecurityConfigError(
                'auth is enabled but no users are configured')

    @classmethod
    def from_environment(cls, environ=None, config_path=None, **kwargs):
        environment = os.environ if environ is None else environ
        path = Path(
            environment.get(
                'STATION_AUTH_FILE',
                config_path or DEFAULT_CONFIG_PATH)).expanduser()
        config = {}
        if path.exists():
            try:
                config = json.loads(path.read_text(encoding='utf-8'))
            except (OSError, json.JSONDecodeError) as error:
                raise SecurityConfigError(
                    f'cannot read auth config: {error}') from error
            if not isinstance(config, dict):
                raise SecurityConfigError('auth config must be a JSON object')
        mode = str(
            environment.get('STATION_AUTH_MODE',
                            'required' if config else 'disabled')).lower()
        if mode not in ('required', 'disabled'):
            raise SecurityConfigError(
                'STATION_AUTH_MODE must be required or disabled')
        config = dict(config)
        config['enabled'] = mode == 'required'
        return cls(config, **kwargs)

    @property
    def anonymous(self):
        return not self.enabled

    def login(self, user, password, now=None):
        if not self.enabled:
            raise SecurityError('auth_disabled', '认证未启用', 409)
        timestamp = self._clock() if now is None else float(now)
        self._prune_failures(timestamp)
        key = str(user)
        with self._lock:
            failures = self._failures.get(key, [])
            if len(failures) >= MAX_LOGIN_ATTEMPTS:
                raise SecurityError(
                    'too_many_attempts', '登录失败次数过多，请稍后重试', 429)
        record = self.users.get(key)
        if record is None or not verify_password(
                password, record['password_hash']):
            with self._lock:
                self._failures.setdefault(key, []).append(timestamp)
            raise SecurityError('invalid_credentials', '用户名或密码错误', 401)

        token = str(self._token_factory())
        csrf = str(self._csrf_factory())
        session = Session(
            token=token,
            user=key,
            role=record['role'],
            csrf=csrf,
            created_at=timestamp,
            expires_at=timestamp + self.session_ttl,
        )
        with self._lock:
            self._sessions[token] = session
            self._failures.pop(key, None)
        return session

    def authenticate(self, token, now=None):
        if not self.enabled:
            timestamp = self._clock() if now is None else float(now)
            return Session('local', 'local', 'admin', '', timestamp,
                           timestamp + self.session_ttl)
        if not token:
            raise SecurityError('login_required', '请先登录', 401)
        timestamp = self._clock() if now is None else float(now)
        with self._lock:
            session = self._sessions.get(str(token))
            if session is None:
                raise SecurityError('login_required', '会话不存在或已失效', 401)
            if session.expires_at <= timestamp:
                self._sessions.pop(str(token), None)
                raise SecurityError('session_expired', '会话已过期', 401)
            return session

    def logout(self, token):
        with self._lock:
            return self._sessions.pop(str(token), None) is not None

    def session_payload(self, session):
        return {
            'user': session.user,
            'role': session.role,
            'csrf_token': session.csrf,
            'expires_at': time.time() + max(0., session.expires_at - self._clock()),
        }

    def validate_mutation(self, session, csrf, origin, host):
        if self.anonymous:
            return True
        if not hmac.compare_digest(str(csrf or ''), session.csrf):
            raise SecurityError('csrf_invalid', 'CSRF 校验失败', 403)
        if not origin:
            raise SecurityError('origin_required', '缺少 Origin', 403)
        if not self.origin_allowed(origin, host):
            raise SecurityError('origin_invalid', 'Origin 不受信任', 403)
        self._validate_host(host)
        return True

    def origin_allowed(self, origin, host=None):
        if self.anonymous:
            return True
        origin = str(origin or '').rstrip('/')
        if origin in self.allowed_origins:
            return True
        if host:
            for scheme in ('http', 'https'):
                if origin == f'{scheme}://{host}':
                    return True
        return False

    def _validate_host(self, host):
        if not self.allowed_hosts:
            return
        if str(host) not in self.allowed_hosts:
            raise SecurityError('host_invalid', 'Host 不受信任', 403)

    def require(self, session, minimum_role):
        if not self.has_role(session, minimum_role):
            raise SecurityError('forbidden', '当前角色无权执行此操作', 403)
        return True

    @staticmethod
    def has_role(session, minimum_role):
        return (ROLE_LEVEL.get(session.role, 0)
                >= ROLE_LEVEL.get(minimum_role, 99))

    def _prune_failures(self, now):
        cutoff = now - LOGIN_WINDOW_SECONDS
        with self._lock:
            for key in list(self._failures):
                kept = [value for value in self._failures[key] if value >= cutoff]
                if kept:
                    self._failures[key] = kept
                else:
                    self._failures.pop(key, None)

    def public_config(self):
        return {
            'enabled': self.enabled,
            'session_ttl': self.session_ttl,
            'cookie_name': self.cookie_name,
            'cookie_secure': self.cookie_secure,
        }
