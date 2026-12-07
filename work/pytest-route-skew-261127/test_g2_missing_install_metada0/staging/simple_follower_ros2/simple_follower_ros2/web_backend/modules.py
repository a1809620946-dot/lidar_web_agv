"""Fixed-whitelist systemd module control with an injectable runner.

There is no arbitrary shell and no caller-provided unit name.  Every command
is an argv list built from the static ``MODULES`` table below.  Tests can
inject a fake runner to assert the exact argv and to avoid touching systemd.
"""

from dataclasses import dataclass
import os
import subprocess

from simple_follower_ros2.web_backend.control import (
    ALL_PROFILE_UNITS,
    PROFILE_UNITS,
    profile_ready,
)


SYSTEMCTL = '/usr/bin/systemctl'
JOURNALCTL = '/usr/bin/journalctl'
PGREP = '/usr/bin/pgrep'
MIN_LOG_LINES = 20
MAX_LOG_LINES = 300
MAX_LOG_BYTES = 64 * 1024

MODULES = {
    'base': {
        'label': '底盘',
        'service': 's100-base.service',
        'ready_key': 'base_available',
        'process_pattern': 'turn_on_wheeltec_robot.launch.py',
    },
    'lidar': {
        'label': '雷达',
        'service': 's100-lidar.service',
        'ready_key': 'lidar_available',
        'process_pattern': 'wheeltec_lidar.launch.py',
    },
    'camera': {
        'label': '相机',
        'service': 's100-camera.service',
        'ready_key': 'camera_available',
        'process_pattern': 'wheeltec_camera.launch.py',
    },
}
MODULE_ORDER = ('base', 'lidar', 'camera')
MODULE_ACTIONS = frozenset(('start', 'stop', 'restart'))
BULK_ACTIONS = frozenset(('start', 'stop'))
PROFILE_ACTIONS = frozenset(('start', 'stop', 'restart'))


class ModuleControlError(RuntimeError):
    def __init__(self, message, status=500):
        super().__init__(message)
        self.status = status


@dataclass(frozen=True)
class CommandResult:
    returncode: int
    stdout: str = ''
    stderr: str = ''


def _bounded(text):
    if not text:
        return ''
    text = str(text)
    if len(text) <= MAX_LOG_BYTES:
        return text
    return text[-MAX_LOG_BYTES:]


def _resolve_status(status):
    value = status() if callable(status) else status
    return value or {}


class SubprocessCommandRunner:
    """Run one fixed argv list with a timeout and bounded captured output."""

    def __call__(self, argv, timeout):
        environment = os.environ.copy()
        environment['LC_ALL'] = 'C'
        try:
            result = subprocess.run(
                list(argv),
                check=False,
                capture_output=True,
                text=True,
                timeout=timeout,
                env=environment,
                shell=False,
            )
        except subprocess.TimeoutExpired as error:
            return CommandResult(
                124,
                _bounded(error.stdout),
                _bounded(error.stderr) or 'command timed out',
            )
        except OSError as error:
            return CommandResult(127, '', str(error))
        return CommandResult(
            result.returncode,
            _bounded(result.stdout),
            _bounded(result.stderr),
        )


class SystemdGateway:
    """Whitelisted systemd operations for the three hardware modules."""

    def __init__(self, runner=None):
        self._runner = runner or SubprocessCommandRunner()

    def _run(self, argv, timeout, failure_message):
        try:
            return self._runner(list(argv), timeout)
        except subprocess.TimeoutExpired as error:
            raise ModuleControlError(
                f'{failure_message}超时') from error
        except OSError as error:
            raise ModuleControlError(
                f'{failure_message}不可用') from error
        except Exception as error:
            raise ModuleControlError(failure_message) from error

    def _try_run(self, argv, timeout):
        try:
            return self._runner(list(argv), timeout)
        except Exception:
            return None

    @staticmethod
    def _module(name):
        if name not in MODULES:
            raise ModuleControlError('未知模块', 404)
        return MODULES[name]

    def service_properties(self, service):
        result = self._try_run([
            SYSTEMCTL, 'show', service,
            '--property=ActiveState',
            '--property=SubState',
            '--property=MainPID',
        ], 5)
        properties = {
            'ActiveState': 'unknown',
            'SubState': 'unknown',
            'MainPID': '0',
        }
        if result is None or result.returncode != 0:
            return properties
        for line in (result.stdout or '').splitlines():
            key, separator, value = line.partition('=')
            if separator and key in properties:
                properties[key] = value
        return properties

    def module_snapshot(self, name, status):
        config = self._module(name)
        status = _resolve_status(status)
        properties = self.service_properties(config['service'])
        active_state = properties['ActiveState']
        managed = active_state in ('active', 'activating', 'deactivating')
        ready = bool((status or {}).get(config['ready_key']))
        external = False
        if not managed and ready:
            if (name in ('base', 'lidar')
                    and (status or {}).get('nav_available')):
                external = True
            else:
                result = self._try_run(
                    [PGREP, '-f', config['process_pattern']], 3)
                external = bool(result and result.returncode == 0)

        if active_state == 'failed':
            state = 'failed'
        elif managed and ready:
            state = 'running'
        elif managed:
            state = 'starting'
        elif external:
            state = 'external'
        else:
            state = 'stopped'

        try:
            pid = int(properties['MainPID'])
        except (TypeError, ValueError):
            pid = 0
        return {
            'name': name,
            'label': config['label'],
            'service': config['service'],
            'state': state,
            'ready': ready,
            'managed': managed,
            'pid': pid,
        }

    def modules_payload(self, status):
        status = _resolve_status(status)
        return {
            'modules': [
                self.module_snapshot(name, status)
                for name in MODULE_ORDER
            ],
            'nav_available': bool(status.get('nav_available')),
        }

    def control(self, name, action, status):
        if name not in MODULES or action not in MODULE_ACTIONS:
            raise ModuleControlError('未知模块或操作', 404)

        status = _resolve_status(status)
        snapshot = self.module_snapshot(name, status)
        if action == 'start':
            if snapshot['managed']:
                return snapshot
            if snapshot['state'] == 'external':
                raise ModuleControlError(
                    f"{snapshot['label']}由外部进程运行，未重复启动", 409)
        else:
            if not snapshot['managed']:
                raise ModuleControlError(
                    f"{snapshot['label']}不是由网页服务启动，不能在此停止", 409)
            if name in ('base', 'lidar') and status.get('nav_available'):
                raise ModuleControlError(
                    'NAV2 正在运行，请先手动停止 NAV2', 409)

        result = self._run(
            ['sudo', '-n', SYSTEMCTL, action, MODULES[name]['service']],
            25,
            f"{snapshot['label']}操作",
        )
        if result.returncode != 0:
            detail = (result.stderr or result.stdout or '').strip()
            raise ModuleControlError(
                _bounded(detail) or f"{snapshot['label']}操作失败")
        return self.module_snapshot(name, status)

    def control_all(self, action, status):
        if action not in BULK_ACTIONS:
            raise ModuleControlError('未知批量操作', 404)
        if action == 'stop' and _resolve_status(status).get('nav_available'):
            raise ModuleControlError(
                'NAV2 正在运行，请先手动停止 NAV2', 409)

        names = (MODULE_ORDER if action == 'start'
                 else tuple(reversed(MODULE_ORDER)))
        results = []
        for name in names:
            snapshot = self.module_snapshot(name, status)
            if action == 'start' and (
                    snapshot['managed']
                    or snapshot['state'] == 'external'):
                results.append(snapshot)
                continue
            if action == 'stop' and not snapshot['managed']:
                results.append(snapshot)
                continue
            results.append(self.control(name, action, status))
        return results

    def module_logs(self, name, lines):
        config = self._module(name)
        try:
            line_count = int(lines)
        except (TypeError, ValueError) as error:
            raise ModuleControlError('日志行数无效', 400) from error
        line_count = max(MIN_LOG_LINES, min(line_count, MAX_LOG_LINES))
        result = self._run([
            JOURNALCTL, '-u', config['service'],
            '-n', str(line_count), '--no-pager', '-o', 'short-iso',
        ], 8, '读取模块日志')
        if result.returncode != 0:
            detail = (result.stderr or '读取模块日志失败').strip()
            raise ModuleControlError(_bounded(detail))
        return _bounded(result.stdout)

    def profile_snapshot(self, name, status):
        if name not in PROFILE_UNITS:
            raise ModuleControlError('未知 profile', 404)
        units = {}
        all_active = True
        for unit in PROFILE_UNITS[name]:
            properties = self.service_properties(unit)
            active = properties['ActiveState'] in (
                'active', 'activating', 'deactivating')
            all_active = all_active and properties['ActiveState'] == 'active'
            units[unit] = {
                'active_state': properties['ActiveState'],
                'sub_state': properties['SubState'],
                'active': active,
            }
        return {
            'name': name,
            'units': units,
            'active': all_active,
            'ready': all_active and profile_ready(name, status),
        }

    def profiles_payload(self, status):
        return {
            'profiles': [
                self.profile_snapshot(name, status)
                for name in PROFILE_UNITS
            ],
        }

    def control_profile(self, name, action, status):
        if name not in PROFILE_UNITS or action not in PROFILE_ACTIONS:
            raise ModuleControlError('未知 profile 或操作', 404)
        for unit in PROFILE_UNITS[name]:
            self.control_unit(unit, action)
        return self.profile_snapshot(name, status)

    def control_unit(self, unit, action):
        if unit not in ALL_PROFILE_UNITS or action not in PROFILE_ACTIONS:
            raise ModuleControlError('未知 profile 单元或操作', 404)
        result = self._run(
            ['sudo', '-n', SYSTEMCTL, action, unit],
            25,
            f'{unit} {action}',
        )
        if result.returncode != 0:
            detail = (result.stderr or result.stdout or '').strip()
            raise ModuleControlError(
                _bounded(detail) or f'{unit} {action} 失败')
