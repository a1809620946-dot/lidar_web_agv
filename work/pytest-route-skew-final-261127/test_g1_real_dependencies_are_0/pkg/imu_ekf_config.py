#!/usr/bin/env python3
"""Check, patch and roll back the vendor EKF/launch files.

The board copy of ``turn_on_wheeltec_robot`` is not part of this repository, so
the only reproducible way to change it is a small idempotent patcher:

* ``--check``    read-only; prints hashes and a semantic diff;
* ``--apply``    writes backups + manifest, then replaces both files
  atomically;
* ``--rollback`` restores the exact original bytes recorded in the manifest.

The patcher never reconstructs the vendor YAML from a snapshot.  It edits the
live text, re-parses the result and refuses to continue if any anchor is
missing, ambiguous, or the remaining parameters changed.
"""

import argparse
from dataclasses import dataclass
import hashlib
import json
import os
import re
import stat
import sys
import tempfile
import time

import yaml


DEFAULT_EKF_PATH = (
    '/home/wheeltec/wheeltec_ros2/src/turn_on_wheeltec_robot/'
    'config/ekf.yaml')
DEFAULT_LAUNCH_PATH = (
    '/home/wheeltec/wheeltec_ros2/src/turn_on_wheeltec_robot/'
    'launch/turn_on_wheeltec_robot.launch.py')

TARGET_IMU_TOPIC = '/imu/data_ekf'
TARGET_IMU_CONFIG = [False] * 15
TARGET_IMU_CONFIG[11] = True          # gyro z in EKF
TARGET_ODOM_CONFIG = [False] * 15
TARGET_ODOM_CONFIG[6] = True          # vx
TARGET_ODOM_CONFIG[7] = True          # vy
# odom zero-based index 11 (vyaw) stays False.

# The vendor gate was tuned for a filter that also fused the IMU's absolute
# yaw.  With only the gyro rate left, R_gz is ~4e-7, the state covariance of
# the rate collapses to the same order, and every real rotation sample then
# shows a Mahalanobis distance of 1e5..1e7 and is thrown away.  The EKF then
# integrates only a fraction of the turn (measured: 29 deg out of 123 deg),
# which is what makes the heading controller spin.  Open the gate wide enough
# for any plausible rotation while still rejecting absurd gyro spikes
# (>2.8 rad/s at R_gz = 4e-7).
TARGET_IMU_TWIST_REJECTION = 1.0e7

MANIFEST_NAME = 'manifest.json'

NODE_BLOCK = """    imu_bias_filter = launch_ros.actions.Node(
            package='simple_follower_ros2',
            executable='imu_bias_filter',
            name='imu_bias_filter',
            output='screen',
    )

"""


class ConfigError(RuntimeError):
    """Raised when the live files do not match the expected structure."""


@dataclass
class FilePlan:
    path: str
    original: bytes
    patched: bytes
    mode: int
    changed: bool

    @property
    def sha_original(self):
        return hashlib.sha256(self.original).hexdigest()

    @property
    def sha_patched(self):
        return hashlib.sha256(self.patched).hexdigest()


def sha256_bytes(data):
    return hashlib.sha256(data).hexdigest()


def sha256_file(path):
    try:
        with open(path, 'rb') as handle:
            return hashlib.sha256(handle.read()).hexdigest()
    except OSError:
        return None


def _read_bytes(path):
    try:
        with open(path, 'rb') as handle:
            return handle.read()
    except OSError as error:
        raise ConfigError(f'cannot read {path}: {error}') from error


def _decode(data, path):
    try:
        return data.decode('utf-8')
    except UnicodeDecodeError as error:
        raise ConfigError(f'{path} is not UTF-8: {error}') from error


def _atomic_write(path, data, mode=None):
    """Write bytes through a sibling temporary file and ``os.replace``."""

    directory = os.path.dirname(os.path.abspath(path)) or '.'
    descriptor, temporary = tempfile.mkstemp(
        prefix='.' + os.path.basename(path) + '.', dir=directory)
    try:
        with os.fdopen(descriptor, 'wb') as handle:
            handle.write(data)
            handle.flush()
            os.fsync(handle.fileno())
        if mode is not None:
            os.chmod(temporary, stat.S_IMODE(mode))
        os.replace(temporary, path)
        try:
            dir_fd = os.open(directory, os.O_RDONLY)
        except OSError:
            dir_fd = None
        if dir_fd is not None:
            try:
                os.fsync(dir_fd)
            finally:
                os.close(dir_fd)
    except BaseException:
        try:
            os.unlink(temporary)
        except OSError:
            pass
        raise


# ----------------------------------------------------------------------
# YAML helpers
# ----------------------------------------------------------------------
def load_ekf_parameters(text, source='ekf.yaml'):
    try:
        document = yaml.safe_load(text)
    except yaml.YAMLError as error:
        raise ConfigError(f'{source}: invalid YAML: {error}') from error
    if not isinstance(document, dict):
        raise ConfigError(f'{source}: top level is not a mapping')
    node = document.get('ekf_filter_node')
    if not isinstance(node, dict):
        raise ConfigError(f'{source}: missing ekf_filter_node')
    parameters = node.get('ros__parameters')
    if not isinstance(parameters, dict):
        raise ConfigError(f'{source}: missing ekf_filter_node/ros__parameters')
    return parameters


def _validate_bool_list(parameters, key):
    value = parameters.get(key)
    if not isinstance(value, list) or len(value) != 15:
        raise ConfigError(f'{key} must be a list of 15 booleans')
    if any(not isinstance(item, bool) for item in value):
        raise ConfigError(f'{key} must contain only booleans')
    return list(value)


def validate_target_parameters(parameters, source='ekf.yaml'):
    """Validate the complete 15-item semantics, not a single boolean."""

    imu_config = _validate_bool_list(parameters, 'imu0_config')
    odom_config = _validate_bool_list(parameters, 'odom0_config')
    if imu_config != TARGET_IMU_CONFIG:
        raise ConfigError(
            f'{source}: imu0_config is not the target: {imu_config}')
    if odom_config != TARGET_ODOM_CONFIG:
        raise ConfigError(
            f'{source}: odom0_config is not the target: {odom_config}')
    if parameters.get('imu0') != TARGET_IMU_TOPIC:
        raise ConfigError(
            f'{source}: imu0 is {parameters.get("imu0")!r}, '
            f'expected {TARGET_IMU_TOPIC!r}')
    if parameters.get('imu0_differential') is not False:
        raise ConfigError(f'{source}: imu0_differential must stay false')
    threshold = parameters.get('imu0_twist_rejection_threshold')
    if not isinstance(threshold, (int, float)):
        raise ConfigError(
            f'{source}: imu0_twist_rejection_threshold must be numeric')
    if float(threshold) != TARGET_IMU_TWIST_REJECTION:
        raise ConfigError(
            f'{source}: imu0_twist_rejection_threshold is {threshold!r}, '
            f'expected {TARGET_IMU_TWIST_REJECTION!r}')
    return imu_config, odom_config


def _format_config(key, values, indent):
    prefix = f'{indent}{key}: ['
    pad = ' ' * (len(indent) + len(key) + 2)
    rows = []
    for start in range(0, 15, 3):
        rows.append(', '.join(
            'true' if item else 'false' for item in values[start:start + 3]))
    return (prefix + rows[0] + ',\n'
            + ',\n'.join(pad + row for row in rows[1:]) + ']')


def _replace_config_block(text, key, values):
    pattern = re.compile(
        r'(?m)^(?P<indent>[ \t]*)' + re.escape(key) + r':[ \t]*\[[^\]]*\]')
    matches = list(pattern.finditer(text))
    if len(matches) != 1:
        raise ConfigError(
            f'{key}: expected exactly one block, found {len(matches)}')
    match = matches[0]
    indent = match.group('indent')
    replacement = _format_config(key, values, indent)
    return text[:match.start()] + replacement + text[match.end():]


def _replace_imu_topic(text):
    pattern = re.compile(
        r'(?m)^(?P<indent>[ \t]*imu0:[ \t]*)'
        r'(?P<value>[^\s#]+)(?P<comment>[^\n]*)$')
    matches = list(pattern.finditer(text))
    if len(matches) != 1:
        raise ConfigError(
            f'imu0: expected exactly one entry, found {len(matches)}')
    match = matches[0]
    return (text[:match.start('value')] + TARGET_IMU_TOPIC
            + text[match.end('value'):])


def _replace_twist_threshold(text):
    pattern = re.compile(
        r'(?m)^(?P<indent>[ \t]*)imu0_twist_rejection_threshold:'
        r'[ \t]*(?P<value>[0-9.eE+-]+)(?P<comment>[^\n]*)$')
    matches = list(pattern.finditer(text))
    if len(matches) != 1:
        raise ConfigError(
            'imu0_twist_rejection_threshold: expected exactly one entry, '
            f'found {len(matches)}')
    match = matches[0]
    rendered = f'{TARGET_IMU_TWIST_REJECTION:.1e}'
    return (text[:match.start('value')] + rendered
            + text[match.end('value'):])


def _parameters_without_inputs(parameters):
    copy = dict(parameters)
    for key in ('imu0', 'imu0_config', 'odom0_config',
                'imu0_twist_rejection_threshold'):
        copy.pop(key, None)
    return copy


def patch_ekf_text(text, source='ekf.yaml'):
    """Return ``(patched_text, changed)`` for the EKF YAML."""

    original = load_ekf_parameters(text, source)
    _validate_bool_list(original, 'imu0_config')
    _validate_bool_list(original, 'odom0_config')

    threshold = original.get('imu0_twist_rejection_threshold')
    already = (
        original.get('imu0') == TARGET_IMU_TOPIC
        and list(original.get('imu0_config')) == TARGET_IMU_CONFIG
        and list(original.get('odom0_config')) == TARGET_ODOM_CONFIG
        and isinstance(threshold, (int, float))
        and float(threshold) == TARGET_IMU_TWIST_REJECTION)
    if already:
        validate_target_parameters(original, source)
        return text, False

    patched = _replace_imu_topic(text)
    patched = _replace_config_block(
        patched, 'imu0_config', TARGET_IMU_CONFIG)
    patched = _replace_config_block(
        patched, 'odom0_config', TARGET_ODOM_CONFIG)
    patched = _replace_twist_threshold(patched)

    try:
        after = load_ekf_parameters(patched, source)
    except ConfigError:
        raise
    validate_target_parameters(after, source)
    if (_parameters_without_inputs(after)
            != _parameters_without_inputs(original)):
        raise ConfigError(f'{source}: unrelated parameters changed')
    return patched, True


# ----------------------------------------------------------------------
# Launch helpers
# ----------------------------------------------------------------------
def patch_launch_text(text, source='turn_on_wheeltec_robot.launch.py'):
    """Return ``(patched_text, changed)`` for the vendor launch file."""

    has_node = 'executable=\'imu_bias_filter\'' in text
    has_action = 'ld.add_action(imu_bias_filter)' in text
    if has_node or has_action:
        if not (has_node and has_action):
            raise ConfigError(
                f'{source}: partial imu_bias_filter patch; refusing to guess')
        try:
            compile(text, source, 'exec')
        except SyntaxError as error:
            raise ConfigError(f'{source}: patched launch is not valid: '
                              f'{error}') from error
        return text, False

    if 'import launch_ros.actions' not in text:
        raise ConfigError(
            f'{source}: missing "import launch_ros.actions" anchor')

    action_anchor = '    ld.add_action(robot_ekf)\n'
    if text.count(action_anchor) != 1:
        raise ConfigError(
            f'{source}: expected exactly one "{action_anchor.strip()}"')
    ld_anchor = '    ld = LaunchDescription()\n'
    if text.count(ld_anchor) != 1:
        raise ConfigError(
            f'{source}: expected exactly one "ld = LaunchDescription()"')

    patched = text.replace(ld_anchor, NODE_BLOCK + ld_anchor)
    patched = patched.replace(
        action_anchor, '    ld.add_action(imu_bias_filter)\n' + action_anchor)
    try:
        compile(patched, source, 'exec')
    except SyntaxError as error:
        raise ConfigError(f'{source}: patched launch is not valid: '
                          f'{error}') from error
    return patched, True


# ----------------------------------------------------------------------
# Plans, check, apply, rollback
# ----------------------------------------------------------------------
def build_plans(ekf_path=DEFAULT_EKF_PATH, launch_path=DEFAULT_LAUNCH_PATH):
    ekf_bytes = _read_bytes(ekf_path)
    launch_bytes = _read_bytes(launch_path)
    ekf_text = _decode(ekf_bytes, ekf_path)
    launch_text = _decode(launch_bytes, launch_path)

    patched_ekf, ekf_changed = patch_ekf_text(ekf_text, ekf_path)
    patched_launch, launch_changed = patch_launch_text(
        launch_text, launch_path)

    ekf_mode = os.stat(ekf_path).st_mode
    launch_mode = os.stat(launch_path).st_mode
    return (
        FilePlan(
            path=ekf_path,
            original=ekf_bytes,
            patched=patched_ekf.encode('utf-8'),
            mode=ekf_mode,
            changed=ekf_changed),
        FilePlan(
            path=launch_path,
            original=launch_bytes,
            patched=patched_launch.encode('utf-8'),
            mode=launch_mode,
            changed=launch_changed),
    )


def diff_summary(ekf_plan, launch_plan):
    """Human-readable list of semantic changes."""

    before = load_ekf_parameters(
        _decode(ekf_plan.original, ekf_plan.path), ekf_plan.path)
    after = load_ekf_parameters(
        _decode(ekf_plan.patched, ekf_plan.path), ekf_plan.path)
    lines = []
    if before.get('imu0') != after.get('imu0'):
        lines.append(
            f"imu0: {before.get('imu0')} -> {after.get('imu0')}")
    for key in ('imu0_config', 'odom0_config'):
        old = list(before.get(key) or [])
        new = list(after.get(key) or [])
        changed = [str(index) for index, pair in enumerate(zip(old, new))
                   if pair[0] != pair[1]]
        if changed:
            lines.append(f'{key}: changed indices [{", ".join(changed)}]')
    if (before.get('imu0_twist_rejection_threshold')
            != after.get('imu0_twist_rejection_threshold')):
        lines.append(
            'imu0_twist_rejection_threshold: '
            f'{before.get("imu0_twist_rejection_threshold")} -> '
            f'{after.get("imu0_twist_rejection_threshold")}')
    if launch_plan.changed:
        lines.append('launch: add imu_bias_filter Node before robot_ekf')
    return lines or ['already patched; no changes']


def check(ekf_path=DEFAULT_EKF_PATH, launch_path=DEFAULT_LAUNCH_PATH):
    ekf_plan, launch_plan = build_plans(ekf_path, launch_path)
    return {
        'ekf': {
            'path': ekf_plan.path,
            'sha256': ekf_plan.sha_original,
            'target_sha256': ekf_plan.sha_patched,
            'changed': ekf_plan.changed,
        },
        'launch': {
            'path': launch_plan.path,
            'sha256': launch_plan.sha_original,
            'target_sha256': launch_plan.sha_patched,
            'changed': launch_plan.changed,
        },
        'patched': not ekf_plan.changed and not launch_plan.changed,
        'diff': diff_summary(ekf_plan, launch_plan),
    }


def _manifest_path(backup_dir):
    return os.path.join(backup_dir, MANIFEST_NAME)


def _backup_name(index, path):
    stem = os.path.basename(path)
    return f'{index}-{stem}.orig'


def _load_manifest(backup_dir):
    path = _manifest_path(backup_dir)
    try:
        with open(path, 'r', encoding='utf-8') as handle:
            manifest = json.load(handle)
    except OSError as error:
        raise ConfigError(f'cannot read manifest {path}: {error}') from error
    except ValueError as error:
        raise ConfigError(f'invalid manifest {path}: {error}') from error
    if not isinstance(manifest, dict) or not isinstance(
            manifest.get('files'), list):
        raise ConfigError(f'invalid manifest {path}')
    return manifest


def apply(ekf_path=DEFAULT_EKF_PATH, launch_path=DEFAULT_LAUNCH_PATH,
          backup_dir=None):
    """Patch both files, restoring the first if the second write fails."""

    if not backup_dir:
        raise ConfigError('--apply requires --backup-dir')
    os.makedirs(backup_dir, exist_ok=True)
    plans = build_plans(ekf_path, launch_path)
    changed = [plan for plan in plans if plan.changed]
    if not changed:
        return {'status': 'already-applied', 'backup_dir': backup_dir,
                'files': []}
    manifest_path = _manifest_path(backup_dir)
    if os.path.exists(manifest_path):
        raise ConfigError(
            f'{manifest_path} already exists; use a fresh --backup-dir')

    entries = []
    written = []
    try:
        for index, plan in enumerate(plans):
            if not plan.changed:
                continue
            backup = os.path.join(
                backup_dir, _backup_name(index, plan.path))
            _atomic_write(backup, plan.original, plan.mode)
            entries.append({
                'path': plan.path,
                'backup': backup,
                'sha256_original': plan.sha_original,
                'sha256_patched': plan.sha_patched,
                'mode': stat.S_IMODE(plan.mode),
            })
            written.append(plan)
            _atomic_write(plan.path, plan.patched, plan.mode)
    except BaseException:
        for plan in reversed(written):
            try:
                _atomic_write(plan.path, plan.original, plan.mode)
            except OSError:
                pass
        raise

    manifest = {
        'schema': 's100.imu_ekf_patch/1',
        'created_at': time.strftime('%Y-%m-%dT%H:%M:%S%z'),
        'ekf_path': ekf_path,
        'launch_path': launch_path,
        'files': entries,
    }
    _atomic_write(
        manifest_path,
        (json.dumps(manifest, indent=2, ensure_ascii=False) + '\n').encode(
            'utf-8'))
    return {
        'status': 'applied',
        'backup_dir': backup_dir,
        'manifest': manifest_path,
        'files': entries,
    }


def rollback(backup_dir=None):
    """Restore the exact original bytes if the live files are still patched."""

    if not backup_dir:
        raise ConfigError('--rollback requires --backup-dir')
    manifest = _load_manifest(backup_dir)
    pending = []
    for entry in manifest['files']:
        path = entry['path']
        current = _read_bytes(path)
        current_sha = sha256_bytes(current)
        if current_sha == entry['sha256_original']:
            continue
        if current_sha != entry['sha256_patched']:
            raise ConfigError(
                f'{path} changed after patching; refusing to overwrite '
                f'({current_sha})')
        original = _read_bytes(entry['backup'])
        if sha256_bytes(original) != entry['sha256_original']:
            raise ConfigError(
                f'backup {entry["backup"]} does not match its manifest hash')
        pending.append((path, original, int(entry['mode'])))

    for path, original, mode in pending:
        _atomic_write(path, original, mode)
    return {
        'status': 'rolled-back' if pending else 'already-original',
        'backup_dir': backup_dir,
        'files': [path for path, _data, _mode in pending],
    }


def print_check(result):
    print('EKF configuration check (read-only)')
    for name in ('ekf', 'launch'):
        item = result[name]
        print(f'  {name}: {item["path"]}')
        print(f'    current sha256: {item["sha256"]}')
        print(f'    target  sha256: {item["target_sha256"]}')
        print(f'    needs change  : {item["changed"]}')
    print('  diff:')
    for line in result['diff']:
        print(f'    - {line}')
    print(f'  already patched: {result["patched"]}')


def main(argv=None):
    parser = argparse.ArgumentParser(
        description='Check/patch/rollback the S100 EKF and vendor launch.')
    action = parser.add_mutually_exclusive_group(required=True)
    action.add_argument('--check', action='store_true', help='read-only check')
    action.add_argument('--apply', action='store_true', help='apply patch')
    action.add_argument(
        '--rollback', action='store_true', help='restore original bytes')
    parser.add_argument('--backup-dir', default=None)
    parser.add_argument('--ekf', default=DEFAULT_EKF_PATH)
    parser.add_argument('--launch', default=DEFAULT_LAUNCH_PATH)
    args = parser.parse_args(argv)

    try:
        if args.check:
            result = check(args.ekf, args.launch)
            print_check(result)
            # A structurally valid pair passes whether or not it still needs
            # the patch; only an invalid/ambiguous anchor is a failure.
            return 0
        if args.apply:
            result = apply(args.ekf, args.launch, args.backup_dir)
            print(json.dumps(result, indent=2, ensure_ascii=False))
            return 0
        result = rollback(args.backup_dir)
        print(json.dumps(result, indent=2, ensure_ascii=False))
        return 0
    except ConfigError as error:
        print(f'ERROR: {error}', file=sys.stderr)
        return 2


if __name__ == '__main__':
    sys.exit(main())
