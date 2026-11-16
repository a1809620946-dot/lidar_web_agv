#!/usr/bin/env python3
"""Plan 112 formal G2: board-side read-only acceptance checks.

Runs ON THE BOARD as the wheeltec user.  It never starts/stops a service, never
publishes a velocity and only reads the live tree/database/journal.  The
restart itself is performed by the deployment orchestrator via a controlled
SIGTERM to the station_web process (systemd Restart=always brings it back).

Phases:
  observe  collect facts only
  disk     verify the on-disk tree equals the expected candidate identity
  post     full formal-G2 acceptance (in-process identity, disk, logs, DB,
           service, no motion, optional worst-slice benchmark)
  rollback verify a rollback target is healthy (disk identity optional)

Usage:
  python3 verify-formal-g2.py --phase post --expected-id impl-9480b43a9e6f167f \
      --expected-manifest-sha <sha> --since-epoch <epoch> --bench \
      --out /tmp/g2/post.json
"""

import argparse
import hashlib
import json
import os
import re
import sqlite3
import subprocess
import sys
import time
import urllib.request
from pathlib import Path

BUILD_ROOT = Path('/home/wheeltec/wheeltec_ros2/build/simple_follower_ros2')
LIVE_DB = Path('/home/wheeltec/s100_data/state.db')
LIVE_CONFIG = Path('/home/wheeltec/s100_data/docking_debug.json')
SERVICE = 'station-web.service'
BASE_URL = 'http://127.0.0.1:8088'

FIELD_CASES = (
    ('9d02b8853fc7', 0.8440886735916138, -0.005095904227346182,
     -2.2514923160711002),
    ('8ff635c3bb2f', 0.781934380531311, 0.006516586523503065,
     -3.259625656077767),
    ('06201429e516', 0.8267053365707397, 0.02092912793159485,
     -4.521100306129271),
)
VIEW = {'intrinsics': {'fx': 285.1711, 'fy': 285.1711,
                       'cx': 159.5, 'cy': 119.5},
        'width': 320, 'height': 240}


def sha256_file(path):
    digest = hashlib.sha256()
    with open(path, 'rb') as handle:
        for chunk in iter(lambda: handle.read(1 << 20), b''):
            digest.update(chunk)
    return digest.hexdigest()


def run(cmd, timeout=25):
    try:
        completed = subprocess.run(
            cmd, capture_output=True, text=True, timeout=timeout)
        return {'returncode': completed.returncode,
                'stdout': completed.stdout,
                'stderr': completed.stderr}
    except subprocess.TimeoutExpired as error:
        return {'returncode': -1, 'stdout': error.stdout or '',
                'stderr': 'timeout: %r' % (error,)}


def service_snapshot():
    completed = run(['systemctl', 'show', SERVICE, '-p', 'ActiveState',
                     '-p', 'SubState', '-p', 'MainPID', '-p', 'NRestarts',
                     '-p', 'ActiveEnterTimestamp', '-p', 'Restart'])
    result = {}
    for line in completed['stdout'].splitlines():
        if '=' in line:
            key, value = line.split('=', 1)
            result[key] = value
    return result


def http_json(path, timeout=6):
    try:
        with urllib.request.urlopen(BASE_URL + path, timeout=timeout) as reply:
            return json.loads(reply.read().decode('utf-8'))
    except Exception as error:  # noqa: BLE001 - reported as data
        return {'_error': repr(error)}


def process_start(pid):
    try:
        fields = Path('/proc/%d/stat' % int(pid)).read_text().split()
        start_ticks = int(fields[21])
        hertz = os.sysconf('SC_CLK_TCK')
        uptime_s = float(Path('/proc/uptime').read_text().split()[0])
        derived = (time.time() - (uptime_s - start_ticks / float(hertz)))
        return {
            'pid': int(pid),
            'derived_start_epoch': round(derived, 3),
            'derived_start_local': time.strftime(
                '%Y-%m-%d %H:%M:%S', time.localtime(derived)),
        }
    except (OSError, ValueError, IndexError) as error:
        return {'pid': int(pid), 'error': repr(error)}


def process_lines(pattern):
    completed = run(['pgrep', '-af', pattern])
    rows = []
    for line in completed['stdout'].splitlines():
        if line.strip() and 'pgrep' not in line:
            rows.append(line.strip())
    return rows


def journal_since(epoch, lines=400):
    completed = run(
        ['journalctl', '-u', SERVICE, '--since', '@%d' % int(epoch),
         '--no-pager', '-n', str(lines)], timeout=30)
    return {
        'returncode': completed['returncode'],
        'lines': completed['stdout'].splitlines(),
        'stderr': completed['stderr'][-1000:],
    }


def disk_identity():
    sys.path.insert(0, str(BUILD_ROOT))
    from simple_follower_ros2 import implementation_id  # noqa: E402

    root = BUILD_ROOT / 'simple_follower_ros2'
    manifest = root / implementation_id.MANIFEST_NAME
    declared = implementation_id.load_declared(root=str(root))
    return {
        'import_root': str(BUILD_ROOT),
        'package_dir': str(implementation_id.package_dir()),
        'resolved_package_dir': str(
            Path(implementation_id.package_dir()).resolve()),
        'implementation_id': implementation_id.compute_implementation_id(
            root=str(root)),
        'declared_implementation_id': (declared or {}).get(
            'implementation_id'),
        'declared_match': bool(
            declared
            and declared.get('implementation_id')
            == implementation_id.compute_implementation_id(root=str(root))),
        'dirty_files': implementation_id.dirty_files(root=str(root)),
        'unexpected_files': implementation_id.unexpected_files(root=str(root)),
        'missing_files': implementation_id.missing_files(root=str(root)),
        'file_count': len(implementation_id._discover(root)),
        'manifest_sha256': sha256_file(manifest) if manifest.is_file() else '',
        'module_sha256': sha256_file(implementation_id.__file__),
    }


def db_facts():
    try:
        connection = sqlite3.connect(
            'file:%s?mode=ro' % LIVE_DB.as_posix(), uri=True, timeout=10)
        connection.row_factory = sqlite3.Row
        try:
            columns = [row['name'] for row in connection.execute(
                'PRAGMA table_info(missions)')]
            return {
                'user_version': int(connection.execute(
                    'PRAGMA user_version').fetchone()[0]),
                'integrity_check': str(connection.execute(
                    'PRAGMA integrity_check').fetchone()[0]),
                'missions': int(connection.execute(
                    'SELECT count(*) FROM missions').fetchone()[0]),
                'events': int(connection.execute(
                    'SELECT count(*) FROM events').fetchone()[0]),
                'has_root_cause': 'root_cause' in columns,
                'mission_columns': len(columns),
            }
        finally:
            connection.close()
    except Exception as error:  # noqa: BLE001
        return {'_error': repr(error)}


def benchmark():
    sys.path.insert(0, str(BUILD_ROOT))
    from simple_follower_ros2 import docking_pose_control as planner

    config = json.loads(LIVE_CONFIG.read_text(encoding='utf-8'))['config']
    cases = []
    for run_id, distance, lateral, yaw in FIELD_CASES:
        quick = []
        for _ in range(3):
            planner.plan(config, distance, lateral, yaw, view=VIEW,
                         budget={'enabled': False})
        for _ in range(100):
            started = time.perf_counter()
            planner.plan(config, distance, lateral, yaw, view=VIEW,
                         budget={'enabled': False})
            quick.append((time.perf_counter() - started) * 1000.)
        search = planner.ExpandedSearch(
            config, {'distance': distance, 'lateral': lateral,
                     'yaw_deg': yaw}, view=VIEW)
        slices = []
        while not search.done and len(slices) < 200:
            started = time.perf_counter()
            search.advance(0.004)
            slices.append((time.perf_counter() - started) * 1000.)
        ordered = sorted(slices)
        quick_ordered = sorted(quick)
        cases.append({
            'run_id': run_id,
            'quick_p95_ms': round(quick_ordered[int(0.95 * (len(quick) - 1))], 3),
            'quick_max_ms': round(max(quick), 3),
            'slice_ticks': len(slices),
            'slice_p95_ms': round(
                ordered[int(0.95 * (len(ordered) - 1))], 3),
            'slice_max_ms': round(max(slices), 3),
            'found': search.best() is not None,
            'checked': search.checked,
        })
    ok = all(case['found'] and case['slice_max_ms'] < 10.0
             and case['quick_p95_ms'] < 50.0 for case in cases)
    return {'cases': cases, 'ok': ok}


def collect(args):
    service = service_snapshot()
    main_pid = service.get('MainPID') or ''
    result = {
        'phase': args.phase,
        'at': time.strftime('%Y-%m-%dT%H:%M:%S%z'),
        'epoch': round(time.time(), 3),
        'uptime': open('/proc/uptime', encoding='utf-8').read().split()[0],
        'loadavg': open('/proc/loadavg', encoding='utf-8').read().split()[:3],
        'service': service,
        'main_process': (process_start(main_pid)
                         if str(main_pid).isdigit() else {}),
        'http': {
            'health': http_json('/api/v1/health'),
            'capabilities': http_json('/api/v1/capabilities'),
            'status': http_json('/api/v1/status'),
        },
        'disk': disk_identity(),
        'db': db_facts(),
        'motion_processes': process_lines(
            'teleop|controller_server|bt_navigator|velocity_smoother|'
            'nav2_controller'),
        'station_web_processes': process_lines(
            'install/simple_follower_ros2/lib/simple_follower_ros2/station_web'),
    }
    return result


def phase_checks(args, result):
    failures = []
    service = result['service']
    health = result['http']['health'] or {}
    status = result['http']['status'] or {}
    capabilities = result['http']['capabilities'] or {}
    disk = result['disk']
    db = result['db']

    if service.get('ActiveState') != 'active':
        failures.append('service not active: %r' % service.get('ActiveState'))
    if health.get('ok') is not True:
        failures.append('health not ok: %r' % health)
    if status.get('state') != 'IDLE':
        failures.append('state not IDLE: %r' % status.get('state'))
    if status.get('mission_id') is not None:
        failures.append('a mission is active: %r' % status.get('mission_id'))
    if status.get('nav_available') is not False:
        failures.append('nav_available is not False')
    if result['motion_processes']:
        failures.append('motion processes present: %r'
                        % result['motion_processes'])

    disk_checks = (
        disk['implementation_id'] == args.expected_id
        if args.expected_id else True,
        disk['declared_implementation_id'] == args.expected_id
        if args.expected_id else True,
        not disk['dirty_files'],
        not disk['unexpected_files'],
        not disk['missing_files'],
    )
    if args.phase in ('disk', 'post') and not all(disk_checks):
        failures.append('disk identity mismatch: %r' % {
            'id': disk['implementation_id'],
            'declared': disk['declared_implementation_id'],
            'dirty': disk['dirty_files'],
            'unexpected': disk['unexpected_files'],
            'missing': disk['missing_files'],
            'manifest_sha': disk['manifest_sha256'],
        })

    if args.phase == 'post':
        in_process = capabilities.get('implementation_id')
        if in_process != args.expected_id:
            failures.append(
                'in-process implementation_id %r != %r'
                % (in_process, args.expected_id))
        if db.get('user_version', 0) < 6:
            failures.append('db user_version < 6: %r'
                            % db.get('user_version'))
        if not db.get('has_root_cause'):
            failures.append('db missions.root_cause missing')
        if args.since_epoch:
            journal = journal_since(args.since_epoch)
            text = '\n'.join(journal['lines'])
            station_lines = [line for line in journal['lines']
                             if '[station_web]' in line]
            old_marker = len(re.findall(
                r'NO_REACHABLE_TERMINAL_POSE', text))
            result['journal_after_restart'] = {
                'returncode': journal['returncode'],
                'lines': len(journal['lines']),
                'station_web_lines': len(station_lines),
                'old_code_marker_count': old_marker,
                'tail': journal['lines'][-12:],
            }
            if journal['returncode'] != 0:
                failures.append('journalctl failed after restart')
            if not station_lines:
                failures.append('no new [station_web] log lines after restart')
            if old_marker:
                failures.append('old code marker seen after restart')
        if args.bench:
            result['bench'] = benchmark()
            if not result['bench']['ok']:
                failures.append('benchmark failed: %r' % result['bench'])
    if args.phase == 'rollback' and args.expected_disk_id:
        if disk['implementation_id'] != args.expected_disk_id:
            failures.append('rollback disk id %r != %r'
                            % (disk['implementation_id'],
                               args.expected_disk_id))

    result['checks'] = {'ok': not failures, 'failures': failures}
    result['ok'] = not failures
    return result


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--phase', required=True,
                        choices=('observe', 'disk', 'post', 'rollback'))
    parser.add_argument('--expected-id', default=None)
    parser.add_argument('--expected-disk-id', default=None)
    parser.add_argument('--expected-manifest-sha', default=None)
    parser.add_argument('--since-epoch', type=float, default=None)
    parser.add_argument('--bench', action='store_true')
    parser.add_argument('--out', required=True)
    args = parser.parse_args(argv)

    result = collect(args)
    result = phase_checks(args, result)
    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(result, ensure_ascii=False, indent=2),
                   encoding='utf-8')
    print(json.dumps({
        'phase': args.phase,
        'ok': result['ok'],
        'failures': result['checks']['failures'],
        'service': result['service'].get('ActiveState'),
        'main_pid': result['service'].get('MainPID'),
        'n_restarts': result['service'].get('NRestarts'),
        'state': (result['http']['status'] or {}).get('state'),
        'in_process_id': (result['http']['capabilities'] or {}).get(
            'implementation_id'),
        'disk_id': result['disk']['implementation_id'],
        'declared_id': result['disk']['declared_implementation_id'],
        'manifest_sha': result['disk']['manifest_sha256'],
        'db_user_version': result['db'].get('user_version'),
        'bench_max_ms': ([case['slice_max_ms']
                          for case in (result.get('bench') or {}).get(
                              'cases', [])] or None),
        'out': str(out),
    }, ensure_ascii=False, indent=2))
    return 0 if result['ok'] else 1


if __name__ == '__main__':
    sys.exit(main())
