from contextlib import closing
import fcntl
import json
import os
from pathlib import Path
import shutil
import signal
import sqlite3
import subprocess
import time
from urllib.request import urlopen


ROOT = Path('/home/wheeltec/s100-backups/plc-web-live-20261127')
LIVE = Path('/opt/s100/releases/impl-9198df038916d98d.6yb0Xz/src/simple_follower_ros2/simple_follower_ros2')
CANDIDATE = ROOT / 'candidate' / 'simple_follower_ros2'
BACKUP = ROOT / 'before-pg'
CANDIDATE_IMPL = 'impl-2afa0f65e59bc022'
PREVIOUS_IMPL = 'impl-473ea92840593c31'
FILES = (
    'web/workbench.js', 'web_backend/app.py', 'web_backend/site_service.py',
    'web_backend/conveyor_api.py', 'web_backend/plc_link.py',
    'implementation_manifest.json',
)


def get(path):
    with urlopen('http://127.0.0.1:8088' + path, timeout=2) as response:
        return json.load(response)


def verify_stationary():
    status = get('/api/v1/status')
    belt = status['conveyor']
    assert status['state'] in ('IDLE', 'DOCKED')
    assert not any(status.get(key) for key in (
        'mission_id', 'route_active', 'teleop_claimed', 'control_owner'))
    assert not (status.get('docking') or {}).get('active')
    assert not belt['manual_active'] and not (belt.get('task') or {}).get('active')
    assert all(belt['outputs'][channel] is False for channel in ('6', '7'))


def service():
    output = subprocess.check_output([
        'systemctl', 'show', 'station-web.service', '-p', 'MainPID', '-p', 'Restart',
    ], text=True)
    return dict(line.split('=', 1) for line in output.splitlines() if '=' in line)


def signal_restart():
    props = service()
    parent = int(props['MainPID'])
    if not parent:
        return 0
    assert props['Restart'] == 'always'
    children = subprocess.check_output(['pgrep', '-P', str(parent)], text=True).split()
    workers = [int(pid) for pid in children
               if b'/lib/simple_follower_ros2/station_web' in Path(f'/proc/{pid}/cmdline').read_bytes()]
    assert len(workers) == 1
    os.kill(workers[0], signal.SIGTERM)
    return parent


def verify_restart(previous_pid, expected):
    deadline = time.monotonic() + 24
    while time.monotonic() < deadline:
        try:
            pid = int(service()['MainPID'])
            if not pid or pid == previous_pid:
                time.sleep(.5)
                continue
            caps = get('/api/v1/capabilities')
            assert caps['implementation_id'] == expected, caps['implementation_id']
            if expected == CANDIDATE_IMPL:
                assert caps['default_profile'] == 'nav_line_stop_v25'
                assert caps['line_stop_v2']['ready'], caps['line_stop_v2']['blockers']
                assert get('/api/v1/plc-link')['job'] is None
                assert get('/api/v1/motion/readiness')['default_profile'] == 'nav_line_stop_v25'
            return pid
        except OSError:
            time.sleep(.5)
    raise RuntimeError('Station Web did not restart within the verification window')


def replace(source, target):
    temporary = target.with_name(target.name + '.plc-new')
    shutil.copy2(source, temporary)
    temporary.replace(target)


def switch():
    assert get('/api/v1/capabilities')['implementation_id'] == PREVIOUS_IMPL
    verify_stationary()
    BACKUP.mkdir(mode=0o700)
    for name in FILES:
        current = LIVE / name
        if current.exists():
            destination = BACKUP / name
            destination.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(current, destination)
    site = Path('/home/wheeltec/s100_data/state.db')
    with closing(sqlite3.connect(site.as_uri() + '?mode=ro', uri=True)) as db:
        with closing(sqlite3.connect(BACKUP / 'state.db')) as snapshot:
            db.backup(snapshot)
            assert snapshot.execute('pragma quick_check').fetchone()[0] == 'ok'
    verify_stationary()
    changed = []
    try:
        for name in FILES:
            replace(CANDIDATE / name, LIVE / name)
            changed.append(name)
        verify_stationary()
        previous = signal_restart()
        pid = verify_restart(previous, CANDIDATE_IMPL)
        print(f'{CANDIDATE_IMPL} · station-web PID {previous} -> {pid}', flush=True)
        print(BACKUP, flush=True)
    except BaseException:
        print('Restoring previous Web release', flush=True)
        for name in changed:
            original = BACKUP / name
            if original.exists():
                replace(original, LIVE / name)
            else:
                (LIVE / name).replace(BACKUP / ('removed-' + Path(name).name))
        previous = signal_restart()
        print('Restored PID', verify_restart(previous, PREVIOUS_IMPL), flush=True)
        raise


with open('/tmp/s100-source-deployment.lock', 'a') as lease:
    fcntl.flock(lease, fcntl.LOCK_EX | fcntl.LOCK_NB)
    switch()
