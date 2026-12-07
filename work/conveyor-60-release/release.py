import hashlib
import importlib.util
from pathlib import Path
import shlex
import sys


release = Path(__file__).resolve().parent
repo = release.parents[1]
pkg = repo / 'board/simple_follower_ros2/simple_follower_ros2'
broker_spec = importlib.util.spec_from_file_location('broker', repo / 'scripts/g2-controlled-switch.py')
broker = importlib.util.module_from_spec(broker_spec)
broker_spec.loader.exec_module(broker)
host = '192.168.1.101'
key = str(Path.home() / '.ssh/s100_agv_ed25519')
board = broker.Board(host, 'wheeltec', key, timeout=60)

with broker.LocalDeploymentLock(host, 'wheeltec'), board.lease():
    staging = board.check('mkdir -p ~/s100-staging && mktemp -d ~/s100-staging/conveyor-60.XXXXXX').strip()
    (release / 'stage.txt').write_text(staging, encoding='ascii')
    q = shlex.quote(staging)
    board.check(f"mkdir -p {q}/web")
    print('release staging:', staging, flush=True)
    remote_pkg = '~/wheeltec_ros2/src/simple_follower_ros2/simple_follower_ros2'
    live = board.check(f'cd {remote_pkg} && sha256sum conveyor_manual.py conveyor_control.py web/docking.js web/index.html implementation_manifest.json')
    expected = {name: release / "live" / name for name in ('conveyor_manual.py', 'conveyor_control.py', 'web/docking.js', 'web/index.html')}
    hashes = {name: digest for digest, name in (line.split() for line in live.splitlines())}
    for name, original in expected.items():
        if hashlib.sha256(original.read_bytes()).hexdigest() != hashes[name]:
            raise SystemExit(f'Board source changed since review: {name}')
    (release / 'live.sha').write_text(live, encoding='ascii', newline='\n')
    digests = [f'{hashlib.sha256((release / "candidate" / name).read_bytes()).hexdigest()}  {name}' for name in expected]
    (release / 'candidate.sha').write_text('\n'.join(digests) + '\n', encoding='ascii', newline='\n')
    for name in expected:
        board.scp(release / 'candidate' / name, staging + '/' + name)
    for name in ('activate.sh', 'verify_limits.py', 'live.sha', 'candidate.sha'):
        board.scp(release / name, staging + '/' + name)
    command = f'bash {q}/activate.sh {q}'
    print(board.check(command + ' stage', timeout=45).strip(), flush=True)
    print(board.check(command + ' activate', timeout=100).strip(), flush=True)
    board.scp_down(staging + '/live-verification.json', release / 'live-verification.json')
    board.scp_down(staging + '/health.json', release / 'health.json')
