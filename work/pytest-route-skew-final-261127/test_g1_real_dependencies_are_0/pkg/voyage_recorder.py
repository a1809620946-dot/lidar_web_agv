"""Opt-in, standalone no-image recorder. No publishers or vehicle services.

Prototype entry: python3 -m simple_follower_ros2.voyage_recorder --enable
--mission-id <id> --seconds 180. Run BEFORE an operator starts a test mission.
This version deliberately does not auto-start missions or hook the controller.
"""
from __future__ import annotations

import argparse
import json
import os
from pathlib import Path
import re
import shutil
import signal
import subprocess
import time
import uuid

from simple_follower_ros2.motion_trace import boot_id
from simple_follower_ros2.voyage_log import (
    DEFAULT_MIN_FREE, DEFAULT_QUOTA, SCHEMA, TOPICS, apply_cleanup,
    cleanup_plan, managed_root, pack_bag, storage_ready, tree_bytes, write_json,
)


def recorder_command(output, qos_file):
    return ['ros2', 'bag', 'record', '--storage', 'sqlite3',
            '--compression-mode', 'file', '--compression-format', 'zstd',
            '--compression-threads', '1', '--compression-queue-size', '2',
            '--max-bag-size', str(16 << 20), '--qos-profile-overrides-path', str(qos_file),
            '-o', str(output), *TOPICS]


def qos_overrides():
    qos = {t: dict(history='keep_last', depth=50, reliability='best_effort',
                   durability='volatile') for t in TOPICS}
    for t in ('/tf_static', '/map'):
        qos[t] = dict(history='keep_last', depth=10, reliability='reliable',
                      durability='transient_local')
    return qos


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--enable', action='store_true', help='explicit opt-in; default is disabled')
    parser.add_argument('--mission-id')
    parser.add_argument('--seconds', type=float, default=180)
    parser.add_argument('--root', default='~/s100_data/diagnostics/voyages')
    parser.add_argument('--quota-bytes', type=int, default=DEFAULT_QUOTA)
    parser.add_argument('--min-free-bytes', type=int, default=DEFAULT_MIN_FREE)
    parser.add_argument('--cleanup-old', action='store_true', help='allow bounded cleanup of this root only')
    args = parser.parse_args(argv)
    if not args.enable:
        print(json.dumps({'enabled': False, 'note': 'no processes or files created'}))
        return 0
    if os.name != 'posix':
        parser.error('live recording requires the Linux ROS board; offline packaging is portable')
    if not args.mission_id or not re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9_-]{0,95}', args.mission_id):
        parser.error('a safe --mission-id is required')
    if not 0 < args.seconds <= 3600 or args.quota_bytes <= 0 or args.min_free_bytes < 0:
        parser.error('invalid duration or storage limits')
    root = managed_root(Path(args.root).expanduser())
    if args.cleanup_old:
        apply_cleanup(root, cleanup_plan(root, quota=args.quota_bytes, min_free=args.min_free_bytes))
    health = storage_ready(root, quota=args.quota_bytes, min_free=args.min_free_bytes)
    if not health['ready']:
        print(json.dumps({'started': False, 'reason': 'storage_budget', **health}))
        return 2
    run = root/('run-'+uuid.uuid4().hex)
    run.mkdir()
    (run/'.active').touch()
    write_json(run/'qos.yaml', qos_overrides())
    start_wall, start_mono = time.time(), time.monotonic()
    context = dict(schema=SCHEMA, status='recording', mission_id=args.mission_id,
                   test_group_id=boot_id(), boot_id=boot_id(), started_wall=start_wall,
                   started_mono=start_mono, evidence_kind='live_passive_rosbag',
                   images_recorded=False, outcome='UNKNOWN', evidence_incomplete=True,
                   limitation='manual recording window; controller trace/metadata integration pending')
    write_json(run/'session.json', context)
    stop_reason, proc = 'duration_complete', None
    try:
        with (run/'recorder.log').open('wb') as output:
            proc = subprocess.Popen(recorder_command(run/'bag', run/'qos.yaml'),
                stdout=output, stderr=subprocess.STDOUT, start_new_session=True)
            while time.monotonic()-start_mono < args.seconds:
                if proc.poll() is not None:
                    stop_reason = 'recorder_exited'; break
                if not storage_ready(root, quota=args.quota_bytes,
                                     min_free=args.min_free_bytes)['ready']:
                    stop_reason = 'storage_guard'; break
                time.sleep(.5)
    except KeyboardInterrupt:
        stop_reason = 'operator_interrupted'
    except Exception as error:
        stop_reason = f'recorder_error: {error}'
    finally:
        if proc is not None and proc.poll() is None:
            os.killpg(proc.pid, signal.SIGINT)
            try:
                proc.wait(timeout=20)
            except subprocess.TimeoutExpired:
                os.killpg(proc.pid, signal.SIGTERM)
                try:
                    proc.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    os.killpg(proc.pid, signal.SIGKILL); proc.wait()
                stop_reason = 'recorder_finalize_timeout'
    context.update(finished_wall=time.time(), finished_mono=time.monotonic(),
                   stop_reason=stop_reason, recorder_returncode=proc.returncode if proc else None,
                   evidence_incomplete=True)
    # UNKNOWN outcome is always protected. No claim about delivery completeness
    # is made until controller lifecycle and recorder-loss diagnostics are linked.
    try:
        if not storage_ready(root, quota=args.quota_bytes, min_free=args.min_free_bytes,
                             reserve=tree_bytes(run/'bag')+(1 << 20))['ready']:
            raise RuntimeError('packaging reserve unavailable; original bag retained')
        result = pack_bag(run/'bag', run/'voyage.tar', context=context)
        context.update(archive_bytes=result['archive_bytes'], archive_sha256=result['archive_sha256'],
                       topic_counts=result['topic_counts'], missing_required_topics=result['missing_required_topics'])
        # Only this process's new bag, after round-trip/hash verification. No
        # historical directory is touched, and a packaging failure keeps it.
        bag = run/'bag'
        if bag.is_symlink() or bag.resolve().parent != run.resolve():
            raise RuntimeError('unsafe recording directory')
        if any(p.is_symlink() for p in bag.rglob('*')):
            raise RuntimeError('unexpected symlink in new bag')
        shutil.rmtree(bag)
    except Exception as error:
        context['pack_error'] = str(error)
    context['status'] = 'closed'
    write_json(run/'session.json', context)
    (run/'.active').unlink(missing_ok=True)
    print(json.dumps(context, ensure_ascii=False))
    return 0 if 'pack_error' not in context and stop_reason == 'duration_complete' else 1


if __name__ == '__main__':
    raise SystemExit(main())
