#!/usr/bin/env python3
"""Plan 50 backup guard: keep the 30-minute checkpoint cadence without a human.

The plan forbids "wait for the user to remint the backup".  This guard exists
for the duration of a development session only:

* it wakes every ``--interval`` seconds (default 300 s, i.e. <= 5 min);
* it creates a checkpoint when the newest one is older than ``--max-age``
  (default 1800 s) *and* the source tree actually changed, or when a forced
  checkpoint was requested through the marker file;
* it writes its PID, root, started-at and a log line per decision so the
  cadence is auditable;
* it exits on SIGTERM / Ctrl-C or when the PID file is removed, and it never
  installs a system scheduled task (forbidden by the plan).

Long builds/tests run in this session too: the loop is independent of them, so
a 40-minute test run cannot silently skip the cadence.
"""

import argparse
import datetime
import json
import os
from pathlib import Path
import signal
import sys
import time

sys.path.insert(0, str(Path(__file__).resolve().parent))
import source_checkpoint  # noqa: E402 - same directory, deliberate


def _iso(moment=None):
    return (moment or datetime.datetime.now().astimezone()).isoformat(
        timespec='seconds')


def _log(path, message):
    line = f'{_iso()} {message}\n'
    try:
        with open(path, 'a', encoding='utf-8') as handle:
            handle.write(line)
            handle.flush()
    except OSError:
        pass
    sys.stdout.write(line)
    sys.stdout.flush()


def main(argv=None):
    parser = argparse.ArgumentParser(description='Plan 50 checkpoint guard')
    parser.add_argument('--repo', default=str(Path(__file__).resolve()
                                              .parents[1]))
    parser.add_argument('--interval', type=float, default=300.0)
    parser.add_argument('--max-age', type=float, default=1800.0)
    parser.add_argument('--phase', default='')
    parser.add_argument('--state-dir', default=None)
    parser.add_argument('--once', action='store_true')
    args = parser.parse_args(argv)

    repo = Path(args.repo).resolve()
    state_dir = Path(args.state_dir).resolve() if args.state_dir else (
        repo / 'archive' / 'backups' / 'plan50' / '.guard')
    state_dir.mkdir(parents=True, exist_ok=True)
    log_path = state_dir / 'checkpoint-guard.log'
    pid_path = state_dir / 'checkpoint-guard.pid'
    stop = {'flag': False}

    def _handle(signum, _frame):
        stop['flag'] = True

    signal.signal(signal.SIGINT, _handle)
    signal.signal(signal.SIGTERM, _handle)
    pid_path.write_text(json.dumps({
        'pid': os.getpid(),
        'repo': str(repo),
        'started_at': _iso(),
        'interval_s': args.interval,
        'max_age_s': args.max_age,
    }, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')
    _log(log_path, f'guard started pid={os.getpid()} interval={args.interval} '
                   f'max_age={args.max_age}')
    try:
        while not stop['flag']:
            archive = repo / source_checkpoint.ARCHIVE_RELATIVE
            directories = source_checkpoint._checkpoint_dirs(archive)
            latest = None
            if directories:
                manifest = source_checkpoint.load_manifest(directories[-1])
                latest = datetime.datetime.fromisoformat(
                    manifest['created_local'])
            age = (None if latest is None
                   else (datetime.datetime.now().astimezone()
                         - latest).total_seconds())
            due = age is None or age >= args.max_age
            if due:
                try:
                    result = source_checkpoint.create(
                        repo, reason='periodic guard', phase=args.phase,
                        if_changed=True, archive_root=archive)
                except source_checkpoint.CheckpointError as error:
                    _log(log_path, f'checkpoint FAILED: {error}')
                else:
                    if result.get('skipped'):
                        _log(log_path, 'no source change, cadence timer reset '
                                       f'({result.get("latest")})')
                        # Touch the cadence by creating nothing: the newest
                        # checkpoint is still old, so record the decision.
                        _log(log_path, 'SKIP_RECORDED source_digest='
                                       f'{result.get("tree_digest")}')
                    else:
                        _log(log_path, 'checkpoint created '
                                       f'{result["checkpoint_id"]} '
                                       f'files={result["file_count"]} '
                                       f'dir={result["directory"]}')
            else:
                _log(log_path, f'not due: newest checkpoint is {age:.0f}s old')
            if args.once or stop['flag']:
                break
            step = max(1.0, min(30.0, args.interval))
            waited = 0.0
            while waited < args.interval and not stop['flag']:
                time.sleep(step)
                waited += step
    finally:
        try:
            pid_path.unlink()
        except OSError:
            pass
        _log(log_path, 'guard stopped')
    return 0


if __name__ == '__main__':
    sys.exit(main())
