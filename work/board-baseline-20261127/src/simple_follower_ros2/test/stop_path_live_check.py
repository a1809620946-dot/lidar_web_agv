#!/usr/bin/env python3
"""Live check of the 2026-11-02 P0 stop path on an isolated ROS domain.

This starts the *real* ``StationController`` and the real ``TraceWriter``, then
drives one stop to completion and one stop with a deliberately broken recorder.
It must run with ``ROS_DOMAIN_ID`` other than 0: the only traffic it generates
is zero-velocity ``/cmd_vel`` on that isolated domain, so no chassis can hear it.

    ROS_DOMAIN_ID=99 S100_TRACE_ROOT=/tmp/s100-p0-live \\
        python3 test/stop_path_live_check.py --output /tmp/p0_live.json

Deliberately not named ``test_*.py``: it needs ROS and a domain, and pytest must
not pick it up by accident.  ``test_stop_path.py`` is the deterministic suite.
"""

import argparse
import json
import os
from pathlib import Path
import sys
import time

import rclpy

from simple_follower_ros2 import station_demo


class RecordingStore:
    def __init__(self):
        self.rows = []
        self.released = []

    def update_mission_state(self, mission_id, state, **fields):
        self.rows.append(dict({'mission_id': mission_id, 'state': state},
                              **fields))

    def release_activity(self, mission_id=None, reason=None):
        self.released.append((mission_id, reason))


class RaisingWriter:
    """The exact failure shape from 14:34:29 and 14:40:30."""

    def __init__(self):
        self.calls = 0

    def record(self, kind, /, **fields):
        self.calls += 1
        raise TypeError(
            "TraceWriter.record() got multiple values for argument 'kind'")


def _read_rows(directory):
    path = Path(directory) / 'controller.jsonl'
    if not path.exists():
        return []
    return [json.loads(line) for line in
            path.read_text(encoding='utf-8').splitlines() if line]


def main(argv=None):
    parser = argparse.ArgumentParser()
    parser.add_argument('--output', default=None)
    args = parser.parse_args(argv)

    domain = os.environ.get('ROS_DOMAIN_ID', '0')
    if domain == '0':
        print('refusing to run on ROS_DOMAIN_ID=0: set an isolated domain',
              file=sys.stderr)
        return 2
    checks = {}

    rclpy.init()
    controller = station_demo.StationController(enable_keyboard=False)
    store = RecordingStore()
    controller.configure_site_store(store)
    try:
        directory = controller._trace.summary()['directory']
        controller.state = 'COARSE'
        controller.mission_id = 'mission-p0-live'
        controller._odom_vx = 0.0
        controller._odom_vy = 0.0
        controller._odom_wz = 0.0
        controller._odom_mono = time.monotonic()

        # 1. The call that killed both missions.
        exception = None
        try:
            controller.begin_stop(
                'mission', controller.mission_id, 'FAILED',
                '路线停止，定位失效: 组合TF年龄 0.853s', reason_code='TF_STALE',
                phase='ABORTED', failure_phase='NAVIGATING',
                trigger_code='TF_STALE')
        except BaseException as error:  # noqa: BLE001 - that is the finding
            exception = f'{type(error).__name__}: {error}'
        checks['begin_stop_raised'] = exception
        checks['state_after_begin'] = controller.state
        checks['trace_failures_after_begin'] = controller._trace_failures

        # 2. Complete the stop with quiet odometry (as a successful arrival).
        controller._stop['still_since'] = time.monotonic() - 1.0
        controller._tick_stop()
        checks['state_after_tick'] = controller.state
        checks['mission_row'] = store.rows[-1] if store.rows else None

        # 3. A broken recorder must not interrupt a second stop.
        real_writer = controller._trace
        broken = RaisingWriter()
        controller._trace = broken
        controller.state = 'COARSE'
        controller.mission_id = None
        exception = None
        try:
            controller.begin_stop(
                'route', None, 'SUCCEEDED', '到达', phase='ARRIVED')
            controller._stop['still_since'] = time.monotonic() - 1.0
            controller._tick_stop()
        except BaseException as error:  # noqa: BLE001
            exception = f'{type(error).__name__}: {error}'
        checks['broken_recorder_raised'] = exception
        checks['broken_recorder_calls'] = broken.calls
        checks['state_after_broken_recorder'] = controller.state
        checks['trace_failures'] = controller._trace_failures
        checks['trace_last_error'] = controller._trace_last_error
        checks['trace_health'] = controller.trace_health()
        controller._trace = real_writer

        # 4. Normal shutdown (mission already terminal) closes the evidence run.
        controller.shutdown(reason='live_check')
        checks['shutdown_done'] = controller._shutdown_done
        checks['shutdown_info'] = dict(controller._shutdown_info)
    finally:
        try:
            controller.destroy_node()
        finally:
            rclpy.shutdown()

    rows = _read_rows(directory)
    by_kind = {}
    for row in rows:
        by_kind.setdefault(row.get('kind'), []).append(row)
    manifest_path = Path(directory) / 'manifest.json'
    manifest = (json.loads(manifest_path.read_text(encoding='utf-8'))
                if manifest_path.exists() else {})
    checks['trace_directory'] = directory
    checks['trace_kinds'] = {kind: len(items) for kind, items in by_kind.items()}
    checks['stop_begin'] = by_kind.get('stop_begin')
    checks['stop_confirmed'] = by_kind.get('stop_confirmed')
    checks['shutdown'] = by_kind.get('shutdown')
    checks['manifest'] = {
        'status': manifest.get('status'),
        'samples_written': manifest.get('samples_written'),
        'evidence_incomplete': manifest.get('evidence_incomplete'),
        'incomplete_reasons': manifest.get('incomplete_reasons'),
        'record_errors': manifest.get('record_errors'),
        'field_conflicts': manifest.get('field_conflicts'),
    }

    ok = (
        checks['begin_stop_raised'] is None
        and checks['state_after_begin'] == 'STOPPING'
        and checks['state_after_tick'] == 'IDLE'
        and (checks['mission_row'] or {}).get('reason_code') == 'TF_STALE'
        and (checks['mission_row'] or {}).get('stop_confirmed') is True
        and checks['broken_recorder_raised'] is None
        and checks['state_after_broken_recorder'] == 'IDLE'
        and checks['trace_failures'] >= 1
        and (checks['stop_begin'] or [{}])[0].get('activity_kind') == 'mission'
        and checks['manifest']['record_errors'] == 0
        and not checks['manifest']['field_conflicts']
    )
    checks['ok'] = ok
    text = json.dumps(checks, indent=2, ensure_ascii=False)
    print(text)
    if args.output:
        Path(args.output).write_text(text + '\n', encoding='utf-8')
    return 0 if ok else 1


if __name__ == '__main__':
    raise SystemExit(main())
