"""P0 regression: the stop path must never be broken by the evidence writer.

On 2026-11-02 two missions (mission-3f19c7abb58f41da, mission-0a542e7617b8408a)
reached their last waypoint and then died inside ``begin_stop``::

    self._trace.record('stop_begin', kind=kind, ...)
    TypeError: TraceWriter.record() got multiple values for argument 'kind'

``TraceWriter.record(self, kind, **fields)`` already bound ``kind``
positionally, so CPython raised before the writer body ran.  The exception
escaped the 20 Hz control timer, station_web's ``finally`` wrote the mission as
CANCELED/"控制器关闭", systemd restarted the process and the real cause was gone.

These tests exercise the *real* ``StationController`` stop methods against the
*real* ``TraceWriter``, without ROS publishers, motors or a live graph: the
harness only supplies the attributes the methods touch.  They run on the board
(rclpy available) and are skipped on a PC without ROS.
"""

import json
from pathlib import Path
import tempfile
import time
import unittest

try:  # rclpy / nav2_msgs are only present on the board image
    from simple_follower_ros2 import station_demo
    from simple_follower_ros2.motion_trace import TraceWriter
    STOP_PATH_AVAILABLE = True
    IMPORT_ERROR = ''
except Exception as error:  # noqa: BLE001 - PC without ROS
    station_demo = None
    TraceWriter = None
    STOP_PATH_AVAILABLE = False
    IMPORT_ERROR = f'{type(error).__name__}: {error}'


class RecordingStore:
    """Minimal SiteStore: records mission rows instead of touching sqlite."""

    def __init__(self):
        self.rows = []
        self.released = []

    def update_mission_state(self, mission_id, state, **fields):
        self.rows.append(dict({'mission_id': mission_id, 'state': state},
                              **fields))

    def release_activity(self, mission_id=None, reason=None):
        self.released.append((mission_id, reason))


class BrokenWriter:
    """Simulates the 2026-11-02 call: record() raises before it can record."""

    def __init__(self):
        self.calls = 0

    def record(self, kind, /, **fields):
        self.calls += 1
        raise TypeError(
            "TraceWriter.record() got multiple values for argument 'kind'")


class _LocSnapshot:
    def snapshot(self):
        return {'code': 'OK', 'healthy': True}


class StopHarness:
    """Binds the real controller stop methods onto a tiny fake node."""

    begin_stop = station_demo.StationController.begin_stop \
        if STOP_PATH_AVAILABLE else None
    _tick_stop = station_demo.StationController._tick_stop \
        if STOP_PATH_AVAILABLE else None
    _stop_final_check = station_demo.StationController._stop_final_check \
        if STOP_PATH_AVAILABLE else None
    _stop_manual_conveyor = station_demo.StationController._stop_manual_conveyor \
        if STOP_PATH_AVAILABLE else None
    _finish_stop = station_demo.StationController._finish_stop \
        if STOP_PATH_AVAILABLE else None
    _dock_check_at_stop = station_demo.StationController._dock_check_at_stop \
        if STOP_PATH_AVAILABLE else None
    _write_mission_state = station_demo.StationController._write_mission_state \
        if STOP_PATH_AVAILABLE else None
    _finish_mission = station_demo.StationController._finish_mission \
        if STOP_PATH_AVAILABLE else None
    _trace_event = station_demo.StationController._trace_event \
        if STOP_PATH_AVAILABLE else None
    trace_health = station_demo.StationController.trace_health \
        if STOP_PATH_AVAILABLE else None
    _odom_fresh = station_demo.StationController._odom_fresh \
        if STOP_PATH_AVAILABLE else None
    _shutdown_terminal = station_demo.StationController._shutdown_terminal \
        if STOP_PATH_AVAILABLE else None
    shutdown = station_demo.StationController.shutdown \
        if STOP_PATH_AVAILABLE else None
    _stop_trace = station_demo.StationController._stop_trace \
        if STOP_PATH_AVAILABLE else None

    def __init__(self, trace=None, store=None, mission_id='mission-test'):
        self._trace = trace
        self.site_store = store if store is not None else RecordingStore()
        self._trace_failures = 0
        self._trace_last_error = None
        self._trace_last_warn = 0.0
        self._stop = None
        self.dock_mission = None
        self.conveyor_runner = None
        self.conveyor_outputs = None
        self.conveyor_work_permit = station_demo.WorkPermit()
        self._conveyor_manual_operation = None
        self._plc_handoff = None
        self._odom_vx = 0.0
        self._odom_vy = 0.0
        self._odom_wz = 0.0
        self._odom_mono = time.monotonic()
        self.state = 'COARSE'
        self.mission_id = mission_id
        self.estop_active = False
        self.target_station = 'n3'
        self._last_failure = None
        self.zero_publishes = 0
        self.messages = []
        self.loc_tracker = _LocSnapshot()
        # shutdown() side effects
        self._shutdown_done = False
        self._shutdown_info = {}
        self._fatal_error = None
        self.running = True
        self.pilot = None
        self.web_teleop_manager = None
        self._executor = None
        self.goal_cancels = 0

        class _Goals:
            @staticmethod
            def invalidate():
                return None

        self.goal_generations = _Goals()

    # -- controller surface used by the bound methods ------------------
    def _publish_zero(self):
        self.zero_publishes += 1

    def _request_goal_cancel(self):
        self.goal_cancels += 1

    def _clear_route(self):
        self.mission_id = None
        self.route = None

    def _info(self, message):
        self.messages.append(('info', message))

    def _warn(self, message):
        self.messages.append(('warn', message))

    def _error(self, message):
        self.messages.append(('error', message))

    def loop_stats(self):
        return {}

    def _scan_fresh(self, now_mono):
        return True, 0.0, 0.0

    def _shutdown_executor(self):
        self._executor = None


@unittest.skipUnless(STOP_PATH_AVAILABLE,
                     f'ROS station controller not importable: {IMPORT_ERROR}')
class StopPathTest(unittest.TestCase):
    def setUp(self):
        self._tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self._tmp.cleanup)
        self.root = Path(self._tmp.name)
        self._writers = []

    def _writer(self, run_id='stop-path'):
        writer = TraceWriter(root=str(self.root), run_id=run_id)
        writer.start({'node': 'test'})
        self._writers.append(writer)
        self.addCleanup(writer.stop)
        return writer

    def _rows(self, run_id='stop-path'):
        # The writer drains on a background thread; stop() flushes the ring
        # synchronously so a test never races the disk.
        for writer in self._writers:
            writer.stop()
        path = self.root / run_id / 'controller.jsonl'
        if not path.exists():
            return []
        return [json.loads(line) for line in
                path.read_text(encoding='utf-8').splitlines() if line]

    def _row(self, kind, run_id='stop-path'):
        rows = [row for row in self._rows(run_id) if row.get('kind') == kind]
        self.assertTrue(rows, f'no {kind} row in {self._rows(run_id)}')
        return rows[-1]

    # -- 1. the crash itself -------------------------------------------
    def test_begin_stop_no_longer_conflicts_with_trace_kind(self):
        writer = self._writer()
        harness = StopHarness(writer)

        harness.begin_stop(
            'mission', harness.mission_id, 'SUCCEEDED',
            '到达目标点并停车确认', phase='ARRIVED')

        self.assertEqual(harness.state, 'STOPPING')
        self.assertEqual(harness.zero_publishes, 1)
        self.assertEqual(harness._trace_failures, 0)
        row = self._row('stop_begin')
        # The event type stays "stop_begin"; the activity is its own field.
        self.assertEqual(row['kind'], 'stop_begin')
        self.assertEqual(row['activity_kind'], 'mission')
        self.assertEqual(row['mission_id'], 'mission-test')
        self.assertEqual(row['final_state'], 'SUCCEEDED')
        self.assertEqual(harness.messages, [])

    def test_begin_stop_survives_a_recorder_that_raises(self):
        broken = BrokenWriter()
        harness = StopHarness(broken)

        harness.begin_stop(
            'mission', harness.mission_id, 'SUCCEEDED', '到达', phase='ARRIVED')

        # The stop state machine is already running; evidence is not a gate.
        self.assertEqual(harness.state, 'STOPPING')
        self.assertEqual(harness.zero_publishes, 1)
        self.assertEqual(broken.calls, 1)
        self.assertEqual(harness._trace_failures, 1)
        self.assertIn('TypeError', harness._trace_last_error)
        self.assertTrue(any('取证记录失败' in text
                            for level, text in harness.messages
                            if level == 'warn'))
        self.assertEqual(harness.trace_health()['failures'], 1)

        # ... and the terminal write still happens.
        harness._finish_stop(confirmed=True)
        self.assertEqual(harness.state, 'IDLE')
        self.assertEqual(len(harness.site_store.rows), 1)
        self.assertEqual(harness.site_store.rows[0]['state'], 'SUCCEEDED')
        self.assertIs(harness.site_store.rows[0]['stop_confirmed'], True)

    # -- 2. the completion path ----------------------------------------
    def test_confirmed_stop_keeps_the_localization_cause(self):
        writer = self._writer()
        harness = StopHarness(writer)

        harness.begin_stop(
            'mission', harness.mission_id, 'FAILED',
            '路线停止，定位失效: 组合TF年龄 0.853s', reason_code='TF_STALE',
            phase='ABORTED', failure_phase='NAVIGATING',
            trigger_code='TF_STALE')
        # Pretend the hold already lasted long enough with a quiet odometry.
        harness._stop['still_since'] = time.monotonic() - 1.0
        harness._tick_stop()

        self.assertEqual(harness.state, 'IDLE')
        row = harness.site_store.rows[-1]
        self.assertEqual(row['state'], 'FAILED')
        self.assertEqual(row['reason_code'], 'TF_STALE')
        self.assertEqual(row['failure_phase'], 'NAVIGATING')
        self.assertEqual(row['trigger_code'], 'TF_STALE')
        self.assertIs(row['stop_confirmed'], True)
        self.assertEqual(harness._last_failure['reason_code'], 'TF_STALE')

        confirmed = self._row('stop_confirmed')
        self.assertEqual(confirmed['activity_kind'], 'mission')
        self.assertEqual(confirmed['final_state'], 'FAILED')
        self.assertIn('elapsed_ms', confirmed)

    def test_cancel_stop_writes_canceled_after_confirmation(self):
        writer = self._writer()
        harness = StopHarness(writer)

        harness.begin_stop(
            'mission', harness.mission_id, 'CANCELED', '任务已取消',
            reason_code='OPERATOR_CANCEL', phase='STOPPING')
        harness._stop['still_since'] = time.monotonic() - 1.0
        harness._tick_stop()

        row = harness.site_store.rows[-1]
        self.assertEqual(row['state'], 'CANCELED')
        self.assertEqual(row['reason_code'], 'OPERATOR_CANCEL')
        self.assertIs(row['stop_confirmed'], True)
        self.assertEqual(harness.state, 'IDLE')

    def test_unconfirmed_stop_does_not_hide_the_original_cause(self):
        writer = self._writer()
        harness = StopHarness(writer)

        harness.begin_stop(
            'mission', harness.mission_id, 'FAILED', '定位失效',
            reason_code='TF_STALE', phase='ABORTED',
            failure_phase='NAVIGATING', trigger_code='TF_STALE')
        harness._odom_vx = 0.5          # still moving
        harness._odom_mono = time.monotonic()
        harness._stop['started'] = time.monotonic() - 3.0
        harness._tick_stop()

        self.assertEqual(harness.state, 'FAULT')
        row = harness.site_store.rows[-1]
        self.assertEqual(row['state'], 'FAILED')
        self.assertEqual(row['reason_code'], 'STOP_NOT_CONFIRMED')
        self.assertEqual(row['failure_phase'], 'NAVIGATING')
        self.assertEqual(row['trigger_code'], 'TF_STALE')
        self.assertIs(row['stop_confirmed'], False)
        timeout = self._row('stop_timeout')
        self.assertEqual(timeout['activity_kind'], 'mission')

    def test_post_stop_callback_failure_keeps_the_robot_stopped(self):
        writer = self._writer()
        harness = StopHarness(writer)

        def exploding_callback():
            raise RuntimeError('camera pipeline down')

        harness.begin_stop(
            'mission', harness.mission_id, 'SUCCEEDED', '到达',
            phase='ARRIVED', callback=exploding_callback)
        harness._stop['still_since'] = time.monotonic() - 1.0
        harness._tick_stop()          # must not raise

        self.assertEqual(harness.state, 'IDLE')
        self.assertEqual(harness.zero_publishes, 3)  # begin + tick + callback catch
        self.assertEqual(harness.site_store.rows[-1]['state'], 'SUCCEEDED')
        self.assertEqual(self._row('stop_callback_error')['kind'],
                         'stop_callback_error')

    # -- 3. shutdown semantics -----------------------------------------
    def test_crashing_shutdown_is_failed_not_canceled(self):
        writer = self._writer()
        harness = StopHarness(writer)
        harness.state = 'COARSE'

        harness.shutdown(error=TypeError(
            "TraceWriter.record() got multiple values for argument 'kind'"))

        row = harness.site_store.rows[-1]
        self.assertEqual(row['state'], 'FAILED')
        self.assertEqual(row['reason_code'], 'CONTROLLER_FAULT')
        self.assertEqual(row['phase'], 'SHUTDOWN')
        self.assertEqual(row['failure_phase'], 'COARSE')
        self.assertIs(row['stop_confirmed'], False)
        self.assertIn('TypeError', row['message'])
        self.assertNotIn('控制器关闭', row['message'])
        self.assertEqual(harness.state, 'COARSE')  # no fake IDLE success
        shutdown = self._row('shutdown')
        self.assertIn('TypeError', shutdown['shutdown']['fatal'])
        self.assertIs(shutdown['shutdown']['stop_confirmed'], False)

    def test_normal_shutdown_does_not_claim_a_confirmed_stop(self):
        writer = self._writer()
        harness = StopHarness(writer)

        harness.shutdown(reason='signal')

        row = harness.site_store.rows[-1]
        self.assertEqual(row['state'], 'CANCELED')
        self.assertEqual(row['reason_code'], 'CONTROLLER_SHUTDOWN')
        self.assertIs(row['stop_confirmed'], False)
        # A second call (signal handler then finally) must not write again.
        harness.shutdown(error=RuntimeError('late'))
        self.assertEqual(len(harness.site_store.rows), 1)

    def test_shutdown_keeps_an_unconfirmed_stop_reason(self):
        writer = self._writer()
        harness = StopHarness(writer)
        harness.begin_stop(
            'mission', harness.mission_id, 'FAILED', '定位失效',
            reason_code='TF_STALE', phase='ABORTED',
            failure_phase='NAVIGATING', trigger_code='TF_STALE')
        harness.zero_publishes = 0

        harness.shutdown(reason='signal')

        row = harness.site_store.rows[-1]
        self.assertEqual(row['state'], 'FAILED')
        self.assertEqual(row['reason_code'], 'TF_STALE')
        self.assertEqual(row['failure_phase'], 'NAVIGATING')
        self.assertEqual(row['trigger_code'], 'TF_STALE')
        self.assertIs(row['stop_confirmed'], False)
        self.assertIn('停车未确认', row['message'])
        self.assertEqual(harness.zero_publishes, 1)


if __name__ == '__main__':
    unittest.main()
