"""V2 store tests: migration, idempotency, transitions, activity slot, recovery."""

import sqlite3
from pathlib import Path
import tempfile
import unittest

from simple_follower_ros2.data_store import (
    Conflict,
    MISSION_STATES,
    SCHEMA_VERSION,
    SiteStore,
    ValidationError,
)
from simple_follower_ros2.topology import (
    Edge,
    GraphSnapshot,
    Node,
    compile_route,
)


V1_SCHEMA = '''
CREATE TABLE maps (
    id TEXT NOT NULL, name TEXT NOT NULL, revision INTEGER NOT NULL,
    yaml_path TEXT NOT NULL, image_path TEXT NOT NULL, resolution REAL NOT NULL,
    origin_x REAL NOT NULL, origin_y REAL NOT NULL, origin_yaw REAL NOT NULL,
    thresholds TEXT NOT NULL, status TEXT NOT NULL, sha256 TEXT NOT NULL,
    created_at REAL NOT NULL, PRIMARY KEY (id, revision)
);
CREATE TABLE graphs (
    map_id TEXT NOT NULL, map_revision INTEGER NOT NULL,
    graph_revision INTEGER NOT NULL, created_at REAL NOT NULL,
    PRIMARY KEY (map_id, map_revision, graph_revision)
);
CREATE TABLE nodes (
    map_id TEXT NOT NULL, map_revision INTEGER NOT NULL,
    graph_revision INTEGER NOT NULL, id TEXT NOT NULL, kind TEXT NOT NULL,
    label TEXT NOT NULL, x REAL NOT NULL, y REAL NOT NULL,
    approach_yaw REAL, dock_mode TEXT, dock_distance REAL,
    enabled INTEGER NOT NULL,
    PRIMARY KEY (map_id, map_revision, graph_revision, id)
);
CREATE TABLE edges (
    map_id TEXT NOT NULL, map_revision INTEGER NOT NULL,
    graph_revision INTEGER NOT NULL, id TEXT NOT NULL, from_node TEXT NOT NULL,
    to_node TEXT NOT NULL, enabled INTEGER NOT NULL,
    PRIMARY KEY (map_id, map_revision, graph_revision, id)
);
CREATE TABLE missions (
    id TEXT PRIMARY KEY, map_id TEXT NOT NULL, map_revision INTEGER NOT NULL,
    graph_revision INTEGER NOT NULL, start_node TEXT NOT NULL,
    goal_node TEXT NOT NULL, node_ids TEXT NOT NULL, edge_ids TEXT NOT NULL,
    route_json TEXT NOT NULL, route_hash TEXT NOT NULL, state TEXT NOT NULL,
    actor TEXT NOT NULL, created_at REAL NOT NULL, updated_at REAL NOT NULL
);
CREATE TABLE events (
    id INTEGER PRIMARY KEY AUTOINCREMENT, ts REAL NOT NULL, level TEXT NOT NULL,
    kind TEXT NOT NULL, actor TEXT NOT NULL, operation_id TEXT,
    payload_json TEXT NOT NULL
);
CREATE TABLE settings (key TEXT PRIMARY KEY, value TEXT NOT NULL);
'''


def write_map(directory, width=10, height=10):
    root = Path(directory)
    (root / 'map.pgm').write_bytes(
        f'P5\n{width} {height}\n255\n'.encode('ascii')
        + bytes([254] * (width * height)))
    yaml_path = root / 'map.yaml'
    yaml_path.write_text(
        'image: map.pgm\nmode: trinary\nresolution: 1.0\n'
        'origin: [0.0, 0.0, 0.0]\nnegate: 0\n'
        'occupied_thresh: 0.65\nfree_thresh: 0.25\n', encoding='utf-8')
    return yaml_path


def graph(map_id='warehouse', map_revision=1, graph_revision=1):
    return GraphSnapshot(
        map_id=map_id, map_revision=map_revision,        graph_revision=graph_revision,
        nodes=(
            Node('a', 'station', 'A', 1.0, 1.0, approach_yaw=0.0),
            Node('b', 'station', 'B', 4.0, 1.0, approach_yaw=0.0),
        ),
        edges=(Edge('ab', 'a', 'b'), Edge('ba', 'b', 'a')),
    )


class StoreV2Test(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        self.root = Path(self.directory.name)
        self.store = SiteStore(self.root, clock=lambda: 1000.0,
                               id_factory=lambda: 'fixed-id')
        self.addCleanup(self.store.close)
        record = self.store.import_map(write_map(self.root), name='warehouse')
        self.store.activate_map(record['id'], record['revision'])
        self.map_id = record['id']
        self.map_revision = record['revision']
        self.saved = self.store.save_graph(
            graph(self.map_id, self.map_revision), 0)
        self.compiled = compile_route(
            self.saved, 'a', 'b', self.map_id, self.map_revision)

    def test_schema_version_and_columns(self):
        self.assertEqual(self.store.schema_version, SCHEMA_VERSION)
        columns = {
            row['name']
            for row in self.store._db.execute('PRAGMA table_info(missions)')
        }
        # Plan 112 S1: the nested cause is a first-class mission column.
        self.assertIn('root_cause', columns)
        columns = {
            row['name']
            for row in self.store._db.execute('PRAGMA table_info(missions)')
        }
        for name in ('kind', 'phase', 'reason_code', 'reason_message',
                     'request_id', 'operation_id', 'session_id',
                     'generation', 'config_hash', 'started_at',
                     'finished_at', 'failure_phase', 'trigger_code',
                     'stop_confirmed', 'request_fingerprint',
                     'dock_snapshot_json'):
            self.assertIn(name, columns)
        node_columns = {
            row['name']
            for row in self.store._db.execute('PRAGMA table_info(nodes)')
        }
        self.assertIn('docking_json', node_columns)
        self.assertEqual(
            self.store._db.execute('PRAGMA user_version').fetchone()[0],
            SCHEMA_VERSION)

    def test_migration_of_an_existing_v1_database(self):
        v1_dir = Path(tempfile.mkdtemp(dir=self.directory.name))
        db_path = v1_dir / 'state.db'
        connection = sqlite3.connect(str(db_path))
        connection.executescript(V1_SCHEMA)
        connection.execute(
            'INSERT INTO missions VALUES (?,?,?,?,?,?,?,?,?,?,?,?,?,?)',
            ('mission-old', 'warehouse', 1, 1, 'a', 'b', '[]', '[]',
             '{"points": []}', 'hash', 'ACCEPTED', 'tester', 1.0, 1.0))
        connection.commit()
        connection.close()

        reopened = SiteStore(v1_dir, clock=lambda: 2000.0)
        self.addCleanup(reopened.close)
        self.assertEqual(reopened.schema_version, SCHEMA_VERSION)
        mission = reopened.get_mission('mission-old')
        self.assertEqual(mission['state'], 'ACCEPTED')
        self.assertEqual(mission['kind'], '')
        # V2.1 attribution columns exist for old rows and default to empty,
        # which reads as "not recorded" rather than a fabricated history.
        self.assertEqual(mission['failure_phase'], '')
        self.assertEqual(mission['trigger_code'], '')
        self.assertIsNone(mission['stop_confirmed'])
        reopened.close()

        # Running the migration again must not fail or duplicate anything.
        again = SiteStore(v1_dir, clock=lambda: 3000.0)
        self.addCleanup(again.close)
        self.assertEqual(again.schema_version, SCHEMA_VERSION)
        self.assertEqual(len(again.list_missions()), 1)

    def test_mission_kind_and_phase_are_stored(self):
        mission = self.store.create_mission(
            self.compiled, actor='tester', kind='NAV_DOCK',
            request_id='req-1', generation=3)
        self.assertEqual(mission['kind'], 'NAV_DOCK')
        self.assertEqual(mission['phase'], 'QUEUED')
        self.assertEqual(mission['request_id'], 'req-1')
        self.assertEqual(mission['generation'], 3)

    def test_request_id_idempotency(self):
        first = self.store.create_mission(
            self.compiled, request_id='req-9')
        second = self.store.create_mission(
            self.compiled, request_id='req-9')
        self.assertEqual(first['id'], second['id'])
        self.assertEqual(len(self.store.list_missions()), 1)

    def test_request_id_conflict_with_different_payload(self):
        self.store.create_mission(self.compiled, request_id='req-9')
        other = compile_route(
            self.saved, 'b', 'a', self.map_id, self.map_revision)
        with self.assertRaises(Conflict):
            self.store.create_mission(other, request_id='req-9')

    def test_unknown_kind_is_rejected(self):
        with self.assertRaises(ValidationError):
            self.store.create_mission(self.compiled, kind='FLY')

    def test_state_reasons_are_persisted_on_the_mission(self):
        mission = self.store.create_mission(self.compiled)
        self.store.update_mission_state(
            mission['id'], 'FAILED', message='启动前拒绝：请先校准',
            reason_code='IMU_NOT_CALIBRATED', phase='PRECHECK')
        stored = self.store.get_mission(mission['id'])
        self.assertEqual(stored['state'], 'FAILED')
        self.assertEqual(stored['reason_code'], 'IMU_NOT_CALIBRATED')
        self.assertEqual(stored['phase'], 'PRECHECK')
        self.assertIn('启动前拒绝', stored['reason_message'])
        self.assertIsNotNone(stored['finished_at'])
        # The reason is in the same row, not only in the event log.
        self.assertEqual(stored['reason_message'], '启动前拒绝：请先校准')

    def test_terminal_state_cannot_be_overwritten(self):
        mission = self.store.create_mission(self.compiled)
        self.store.update_mission_state(mission['id'], 'RUNNING')
        self.store.update_mission_state(mission['id'], 'SUCCEEDED')
        with self.assertRaises(Conflict):
            self.store.update_mission_state(mission['id'], 'RUNNING')
        self.assertEqual(
            self.store.get_mission(mission['id'])['state'], 'SUCCEEDED')

    def test_same_state_write_is_idempotent(self):
        mission = self.store.create_mission(self.compiled)
        self.store.update_mission_state(mission['id'], 'RUNNING')
        self.store.update_mission_state(mission['id'], 'RUNNING')
        self.assertEqual(
            self.store.get_mission(mission['id'])['state'], 'RUNNING')

    def test_compare_and_set_expected_state(self):
        mission = self.store.create_mission(self.compiled)
        with self.assertRaises(Conflict):
            self.store.update_mission_state(
                mission['id'], 'RUNNING', expected='RUNNING')
        self.store.update_mission_state(
            mission['id'], 'PREPARING', expected='ACCEPTED')

    def test_illegal_transition_is_rejected(self):
        mission = self.store.create_mission(self.compiled)
        with self.assertRaises(Conflict):
            self.store.update_mission_state(mission['id'], 'SUCCEEDED')
        allowed = set(MISSION_STATES)
        self.assertIn('PREPARING', allowed)

    def test_started_at_is_set_once(self):
        mission = self.store.create_mission(self.compiled)
        self.store.update_mission_state(mission['id'], 'RUNNING')
        started = self.store.get_mission(mission['id'])['started_at']
        self.store._clock = lambda: 5000.0
        self.store.update_mission_state(mission['id'], 'RUNNING')
        self.assertEqual(
            self.store.get_mission(mission['id'])['started_at'], started)


    def test_dock_profile_revisions_and_latest_lookup(self):
        params = {'marker_id': 582, 'marker_size': 0.10,
                  'target_distance': 0.23}
        calibration = {'status': 'none', 'model': None, 'points': []}
        first = self.store.save_dock_profile(
            'n2', params, calibration, 16, 'hash-a', target_z=0.23)
        second = self.store.save_dock_profile(
            'n2', dict(params, marker_id=583), calibration, 17, 'hash-b',
            target_z=0.23)
        self.assertEqual(first['revision'], 1)
        self.assertEqual(second['revision'], 2)
        self.assertEqual(first['id'], 'dock-n2')
        latest = self.store.get_dock_profile('dock-n2')
        self.assertEqual(latest['revision'], 2)
        self.assertEqual(latest['params']['marker_id'], 583)
        self.assertEqual(
            self.store.get_dock_profile('dock-n2', 1)['source_hash'],
            'hash-a')
        self.assertEqual(len(self.store.list_dock_profiles('n2')), 2)

    def test_mission_stores_frozen_dock_snapshot(self):
        snapshot = {'profile_id': 'dock-n2', 'revision': 2,
                    'handover_yaw': 0.5}
        mission = self.store.create_mission(
            self.compiled, kind='NAV_DOCK', dock_snapshot=snapshot)
        stored = self.store.get_mission(mission['id'])
        self.assertEqual(stored['dock_snapshot'], snapshot)


class ActivitySlotTest(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        self.store = SiteStore(Path(self.directory.name),
                               clock=lambda: 1000.0)
        self.addCleanup(self.store.close)

    def test_only_one_open_activity(self):
        activity = self.store.claim_activity('mission', 'mission-1', 's1', 1)
        self.assertEqual(activity['ident'], 'mission-1')
        with self.assertRaises(Conflict):
            self.store.claim_activity('calibration', 'req-1', 's1', 2)
        self.assertEqual(self.store.active_activity()['kind'], 'mission')

    def test_release_with_wrong_ident_is_refused(self):
        self.store.claim_activity('mission', 'mission-1')
        self.assertFalse(self.store.release_activity('mission-2'))
        self.assertTrue(self.store.release_activity('mission-1'))
        self.assertIsNone(self.store.active_activity())
        self.store.claim_activity('calibration', 'req-1')

    def test_release_any_when_ident_omitted(self):
        self.store.claim_activity('teleop', 'lease-1')
        self.assertTrue(self.store.release_activity(reason='operator'))
        self.assertIsNone(self.store.active_activity())


class RecoveryTest(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        self.root = Path(self.directory.name)

    def _prepare(self):
        identifiers = iter(('fixed-a', 'fixed-b'))
        store = SiteStore(self.root, clock=lambda: 1000.0,
                          id_factory=lambda: next(identifiers))
        record = store.import_map(write_map(self.root), name='warehouse')
        store.activate_map(record['id'], record['revision'])
        saved = store.save_graph(graph(record['id'], record['revision']), 0)
        compiled = compile_route(
            saved, 'a', 'b', record['id'], record['revision'])
        first = store.create_mission(compiled)
        second = store.create_mission(compiled)
        store.update_mission_state(second['id'], 'PREPARING')
        store.update_mission_state(second['id'], 'RUNNING')
        store.claim_activity('mission', second['id'])
        store.close()
        return first, second

    def test_open_missions_fail_on_restart_and_are_not_replayed(self):
        first, second = self._prepare()
        store = SiteStore(self.root, clock=lambda: 2000.0)
        self.addCleanup(store.close)
        recovered = store.recover_interrupted_missions()
        self.assertEqual(sorted(recovered), sorted([first['id'], second['id']]))
        for mission_id in (first['id'], second['id']):
            mission = store.get_mission(mission_id)
            self.assertEqual(mission['state'], 'FAILED')
            self.assertEqual(mission['reason_code'], 'PROCESS_RESTARTED')
        self.assertIsNone(store.active_activity())
        # A second recovery pass is a no-op (nothing open any more).
        self.assertEqual(store.recover_interrupted_missions(), [])


if __name__ == '__main__':
    unittest.main()
