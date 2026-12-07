"""Offline tests for the SQLite site store and mission snapshots."""

from dataclasses import replace
from pathlib import Path
import tempfile
import unittest

from simple_follower_ros2.data_store import (
    Conflict,
    SiteStore,
    ValidationError,
)
from simple_follower_ros2.topology import (
    Edge,
    GraphSnapshot,
    Node,
    TopologyError,
    compile_route,
)


def write_map(directory, width=10, height=10, resolution=1.0,
              origin=(0.0, 0.0, 0.0)):
    root = Path(directory)
    (root / 'map.pgm').write_bytes(
        f'P5\n{width} {height}\n255\n'.encode('ascii')
        + bytes([254] * (width * height)))
    yaml_path = root / 'map.yaml'
    yaml_path.write_text(
        'image: map.pgm\n'
        'mode: trinary\n'
        f'resolution: {resolution}\n'
        f'origin: [{origin[0]}, {origin[1]}, {origin[2]}]\n'
        'negate: 0\n'
        'occupied_thresh: 0.65\n'
        'free_thresh: 0.25\n',
        encoding='utf-8',
    )
    return yaml_path


def graph(map_id='warehouse', map_revision=1, graph_revision=1):
    return GraphSnapshot(
        map_id=map_id,
        map_revision=map_revision,
        graph_revision=graph_revision,
        nodes=(
            Node('a', 'station', 'A', 1.0, 1.0, approach_yaw=0.0),
            Node('b', 'station', 'B', 4.0, 1.0, approach_yaw=0.0),
        ),
        edges=(Edge('ab', 'a', 'b'),),
    )


class SiteStoreTest(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.root = Path(self.directory.name)
        self.store = SiteStore(self.root, clock=lambda: 1000.0,
                               id_factory=lambda: 'fixed-id')
        self.addCleanup(self.directory.cleanup)
        self.addCleanup(self.store.close)

    def import_active_map(self):
        yaml_path = write_map(self.root)
        record = self.store.import_map(yaml_path, name='warehouse')
        self.store.activate_map(record['id'], record['revision'])
        return record

    def test_map_revisions_and_activation(self):
        first = self.import_active_map()
        second = self.store.import_map(
            self.root / 'map.yaml', name='warehouse')
        self.assertEqual(first['revision'], 1)
        self.assertEqual(second['revision'], 2)
        self.assertEqual(self.store.active_map()['revision'], 1)
        self.store.activate_map(second['id'], second['revision'])
        self.assertEqual(self.store.active_map()['revision'], 2)
        self.assertTrue((self.root / 'maps' / 'warehouse' / '1'
                         / 'map.yaml').exists())
        with self.assertRaises(ValidationError):
            self.store.import_map(self.root / 'map.yaml', map_id='../bad')

    def test_graph_revision_conflict_and_history(self):
        self.import_active_map()
        first = self.store.save_graph(graph(), 0)
        self.assertEqual(first.graph_revision, 1)
        with self.assertRaises(Conflict):
            self.store.save_graph(graph(), 0)
        second = self.store.save_graph(graph(), 1)
        self.assertEqual(second.graph_revision, 2)
        self.assertEqual(
            self.store.get_graph('warehouse', 1).graph_revision, 2)

    def test_mission_snapshot_survives_graph_edit(self):
        self.import_active_map()
        saved = self.store.save_graph(graph(), 0)
        compiled = compile_route(
            saved, 'a', 'b', 'warehouse', 1)
        mission = self.store.create_mission(compiled, actor='tester')
        self.assertEqual(mission['state'], 'ACCEPTED')
        self.assertEqual(mission['route']['route_hash'], compiled.route_hash)

        changed = GraphSnapshot(
            saved.map_id, saved.map_revision, saved.graph_revision,
            (
                Node('a', 'station', 'A', 1.0, 1.0),
                Node('b', 'station', 'B', 5.0, 1.0),
            ),
            (Edge('ab', 'a', 'b'),),
        )
        self.store.save_graph(changed, 1)
        stored = self.store.get_mission(mission['id'])
        self.assertEqual(
            stored['route']['points'][-1]['x'], 4.0)
        with self.assertRaises(Conflict):
            self.store.create_mission(compiled)

    def test_cross_map_mission_is_rejected(self):
        self.import_active_map()
        saved = self.store.save_graph(graph(), 0)
        compiled = compile_route(saved, 'a', 'b', 'warehouse', 1)
        with self.assertRaises(TopologyError):
            compile_route(compiled, 'a', 'b', 'other', 1)
        foreign = replace(compiled, map_id='other')
        with self.assertRaises(Conflict):
            self.store.create_mission(foreign)

    def test_events_and_mission_state(self):
        self.import_active_map()
        saved = self.store.save_graph(graph(), 0)
        mission = self.store.create_mission(
            compile_route(saved, 'a', 'b', 'warehouse', 1))
        self.store.update_mission_state(mission['id'], 'RUNNING')
        self.assertEqual(
            self.store.get_mission(mission['id'])['state'], 'RUNNING')
        events = self.store.list_events(20)
        self.assertTrue(any(item['kind'] == 'mission_state'
                            for item in events))
        self.assertIn('active_map', self.store.export_snapshot()['settings'])

    def test_legacy_station_import(self):
        self.import_active_map()
        stations = self.root / 'stations.yaml'
        stations.write_text(
            'dock_mode: aruco\n'
            'dock_distance: 0.25\n'
            'stations:\n'
            '  - {name: a, x: 1.0, y: 2.0, yaw: 0.5, enabled: true}\n'
            '  - {name: b, x: 3.0, y: 2.0, yaw: 0.0, enabled: true}\n',
            encoding='utf-8')
        imported = self.store.import_legacy_stations(stations)
        self.assertEqual(imported.graph_revision, 1)
        self.assertEqual(len(imported.nodes), 2)
        with self.assertRaises(Conflict):
            self.store.import_legacy_stations(stations)

    def test_backup_creates_archive(self):
        self.import_active_map()
        path = self.store.backup()
        self.assertTrue(Path(path).exists())
        self.assertGreater(Path(path).stat().st_size, 0)


if __name__ == '__main__':
    unittest.main()
