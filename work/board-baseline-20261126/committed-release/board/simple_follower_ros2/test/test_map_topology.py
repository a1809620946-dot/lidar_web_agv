"""Tests for PGM/YAML validation, occupancy geometry, and topology routing."""

import math
from pathlib import Path
import tempfile
import unittest

from simple_follower_ros2.map_data import (
    MapError,
    load_map_yaml,
    load_occupancy,
    read_pgm,
)
from simple_follower_ros2.topology import (
    DockConfig,
    DockReturn,
    Edge,
    GraphSnapshot,
    Node,
    TopologyError,
    compile_route,
    dijkstra,
    graph_from_dict,
    graph_to_dict,
    hash_route_payload,
    legacy_graph_from_stations,
    validate_graph,
    validate_route_geometry,
)


def make_map(directory, width=5, height=5, pixels=None, resolution=1.0,
             origin=(0.0, 0.0, 0.0), image_name='map.pgm'):
    if pixels is None:
        pixels = [254] * (width * height)
    path = Path(directory)
    (path / image_name).write_bytes(
        f'P5\n{width} {height}\n255\n'.encode('ascii') + bytes(pixels))
    (path / 'map.yaml').write_text(
        'image: {}\n'
        'mode: trinary\n'
        'resolution: {}\n'
        'origin: [{}, {}, {}]\n'
        'negate: 0\n'
        'occupied_thresh: 0.65\n'
        'free_thresh: 0.25\n'.format(
            image_name, resolution, *origin),
        encoding='utf-8',
    )
    return path / 'map.yaml'


def node(node_id, x, y, **kwargs):
    return Node(id=node_id, x=x, y=y, **kwargs)


class MapDataTest(unittest.TestCase):
    def test_pgm_round_trip_and_occupancy(self):
        with tempfile.TemporaryDirectory() as directory:
            pixels = [254] * 25
            pixels[2 * 5 + 2] = 0
            map_path = make_map(directory, pixels=pixels)
            image = read_pgm(Path(directory) / 'map.pgm')
            self.assertEqual((image.width, image.height), (5, 5))
            grid = load_occupancy(map_path)

            self.assertEqual(grid.value_at_world(2.5, 2.5), 100)
            self.assertFalse(grid.circle_clear(2.5, 2.5, 0.1))
            self.assertTrue(grid.circle_clear(2.5, 4.5, 0.0))
            self.assertTrue(grid.segment_clear(
                (0.5, 4.5), (4.5, 4.5), 0.0))
            self.assertFalse(grid.segment_clear(
                (2.5, 4.5), (2.5, 0.5), 0.0))

    def test_unknown_cells_block_geometry(self):
        with tempfile.TemporaryDirectory() as directory:
            pixels = [254] * 25
            pixels[2 * 5 + 2] = 128
            map_path = make_map(directory, pixels=pixels)
            grid = load_occupancy(map_path)
            self.assertEqual(grid.value_at_world(2.5, 2.5), -1)
            self.assertFalse(grid.segment_clear(
                (2.5, 0.5), (2.5, 4.5), 0.1))

    def test_invalid_pgm_and_yaml_are_rejected(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            (root / 'bad.pgm').write_bytes(b'P2\n1 1\n255\n0\n')
            (root / 'bad.yaml').write_text(
                'image: bad.pgm\nresolution: -1\norigin: [0,0,0]\n',
                encoding='utf-8')
            with self.assertRaises(MapError):
                read_pgm(root / 'bad.pgm')
            with self.assertRaises(MapError):
                load_map_yaml(root / 'bad.yaml')

            (root / 'short.pgm').write_bytes(b'P5\n2 2\n255\n\x00')
            with self.assertRaises(MapError):
                read_pgm(root / 'short.pgm')

            (root / 'traversal.yaml').write_text(
                'image: ../outside.pgm\nresolution: 0.05\n'
                'origin: [0,0,0]\n', encoding='utf-8')
            with self.assertRaises(MapError):
                load_map_yaml(root / 'traversal.yaml')


def make_graph():
    return GraphSnapshot(
        map_id='warehouse',
        map_revision=3,
        graph_revision=2,
        nodes=(
            node('a', 0.0, 0.0, approach_yaw=0.0),
            node('b', 1.0, 0.0),
            node('c', 0.0, 1.0),
            node('d', 2.0, 0.0, approach_yaw=math.pi / 2,
                 dock_mode='nav', dock_distance=0.3),
        ),
        edges=(
            Edge('ab', 'a', 'b'),
            Edge('ac', 'a', 'c'),
            Edge('bd', 'b', 'd'),
            Edge('cd', 'c', 'd'),
        ),
    )


class TopologyTest(unittest.TestCase):
    def test_shortest_directed_path(self):
        node_ids, edge_ids = dijkstra(make_graph(), 'a', 'd')
        self.assertEqual(node_ids, ('a', 'b', 'd'))
        self.assertEqual(edge_ids, ('ab', 'bd'))

    def test_disabled_edge_and_direction(self):
        graph = make_graph()
        edges = tuple(
            Edge(edge.id, edge.from_node, edge.to_node, enabled=False)
            if edge.id == 'bd' else edge
            for edge in graph.edges)
        graph = GraphSnapshot(
            graph.map_id, graph.map_revision, graph.graph_revision,
            graph.nodes, edges)
        node_ids, _edge_ids = dijkstra(graph, 'a', 'd')
        self.assertEqual(node_ids, ('a', 'c', 'd'))
        with self.assertRaises(TopologyError):
            dijkstra(make_graph(), 'd', 'a')

    def test_reciprocal_edges_route_both_ways(self):
        graph = make_graph()
        # A one-way edge must not block adding the opposite direction.
        edges = graph.edges + (Edge('ba', 'b', 'a'),)
        graph = GraphSnapshot(
            graph.map_id, graph.map_revision, graph.graph_revision,
            graph.nodes, edges)
        self.assertEqual(dijkstra(graph, 'a', 'b')[0], ('a', 'b'))
        self.assertEqual(dijkstra(graph, 'b', 'a')[0], ('b', 'a'))

    def test_deterministic_tie_break(self):
        nodes = (
            node('a', 0, 0), node('b', 1, 1), node('c', 1, -1),
            node('d', 2, 0),
        )
        edges = (
            Edge('ac', 'a', 'c'), Edge('ab', 'a', 'b'),
            Edge('cd', 'c', 'd'), Edge('bd', 'b', 'd'),
        )
        graph = GraphSnapshot('m', 1, 1, nodes, edges)
        node_ids, _edge_ids = dijkstra(graph, 'a', 'd')
        self.assertEqual(node_ids, ('a', 'b', 'd'))

    def test_invalid_graphs_and_unreachable_route(self):
        with self.assertRaises(TopologyError):
            validate_graph(GraphSnapshot('m', 1, 1, (node('a', 0, 0),), (
                Edge('self', 'a', 'a'),)))
        with self.assertRaises(TopologyError):
            validate_graph(GraphSnapshot('m', 1, 1, (
                node('a', 0, 0), node('b', math.nan, 0)), ()))
        with self.assertRaises(TopologyError):
            validate_graph(GraphSnapshot('m', 1, 1, (
                node('a', 0, 0), node('b', 0.01, 0)), (
                Edge('ab', 'a', 'b'),)))
        graph = make_graph()
        unreachable = GraphSnapshot(
            graph.map_id, graph.map_revision, graph.graph_revision,
            graph.nodes, tuple(
                edge for edge in graph.edges if edge.id != 'cd'
                and edge.id != 'bd'))
        with self.assertRaises(TopologyError):
            dijkstra(unreachable, 'a', 'd')

    def test_compile_route_keeps_first_start_and_final_yaw(self):
        compiled = compile_route(make_graph(), 'a', 'd', 'warehouse', 3)
        self.assertEqual(compiled.node_ids, ('a', 'b', 'd'))
        self.assertEqual(compiled.points[0].x, 0.0)
        self.assertIsNone(compiled.points[0].yaw)
        self.assertIsNone(compiled.points[1].yaw)
        self.assertEqual(compiled.points[-1].yaw, math.pi / 2)
        self.assertEqual(compiled.dock, 'nav')
        self.assertEqual(compiled.dock_distance, 0.3)
        route_data = compiled.to_route_data('to_d')
        self.assertEqual(route_data.station, 'd')
        self.assertEqual(len(route_data.points), 3)

    def test_compile_rejects_revision_mismatch_and_disabled_station(self):
        with self.assertRaises(TopologyError):
            compile_route(make_graph(), 'a', 'd', 'warehouse', 4)
        graph = make_graph()
        nodes = tuple(
            Node(item.id, item.kind, item.label, item.x, item.y,
                 item.approach_yaw, item.dock_mode, item.dock_distance,
                 False)
            if item.id == 'd' else item
            for item in graph.nodes)
        graph = GraphSnapshot(
            graph.map_id, graph.map_revision, graph.graph_revision,
            nodes, graph.edges)
        with self.assertRaises(TopologyError):
            compile_route(graph, 'a', 'd', 'warehouse', 3)

    def test_route_hash_is_deterministic(self):
        first = compile_route(make_graph(), 'a', 'd', 'warehouse', 3)
        second = compile_route(make_graph(), 'a', 'd', 'warehouse', 3)
        self.assertEqual(first.route_hash, second.route_hash)
        self.assertEqual(
            hash_route_payload(first.to_payload()), first.route_hash)

    def test_pilot_version_is_part_of_the_mission_snapshot_hash(self):
        """S2: the controller choice is frozen with the mission, not at run time."""

        plain = compile_route(make_graph(), 'a', 'd', 'warehouse', 3)
        v3 = compile_route(make_graph(), 'a', 'd', 'warehouse', 3,
                           pilot_version='navigation_v3')
        self.assertNotEqual(v3.route_hash, plain.route_hash)
        self.assertEqual(v3.to_payload()['pilot_version'], 'navigation_v3')
        self.assertNotIn('pilot_version', plain.to_payload())
        self.assertEqual(v3.to_route_data('x').pilot_version, 'navigation_v3')
        self.assertIsNone(plain.to_route_data('x').pilot_version)
        self.assertEqual(
            hash_route_payload(v3.to_payload()), v3.route_hash)

    def test_route_geometry_blocks_wall_crossing(self):
        with tempfile.TemporaryDirectory() as directory:
            pixels = [254] * 100
            # A vertical occupied wall at column 5 of a 10x10 grid.
            for row in range(10):
                pixels[row * 10 + 5] = 0
            map_path = make_map(directory, width=10, height=10, pixels=pixels)
            grid = load_occupancy(map_path)
            graph = GraphSnapshot(
                'warehouse', 3, 2,
                (node('a', 2.5, 5.5), node('b', 7.5, 5.5)),
                (Edge('ab', 'a', 'b'),),
            )
            compiled = compile_route(graph, 'a', 'b', 'warehouse', 3)
            with self.assertRaises(TopologyError) as caught:
                validate_route_geometry(grid, compiled, 0.1, 0.0)
            self.assertIn('净空不足', str(caught.exception))

    def test_graph_dict_round_trip_and_legacy_import(self):
        graph = make_graph()
        again = graph_from_dict(graph_to_dict(graph))
        self.assertEqual(again, graph)
        legacy = legacy_graph_from_stations(
            {'a': {'x': 1.0, 'y': 2.0, 'yaw': 0.5, 'enabled': True}},
            {'dock_mode': 'aruco', 'dock_distance': 0.25},
            'legacy', 1)
        self.assertEqual(legacy.nodes[0].id, 'a')
        self.assertEqual(legacy.nodes[0].approach_yaw, 0.5)


class DockNodeTest(unittest.TestCase):
    """Plan 72 P1: two business node types and dock-specific data."""

    @staticmethod
    def dock_graph(docking=None):
        return GraphSnapshot(
            'm', 1, 1,
            nodes=(
                Node('n1', 'normal', 'N1', 0.0, 0.0),
                Node('n2', 'dock', 'N2', 2.0, 0.0,
                     docking=docking or DockConfig(
                         profile_id='dock-n2', profile_revision=3,
                         handover_yaw=0.5)),
            ),
            edges=(Edge('e12', 'n1', 'n2'), Edge('e21', 'n2', 'n1')),
        )

    def test_legacy_kinds_normalise_to_normal(self):
        self.assertEqual(Node('a', 'station', 'A', 1.0, 1.0).kind, 'normal')
        self.assertEqual(Node('b', 'junction', 'B', 2.0, 1.0).kind, 'normal')
        legacy = legacy_graph_from_stations(
            {'a': {'x': 1.0, 'y': 2.0, 'yaw': 0.5, 'enabled': True}},
            {'dock_mode': 'aruco', 'dock_distance': 0.25}, 'legacy', 1)
        self.assertEqual(legacy.nodes[0].kind, 'normal')

    def test_legacy_dict_without_kind_still_becomes_normal(self):
        graph = graph_from_dict({
            'map_id': 'm', 'map_revision': 1, 'graph_revision': 1,
            'nodes': [{'id': 'a', 'x': 0.0, 'y': 0.0}], 'edges': [],
        })
        self.assertEqual(graph.nodes[0].kind, 'normal')

    def test_dock_round_trip_and_routing_both_directions(self):
        graph = self.dock_graph()
        again = graph_from_dict(graph_to_dict(graph))
        self.assertEqual(again, graph)
        self.assertEqual(
            dijkstra(graph, 'n1', 'n2')[0], ('n1', 'n2'))
        # A dock is a valid start as well: the return journey hands coarse
        # navigation back at the same handover pose.
        self.assertEqual(
            dijkstra(graph, 'n2', 'n1')[0], ('n2', 'n1'))
        compiled = compile_route(graph, 'n1', 'n2', 'm', 1)
        self.assertEqual(compiled.dock, 'nav')
        self.assertIsNone(compiled.dock_distance)

    def test_normal_node_cannot_carry_dock_config(self):
        with self.assertRaises(TopologyError):
            validate_graph(GraphSnapshot('m', 1, 1, nodes=(
                Node('n1', 'normal', 'N1', 0.0, 0.0,
                     docking=DockConfig(
                         profile_id='dock-n1', profile_revision=1)),
            )))

    def test_binding_requires_revision(self):
        with self.assertRaises(TopologyError):
            validate_graph(self.dock_graph(DockConfig(profile_id='dock-n2')))

    def test_only_known_return_modes_are_accepted(self):
        with self.assertRaises(TopologyError):
            validate_graph(self.dock_graph(DockConfig(
                profile_id='dock-n2', profile_revision=1,
                return_policy=DockReturn(mode='forward'))))

    def test_visual_experiment_mode_round_trips(self):
        policy = DockReturn(
            mode='visual_reverse_experiment', scene='lab_clear_corridor',
            rotation_policy='lab_taught_clear_area', speed_m_s=0.01,
            near_speed_m_s=0.005, max_angular_rad_s=0.08,
            turn_yaw=1.5, turn_rate_rad_s=0.10, turn_timeout_s=90.0)
        graph = self.dock_graph(DockConfig(
            profile_id='dock-n2', profile_revision=1, return_policy=policy))
        again = graph_from_dict(graph_to_dict(graph))
        self.assertEqual(again, graph)
        restored = again.nodes[-1].docking.return_policy
        self.assertEqual(restored.mode, 'visual_reverse_experiment')
        self.assertAlmostEqual(restored.turn_yaw, 1.5)
        self.assertAlmostEqual(restored.near_speed_m_s, 0.005)

    def test_visual_experiment_requires_its_scene_and_rotation_policy(self):
        with self.assertRaises(TopologyError):
            validate_graph(self.dock_graph(DockConfig(
                profile_id='dock-n2', profile_revision=1,
                return_policy=DockReturn(
                    mode='visual_reverse_experiment', scene='unknown'))))
        with self.assertRaises(TopologyError):
            validate_graph(self.dock_graph(DockConfig(
                profile_id='dock-n2', profile_revision=1,
                return_policy=DockReturn(
                    mode='visual_reverse_experiment',
                    rotation_policy='unknown'))))

    def test_turn_yaw_is_visual_only_and_bounded(self):
        with self.assertRaises(TopologyError):
            validate_graph(self.dock_graph(DockConfig(
                profile_id='dock-n2', profile_revision=1,
                return_policy=DockReturn(mode='reverse_only', turn_yaw=1.0))))
        with self.assertRaises(TopologyError):
            validate_graph(self.dock_graph(DockConfig(
                profile_id='dock-n2', profile_revision=1,
                return_policy=DockReturn(
                    mode='visual_reverse_experiment', turn_yaw=4.0))))

    def test_return_bounds_are_enforced(self):
        with self.assertRaises(TopologyError):
            validate_graph(self.dock_graph(DockConfig(
                profile_id='dock-n2', profile_revision=1,
                return_policy=DockReturn(speed_m_s=1.0))))


if __name__ == '__main__':
    unittest.main()
