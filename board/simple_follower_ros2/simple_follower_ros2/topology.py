"""Pure topology graph validation, Dijkstra routing, and route compilation.

No ROS import is allowed here.  The compiled point list is directly compatible
with ``WaypointPilot``; execution still uses ALIGN -> DRIVE -> HOLD and never
Nav2 FollowPath/MPPI.
"""

from dataclasses import dataclass
import hashlib
import heapq
import json
import math
import re
from typing import Optional, Tuple

from simple_follower_ros2.map_data import MapError
from simple_follower_ros2.waypoint_pilot import RouteData, Waypoint


ID_PATTERN = re.compile(r'^[A-Za-z0-9][A-Za-z0-9_-]{0,63}$')
NODE_KINDS = ('station', 'junction')
DOCK_MODES = ('nav', 'aruco')
DEFAULT_MIN_EDGE_LENGTH = 0.1
DEFAULT_ROBOT_RADIUS = 0.22
DEFAULT_CLEARANCE_MARGIN = 0.05


class TopologyError(ValueError):
    """Invalid graph, unreachable route, or unsafe geometry."""


@dataclass(frozen=True)
class Node:
    id: str
    kind: str = 'station'
    label: str = ''
    x: float = 0.0
    y: float = 0.0
    approach_yaw: Optional[float] = None
    dock_mode: Optional[str] = None
    dock_distance: Optional[float] = None
    enabled: bool = True


@dataclass(frozen=True)
class Edge:
    id: str
    from_node: str
    to_node: str
    enabled: bool = True


@dataclass(frozen=True)
class GraphSnapshot:
    map_id: str
    map_revision: int
    graph_revision: int
    nodes: Tuple[Node, ...] = ()
    edges: Tuple[Edge, ...] = ()


@dataclass(frozen=True)
class CompiledRoute:
    map_id: str
    map_revision: int
    graph_revision: int
    start_node: str
    goal_node: str
    node_ids: Tuple[str, ...]
    edge_ids: Tuple[str, ...]
    points: Tuple[Waypoint, ...]
    total_length: float
    dock: str
    dock_distance: Optional[float]
    route_hash: str

    def to_route_data(self, name):
        return RouteData(
            name=name,
            points=self.points,
            station=self.goal_node,
            dock=self.dock,
            dock_distance=self.dock_distance,
        )

    def to_payload(self):
        return {
            'map_id': self.map_id,
            'map_revision': self.map_revision,
            'graph_revision': self.graph_revision,
            'start_node': self.start_node,
            'goal_node': self.goal_node,
            'node_ids': list(self.node_ids),
            'edge_ids': list(self.edge_ids),
            'points': [
                {
                    'x': point.x,
                    'y': point.y,
                    **({'yaw': point.yaw} if point.yaw is not None else {}),
                }
                for point in self.points
            ],
            'total_length': self.total_length,
            'dock': self.dock,
            'dock_distance': self.dock_distance,
            'route_hash': self.route_hash,
        }


def _finite(value):
    return isinstance(value, (int, float)) and math.isfinite(float(value))


def _validate_id(value, what):
    if not isinstance(value, str) or not ID_PATTERN.fullmatch(value):
        raise TopologyError(f'{what} ID 只能包含字母、数字、下划线和连字符')


def validate_graph(graph, min_edge_length=DEFAULT_MIN_EDGE_LENGTH):
    if not isinstance(graph, GraphSnapshot):
        raise TopologyError('graph 必须是 GraphSnapshot')
    _validate_id(graph.map_id, 'map')
    if (isinstance(graph.map_revision, bool)
            or not isinstance(graph.map_revision, int)
            or graph.map_revision < 0):
        raise TopologyError('map_revision 必须是非负整数')
    if (isinstance(graph.graph_revision, bool)
            or not isinstance(graph.graph_revision, int)
            or graph.graph_revision < 0):
        raise TopologyError('graph_revision 必须是非负整数')

    nodes = {}
    for node in graph.nodes:
        _validate_id(node.id, 'node')
        if node.id in nodes:
            raise TopologyError(f'节点 ID 重复: {node.id}')
        if node.kind not in NODE_KINDS:
            raise TopologyError(f'节点 {node.id} kind 无效')
        if not _finite(node.x) or not _finite(node.y):
            raise TopologyError(f'节点 {node.id} 坐标不是有限数值')
        if node.approach_yaw is not None and not _finite(node.approach_yaw):
            raise TopologyError(f'节点 {node.id} approach_yaw 无效')
        if node.dock_mode is not None and node.dock_mode not in DOCK_MODES:
            raise TopologyError(f'节点 {node.id} dock_mode 无效')
        if node.dock_distance is not None and (
                not _finite(node.dock_distance) or node.dock_distance <= 0):
            raise TopologyError(f'节点 {node.id} dock_distance 必须是正数')
        if not isinstance(node.enabled, bool):
            raise TopologyError(f'节点 {node.id} enabled 必须是布尔值')
        nodes[node.id] = node

    edge_ids = set()
    directed = set()
    for edge in graph.edges:
        _validate_id(edge.id, 'edge')
        if edge.id in edge_ids:
            raise TopologyError(f'边 ID 重复: {edge.id}')
        edge_ids.add(edge.id)
        if edge.from_node not in nodes or edge.to_node not in nodes:
            raise TopologyError(f'边 {edge.id} 端点不存在')
        if edge.from_node == edge.to_node:
            raise TopologyError(f'边 {edge.id} 不能是自环')
        pair = (edge.from_node, edge.to_node)
        if pair in directed:
            raise TopologyError(f'重复有向边: {edge.from_node} -> {edge.to_node}')
        directed.add(pair)
        if not isinstance(edge.enabled, bool):
            raise TopologyError(f'边 {edge.id} enabled 必须是布尔值')
        source = nodes[edge.from_node]
        target = nodes[edge.to_node]
        length = math.hypot(target.x - source.x, target.y - source.y)
        if length <= min_edge_length:
            raise TopologyError(f'边 {edge.id} 过短或两端重合')
    return nodes


def _edge_length(nodes, edge):
    source = nodes[edge.from_node]
    target = nodes[edge.to_node]
    return math.hypot(target.x - source.x, target.y - source.y)


def dijkstra(graph, start_node, goal_node):
    nodes = validate_graph(graph)
    for node_id in (start_node, goal_node):
        if node_id not in nodes:
            raise TopologyError(f'未知节点: {node_id}')
        if not nodes[node_id].enabled:
            raise TopologyError(f'节点未启用: {node_id}')
        if nodes[node_id].kind != 'station':
            raise TopologyError(f'起点/终点必须是 station: {node_id}')
    if start_node == goal_node:
        raise TopologyError('起点和终点不能相同')

    adjacency = {}
    for edge in graph.edges:
        if not edge.enabled:
            continue
        adjacency.setdefault(edge.from_node, []).append(edge)
    for edges in adjacency.values():
        edges.sort(key=lambda item: (item.to_node, item.id))

    distances = {start_node: 0.0}
    previous = {}
    queue = [(0.0, start_node)]
    visited = set()
    while queue:
        distance, node_id = heapq.heappop(queue)
        if node_id in visited:
            continue
        visited.add(node_id)
        if node_id == goal_node:
            break
        for edge in adjacency.get(node_id, ()):
            target = edge.to_node
            if target in visited:
                continue
            candidate = distance + _edge_length(nodes, edge)
            if candidate < distances.get(target, math.inf):
                distances[target] = candidate
                previous[target] = (node_id, edge.id)
                heapq.heappush(queue, (candidate, target))

    if goal_node not in distances:
        raise TopologyError(f'从 {start_node} 到 {goal_node} 不可达')
    node_ids = [goal_node]
    edge_ids = []
    current = goal_node
    while current != start_node:
        previous_node, edge_id = previous[current]
        edge_ids.append(edge_id)
        node_ids.append(previous_node)
        current = previous_node
    node_ids.reverse()
    edge_ids.reverse()
    return tuple(node_ids), tuple(edge_ids)


def _route_hash(payload):
    encoded = json.dumps(
        payload, sort_keys=True, separators=(',', ':'),
        ensure_ascii=False).encode('utf-8')
    return hashlib.sha256(encoded).hexdigest()


def hash_route_payload(payload):
    data = dict(payload or {})
    data.pop('route_hash', None)
    data.pop('points', None)
    return _route_hash(data)


def compile_route(graph, start_node, goal_node, active_map_id,
                  active_map_revision, grid=None,
                  robot_radius=DEFAULT_ROBOT_RADIUS,
                  clearance_margin=DEFAULT_CLEARANCE_MARGIN,
                  require_clearance=False):
    nodes = validate_graph(graph)
    if graph.map_id != active_map_id:
        raise TopologyError('路线图与活动地图不一致')
    if graph.map_revision != active_map_revision:
        raise TopologyError('路线图 revision 与活动地图 revision 不一致')
    node_ids, edge_ids = dijkstra(graph, start_node, goal_node)

    points = []
    total_length = 0.0
    edges = {edge.id: edge for edge in graph.edges}
    for index, node_id in enumerate(node_ids):
        node = nodes[node_id]
        final = index == len(node_ids) - 1
        points.append(Waypoint(
            x=float(node.x),
            y=float(node.y),
            yaw=(float(node.approach_yaw)
                 if final and node.approach_yaw is not None else None),
        ))
        if index > 0:
            total_length += _edge_length(nodes, edges[edge_ids[index - 1]])

    goal = nodes[goal_node]
    dock = goal.dock_mode or 'aruco'
    payload = {
        'map_id': graph.map_id,
        'map_revision': graph.map_revision,
        'graph_revision': graph.graph_revision,
        'start_node': start_node,
        'goal_node': goal_node,
        'node_ids': list(node_ids),
        'edge_ids': list(edge_ids),
        'total_length': round(total_length, 6),
        'dock': dock,
        'dock_distance': goal.dock_distance,
    }
    compiled = CompiledRoute(
        map_id=graph.map_id,
        map_revision=graph.map_revision,
        graph_revision=graph.graph_revision,
        start_node=start_node,
        goal_node=goal_node,
        node_ids=node_ids,
        edge_ids=edge_ids,
        points=tuple(points),
        total_length=round(total_length, 6),
        dock=dock,
        dock_distance=goal.dock_distance,
        route_hash=_route_hash(payload),
    )
    if require_clearance:
        if grid is None:
            raise TopologyError('启用几何校验时必须提供 occupancy grid')
        validate_route_geometry(
            grid, compiled, robot_radius=robot_radius,
            clearance_margin=clearance_margin)
    return compiled


def validate_route_geometry(grid, compiled, robot_radius=DEFAULT_ROBOT_RADIUS,
                            clearance_margin=DEFAULT_CLEARANCE_MARGIN):
    radius = robot_radius + clearance_margin
    cells = max(0, math.ceil(radius / grid.resolution))
    span = (2 * cells + 1) * grid.resolution
    nodes = {
        point_index: point
        for point_index, point in enumerate(compiled.points)
    }
    for point_index, point in enumerate(compiled.points):
        if not grid.circle_clear(point.x, point.y, radius):
            raise TopologyError(
                f'节点 {compiled.node_ids[point_index]} 旋转净空不足'
                f'（检查 {2 * cells + 1}×{2 * cells + 1} 格 '
                f'≈ {span:.2f}×{span:.2f} m；'
                f'车体半径 {robot_radius:.2f} + 余量 {clearance_margin:.2f}）')
    for index, (start_id, end_id) in enumerate(
            zip(compiled.node_ids, compiled.node_ids[1:])):
        start = nodes[index]
        end = nodes[index + 1]
        if not grid.segment_clear(
                (start.x, start.y), (end.x, end.y), radius):
            raise TopologyError(
                f'边 {compiled.edge_ids[index]} ({start_id}->{end_id}) '
                f'通行净空不足（检查 {2 * cells + 1}×{2 * cells + 1} 格 '
                f'≈ {span:.2f}×{span:.2f} m）')
    return True


def graph_to_dict(graph):
    return {
        'map_id': graph.map_id,
        'map_revision': graph.map_revision,
        'graph_revision': graph.graph_revision,
        'nodes': [
            {
                'id': node.id,
                'kind': node.kind,
                'label': node.label,
                'x': node.x,
                'y': node.y,
                'approach_yaw': node.approach_yaw,
                'dock_mode': node.dock_mode,
                'dock_distance': node.dock_distance,
                'enabled': node.enabled,
            }
            for node in sorted(graph.nodes, key=lambda item: item.id)
        ],
        'edges': [
            {
                'id': edge.id,
                'from_node': edge.from_node,
                'to_node': edge.to_node,
                'enabled': edge.enabled,
            }
            for edge in sorted(graph.edges, key=lambda item: item.id)
        ],
    }


def graph_from_dict(data):
    if not isinstance(data, dict):
        raise TopologyError('graph 必须是 JSON 对象')
    try:
        nodes = tuple(
            Node(
                id=str(item['id']),
                kind=str(item.get('kind', 'station')),
                label=str(item.get('label', '')),
                x=float(item['x']),
                y=float(item['y']),
                approach_yaw=(float(item['approach_yaw'])
                              if item.get('approach_yaw') is not None
                              else None),
                dock_mode=(str(item['dock_mode']).lower()
                           if item.get('dock_mode') else None),
                dock_distance=(float(item['dock_distance'])
                               if item.get('dock_distance') is not None
                               else None),
                enabled=bool(item.get('enabled', True)),
            )
            for item in data.get('nodes', [])
        )
        edges = tuple(
            Edge(
                id=str(item['id']),
                from_node=str(item['from_node']),
                to_node=str(item['to_node']),
                enabled=bool(item.get('enabled', True)),
            )
            for item in data.get('edges', [])
        )
        nodes = tuple(sorted(nodes, key=lambda item: item.id))
        edges = tuple(sorted(edges, key=lambda item: item.id))
    except (KeyError, TypeError, ValueError) as error:
        raise TopologyError(f'graph 数据无效: {error}') from error
    graph = GraphSnapshot(
        map_id=str(data.get('map_id', '')),
        map_revision=int(data.get('map_revision', 0)),
        graph_revision=int(data.get('graph_revision', 0)),
        nodes=nodes,
        edges=edges,
    )
    validate_graph(graph)
    return graph


def legacy_graph_from_stations(stations, site, map_id, map_revision,
                               graph_revision=1):
    nodes = []
    for name in sorted(stations):
        item = stations[name]
        node_id = str(name).lower()
        _validate_id(node_id, 'node')
        yaw = item.get('yaw')
        nodes.append(Node(
            id=node_id,
            kind='station',
            label=node_id.upper(),
            x=float(item.get('x', 0.0)),
            y=float(item.get('y', 0.0)),
            approach_yaw=(float(yaw) if yaw is not None else None),
            dock_mode=item.get('dock') or site.get('dock_mode'),
            dock_distance=item.get('dock_distance'),
            enabled=bool(item.get('enabled', True)),
        ))
    graph = GraphSnapshot(
        map_id=map_id,
        map_revision=map_revision,
        graph_revision=graph_revision,
        nodes=tuple(nodes),
        edges=(),
    )
    validate_graph(graph)
    return graph


def map_occupancy_for_route(map_yaml_path):
    from simple_follower_ros2.map_data import load_occupancy
    try:
        return load_occupancy(map_yaml_path)
    except MapError as error:
        raise TopologyError(str(error)) from error
