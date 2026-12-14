"""Pure topology graph validation, Dijkstra routing, and route compilation.

No ROS import is allowed here.  The compiled point list is directly compatible
with ``WaypointPilot``; execution still uses ALIGN -> DRIVE -> HOLD and never
Nav2 FollowPath/MPPI.
"""

from dataclasses import dataclass, field, replace
import hashlib
import heapq
from ipaddress import IPv4Address
import json
import math
import re
from typing import Optional, Tuple

from simple_follower_ros2.docking_debug import FORWARD_STRATEGY, LINE_STRATEGY
from simple_follower_ros2.map_data import MapError
from simple_follower_ros2.ordinary_arrival import (
    EXECUTION_PROFILE_NAV_LINE_STOP_V2,
    EXECUTION_PROFILE_NAV_LINE_STOP_V25,
    ROLE_PASS_THROUGH,
    straight_through,
    FAIL_PROFILE_REQUIRED,
    FAIL_PROFILE_UNSUPPORTED,
    POLICY_INCOMING_HEADING_V2,
    ROLE_ORDINARY_STOP,
    ROLE_START_ANCHOR,
    YAW_SOURCE_INCOMING,
    YAW_SOURCE_NONE,
    expand_execution_profile,
    incoming_yaw,
    normalize_arrival_policy,
    normalize_contract_version,
    validate_line_route,
    validate_route,
)
from simple_follower_ros2.waypoint_pilot import RouteData, Waypoint


ID_PATTERN = re.compile(r'^[A-Za-z0-9][A-Za-z0-9_-]{0,63}$')
#: Business node types (plan 70/72).  ``station``/``junction`` are only import
#: aliases: ``Node`` normalises them to ``normal`` so an old graph (or an old
#: test fixture) reads as the same two business types instead of a third kind.
NODE_KINDS = ('normal', 'dock')
LEGACY_NODE_KINDS = {'station': 'normal', 'junction': 'normal'}
DOCK_MODES = ('nav', 'aruco')
MAX_DOCKS_PER_MAP = 2
#: Reference values, not site measurements.  Plan 72 P1: the operator may edit
#: every one of them; the numbers below only make a freshly taught dock
#: executable instead of silently treating ``null`` as zero.  The actual
#: reverse run is still bounded by the P2 controller.
DOCK_RETURN_DEFAULTS = {
    'mode': 'reverse_only',
    'scene': 'lab_clear_corridor',
    'max_distance_m': 2.0,
    'speed_m_s': 0.03,
    'near_speed_m_s': 0.005,
    'tolerance_m': 0.05,
    'timeout_s': 120.0,
    'max_lateral_error_m': 0.10,
    'max_angular_rad_s': 0.08,
    'visual_distance_tolerance_m': 0.03,
    'visual_lateral_tolerance_m': 0.03,
    'visual_yaw_tolerance_deg': 5.0,
    'turn_yaw': None,
    'turn_rate_rad_s': 0.10,
    'turn_timeout_s': 60.0,
    'rotation_policy': 'lab_taught_clear_area',
}
#: ``reverse_only`` is the historical odom-trajectory return.  Plan 79 adds the
#: experiment mode that reverses on the front camera's marker geometry, using a
#: field-cleared corridor instead of a rear sensor.  The old mode and its rear
#: gate are kept; the experiment is never selected implicitly.
DOCK_RETURN_MODES = ('reverse_only', 'visual_reverse_experiment')
DOCK_RETURN_SCENES = ('lab_clear_corridor',)
DOCK_RETURN_ROTATION_POLICIES = ('lab_taught_clear_area',)
DOCK_WAIT_TIMEOUT_S = 10.0
DEFAULT_MIN_EDGE_LENGTH = 0.1
DEFAULT_ROBOT_RADIUS = 0.22
DEFAULT_CLEARANCE_MARGIN = 0.05


class TopologyError(ValueError):
    """Invalid graph, unreachable route, or unsafe geometry."""


@dataclass(frozen=True)
class DockReturn:
    """Return policy of one dock (plan 70 section 7, extended by plan 79).

    ``reverse_only`` follows the recorded inbound odom trajectory and is gated
    by a rear sweep.  ``visual_reverse_experiment`` opposes the *front* ArUco
    observation to the handover reference frozen during the same task and does
    **not** claim rear coverage: the corridor is cleared by the experiment
    operator (``scene``), and the optional handover-area turn uses only the
    radar's real field of view (``rotation_policy``).

    All values are bounds for the controller, never a substitute for the
    recorded inbound trajectory.  ``turn_yaw`` is the map heading the vehicle
    should face after the turn; ``None`` means "no extra turn".
    """

    mode: str = DOCK_RETURN_DEFAULTS['mode']
    scene: str = DOCK_RETURN_DEFAULTS['scene']
    max_distance_m: float = DOCK_RETURN_DEFAULTS['max_distance_m']
    speed_m_s: float = DOCK_RETURN_DEFAULTS['speed_m_s']
    near_speed_m_s: float = DOCK_RETURN_DEFAULTS['near_speed_m_s']
    tolerance_m: float = DOCK_RETURN_DEFAULTS['tolerance_m']
    timeout_s: float = DOCK_RETURN_DEFAULTS['timeout_s']
    max_lateral_error_m: float = DOCK_RETURN_DEFAULTS['max_lateral_error_m']
    max_angular_rad_s: float = DOCK_RETURN_DEFAULTS['max_angular_rad_s']
    visual_distance_tolerance_m: float = \
        DOCK_RETURN_DEFAULTS['visual_distance_tolerance_m']
    visual_lateral_tolerance_m: float = \
        DOCK_RETURN_DEFAULTS['visual_lateral_tolerance_m']
    visual_yaw_tolerance_deg: float = \
        DOCK_RETURN_DEFAULTS['visual_yaw_tolerance_deg']
    turn_yaw: Optional[float] = DOCK_RETURN_DEFAULTS['turn_yaw']
    turn_rate_rad_s: float = DOCK_RETURN_DEFAULTS['turn_rate_rad_s']
    turn_timeout_s: float = DOCK_RETURN_DEFAULTS['turn_timeout_s']
    rotation_policy: str = DOCK_RETURN_DEFAULTS['rotation_policy']

    @property
    def experimental(self):
        return self.mode == 'visual_reverse_experiment'

    def to_dict(self):
        return {
            'mode': self.mode,
            'scene': self.scene,
            'max_distance_m': self.max_distance_m,
            'speed_m_s': self.speed_m_s,
            'near_speed_m_s': self.near_speed_m_s,
            'tolerance_m': self.tolerance_m,
            'timeout_s': self.timeout_s,
            'max_lateral_error_m': self.max_lateral_error_m,
            'max_angular_rad_s': self.max_angular_rad_s,
            'visual_distance_tolerance_m': self.visual_distance_tolerance_m,
            'visual_lateral_tolerance_m': self.visual_lateral_tolerance_m,
            'visual_yaw_tolerance_deg': self.visual_yaw_tolerance_deg,
            'turn_yaw': self.turn_yaw,
            'turn_rate_rad_s': self.turn_rate_rad_s,
            'turn_timeout_s': self.turn_timeout_s,
            'rotation_policy': self.rotation_policy,
        }


@dataclass(frozen=True)
class DockConfig:
    """Dock-specific node data; only valid on ``kind == 'dock'`` nodes."""

    profile_id: Optional[str] = None
    profile_revision: Optional[int] = None
    handover_yaw: Optional[float] = None
    wait_timeout_s: float = DOCK_WAIT_TIMEOUT_S
    return_policy: DockReturn = field(default_factory=DockReturn)
    forward_strategy: str = LINE_STRATEGY
    plc_ip: Optional[str] = None

    def __post_init__(self):
        # Upgrade legacy graph nodes at the topology boundary. Previously
        # frozen task snapshots use their own decoder and keep their hash.
        if self.forward_strategy == FORWARD_STRATEGY:
            object.__setattr__(self, 'forward_strategy', LINE_STRATEGY)
        if self.forward_strategy != LINE_STRATEGY:
            raise TopologyError('码头精停策略无效')
        if self.plc_ip is not None and not isinstance(self.plc_ip, str):
            raise TopologyError('站台 PLC IP 必须是有效的 IPv4 地址')
        value = self.plc_ip.strip() if isinstance(self.plc_ip, str) else self.plc_ip
        if value in (None, ''):
            object.__setattr__(self, 'plc_ip', None)
            return
        try:
            address = IPv4Address(value)
        except ValueError as error:
            raise TopologyError('站台 PLC IP 必须是有效的 IPv4 地址') from error
        object.__setattr__(self, 'plc_ip', str(address))

    def to_dict(self):
        return {
            'forward_strategy': self.forward_strategy,
            **({'plc_ip': self.plc_ip} if self.plc_ip else {}),
            'profile_id': self.profile_id,
            'profile_revision': self.profile_revision,
            'handover_yaw': self.handover_yaw,
            'wait_timeout_s': self.wait_timeout_s,
            'return': self.return_policy.to_dict(),
        }


def dock_return_from_dict(data):
    if data is None:
        return DockReturn()
    if not isinstance(data, dict):
        raise TopologyError('码头返航配置必须是对象')
    merged = dict(DOCK_RETURN_DEFAULTS)
    for key in merged:
        if key in data and data[key] is not None:
            merged[key] = data[key]
    for key in ('mode', 'scene', 'rotation_policy'):
        merged[key] = str(merged.get(key) or '').strip().lower()
    try:
        for key in ('max_distance_m', 'speed_m_s', 'near_speed_m_s',
                    'tolerance_m', 'timeout_s', 'max_lateral_error_m',
                    'max_angular_rad_s', 'visual_distance_tolerance_m',
                    'visual_lateral_tolerance_m', 'visual_yaw_tolerance_deg',
                    'turn_rate_rad_s', 'turn_timeout_s'):
            merged[key] = float(merged[key])
        turn_yaw = merged.get('turn_yaw')
        merged['turn_yaw'] = (None if turn_yaw in (None, '')
                              else float(turn_yaw))
    except (TypeError, ValueError) as error:
        raise TopologyError(f'码头返航数值无效: {error}') from error
    return DockReturn(**merged)


def dock_config_from_dict(data):
    if data is None:
        return None
    if not isinstance(data, dict):
        raise TopologyError('码头配置 docking 必须是对象')
    profile_id = data.get('profile_id')
    if profile_id in ('', None):
        profile_id = None
    elif not isinstance(profile_id, str) or not ID_PATTERN.fullmatch(
            profile_id):
        raise TopologyError('码头 profile_id 只能包含字母、数字、下划线和连字符')
    revision = data.get('profile_revision')
    if revision in ('', None):
        revision = None
    elif isinstance(revision, bool) or not isinstance(revision, int) \
            or revision < 1:
        raise TopologyError('码头 profile_revision 必须是正整数')
    handover = data.get('handover_yaw')
    if handover in ('', None):
        handover = None
    else:
        try:
            handover = float(handover)
        except (TypeError, ValueError) as error:
            raise TopologyError('码头交接朝向必须是数值') from error
        if not math.isfinite(handover):
            raise TopologyError('码头交接朝向必须是有限数值')
        if abs(handover) > math.pi + 1e-6:
            raise TopologyError('码头交接朝向必须在 -π～π 之间')
    wait = data.get('wait_timeout_s', DOCK_WAIT_TIMEOUT_S)
    try:
        wait = float(wait)
    except (TypeError, ValueError) as error:
        raise TopologyError('码头等标签窗口必须是数值') from error
    return DockConfig(
        profile_id=profile_id,
        profile_revision=revision,
        handover_yaw=handover,
        wait_timeout_s=wait,
        return_policy=dock_return_from_dict(data.get('return')),
        forward_strategy=data.get('forward_strategy', LINE_STRATEGY),
        plc_ip=data.get('plc_ip'),
    )


@dataclass(frozen=True)
class Node:
    id: str
    kind: str = 'normal'
    label: str = ''
    x: float = 0.0
    y: float = 0.0
    approach_yaw: Optional[float] = None
    dock_mode: Optional[str] = None
    dock_distance: Optional[float] = None
    enabled: bool = True
    docking: Optional[DockConfig] = None

    def __post_init__(self):
        # Legacy import compatibility, not a third business type: an old graph
        # or fixture that says station/junction becomes ``normal`` before any
        # validation or routing sees it.
        kind = LEGACY_NODE_KINDS.get(self.kind, self.kind)
        if kind != self.kind:
            object.__setattr__(self, 'kind', kind)
        if isinstance(self.docking, dict):
            object.__setattr__(
                self, 'docking', dock_config_from_dict(self.docking))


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
    #: Immutable controller choice for this mission snapshot (S2).  ``None``
    #: means the V2 pilot; the field is part of the route hash so a task can
    #: never change controller between planning and execution.
    pilot_version: Optional[str] = None
    #: Report 44: explicit ordinary-node arrival policy and its immutable,
    #: validated configuration snapshot.  Both are part of the route hash.
    arrival_policy: Optional[str] = None
    arrival_config: Optional[dict] = None
    #: Plan 50: one versioned execution profile plus the fields it expands to.
    #: They are frozen in the payload (and therefore in the hash) so a task can
    #: never change law between planning and execution.
    execution_profile: Optional[str] = None
    guidance_policy: Optional[str] = None
    contract_version: Optional[str] = None
    implementation_id: Optional[str] = None
    config_hash: Optional[str] = None
    profile_label: Optional[str] = None
    legacy_compat: bool = False
    segment_capabilities: Tuple[dict, ...] = ()

    topology_entry: Optional[dict] = None

    @property
    def is_line_stop_v2(self):
        return self.arrival_policy == POLICY_INCOMING_HEADING_V2

    def to_route_data(self, name):
        return RouteData(
            name=name,
            points=self.points,
            station=self.goal_node,
            dock=self.dock,
            dock_distance=self.dock_distance,
            pilot_version=self.pilot_version,
            arrival_policy=self.arrival_policy,
            arrival_config=self.arrival_config,
            execution_profile=self.execution_profile,
            contract_version=self.contract_version,
            implementation_id=self.implementation_id,
            guidance_policy=self.guidance_policy,
            profile_label=self.profile_label,
        )

    def to_payload(self):
        if self.arrival_policy:
            # New policy: the frozen per-point heading/role/spin permission is
            # part of the payload and therefore of the hash.  Dropping it (the
            # historical algorithm) would leave the arrival target unprotected.
            points = [
                {
                    'x': point.x,
                    'y': point.y,
                    **({'yaw': point.yaw} if point.yaw is not None else {}),
                    'node_id': point.node_id,
                    'stop_role': point.stop_role,
                    'yaw_source': point.yaw_source,
                    'spin_allowed': bool(point.spin_allowed),
                }
                for point in self.points
            ]
        else:
            points = [
                {
                    'x': point.x,
                    'y': point.y,
                    **({'yaw': point.yaw} if point.yaw is not None else {}),
                }
                for point in self.points
            ]
        payload = {
            'map_id': self.map_id,
            'map_revision': self.map_revision,
            'graph_revision': self.graph_revision,
            'start_node': self.start_node,
            'goal_node': self.goal_node,
            'node_ids': list(self.node_ids),
            'edge_ids': list(self.edge_ids),
            'points': points,
            'total_length': self.total_length,
            'dock': self.dock,
            'dock_distance': self.dock_distance,
            'route_hash': self.route_hash,
            **({'pilot_version': self.pilot_version}
               if self.pilot_version else {}),
        }
        if self.topology_entry is not None:
            payload['topology_entry'] = self.topology_entry
        if self.arrival_policy:
            payload['arrival_policy'] = self.arrival_policy
            payload['arrival_config'] = self.arrival_config
        if self.execution_profile:
            payload['execution_profile'] = self.execution_profile
        if self.guidance_policy:
            payload['guidance_policy'] = self.guidance_policy
        if self.contract_version:
            payload['contract_version'] = self.contract_version
        if self.implementation_id:
            payload['implementation_id'] = self.implementation_id
        if self.config_hash:
            payload['config_hash'] = self.config_hash
        return payload


def _finite(value):
    return isinstance(value, (int, float)) and math.isfinite(float(value))


def _validate_id(value, what):
    if not isinstance(value, str) or not ID_PATTERN.fullmatch(value):
        raise TopologyError(f'{what} ID 只能包含字母、数字、下划线和连字符')


def _validate_dock_config(node):
    """Range checks for a dock node; missing teaching is not a graph error.

    An unbound dock (no profile, no handover) may be saved so the operator can
    build the graph first; the *preview* refuses NAV_DOCK with a specific
    blocker instead of pretending a null angle is zero.
    """

    dock = node.docking
    if dock is None:
        return
    if node.kind != 'dock':
        raise TopologyError(f'普通节点 {node.id} 不能带码头配置')
    if dock.profile_id and dock.profile_revision is None:
        raise TopologyError(f'码头 {node.id} 绑定了 profile 但缺少 revision')
    if not _finite(dock.wait_timeout_s) or not (
            1.0 <= dock.wait_timeout_s <= 120.0):
        raise TopologyError(f'码头 {node.id} 等标签窗口必须在 1～120 s')
    policy = dock.return_policy
    if policy.mode not in DOCK_RETURN_MODES:
        raise TopologyError(
            f'码头 {node.id} 返航方式只能是 '
            + ' 或 '.join(DOCK_RETURN_MODES) + '，不允许其它离港方式')
    if policy.mode == 'visual_reverse_experiment':
        if policy.scene not in DOCK_RETURN_SCENES:
            raise TopologyError(
                f'码头 {node.id} 视觉退出场景必须是 '
                + ' 或 '.join(DOCK_RETURN_SCENES))
        if policy.rotation_policy not in DOCK_RETURN_ROTATION_POLICIES:
            raise TopologyError(
                f'码头 {node.id} 交接区转向前提必须是 '
                + ' 或 '.join(DOCK_RETURN_ROTATION_POLICIES))
    checks = (
        ('max_distance_m', policy.max_distance_m, 0.05, 10.0, '最大倒车距离'),
        ('speed_m_s', policy.speed_m_s, 0.005, 0.10, '倒车速度'),
        ('near_speed_m_s', policy.near_speed_m_s, 0.002, 0.05,
         '接近退出终点速度'),
        ('tolerance_m', policy.tolerance_m, 0.01, 0.30, '到位容差'),
        ('timeout_s', policy.timeout_s, 5.0, 600.0, '返航超时'),
        ('max_lateral_error_m', policy.max_lateral_error_m, 0.02, 0.50,
         '轨迹横向偏差上限'),
        ('max_angular_rad_s', policy.max_angular_rad_s, 0.02, 0.30,
         '倒车最高角速度'),
        ('visual_distance_tolerance_m', policy.visual_distance_tolerance_m,
         0.005, 0.15, '视觉距离容差'),
        ('visual_lateral_tolerance_m', policy.visual_lateral_tolerance_m,
         0.005, 0.15, '视觉横向容差'),
        ('visual_yaw_tolerance_deg', policy.visual_yaw_tolerance_deg,
         0.5, 20.0, '视觉角度容差'),
        ('turn_rate_rad_s', policy.turn_rate_rad_s, 0.02, 0.30,
         '交接区转向角速度'),
        ('turn_timeout_s', policy.turn_timeout_s, 5.0, 300.0,
         '交接区转向超时'),
    )
    for label, value, low, high, name in checks:
        if not _finite(value) or not (low <= value <= high):
            raise TopologyError(
                f'码头 {node.id} {name}必须在 {low:g}～{high:g} 之间')
    if policy.turn_yaw is not None:
        if not _finite(policy.turn_yaw) or abs(policy.turn_yaw) > math.pi + 1e-6:
            raise TopologyError(
                f'码头 {node.id} 退出转向朝向必须是 -π～π 的有限数值')
        if policy.mode != 'visual_reverse_experiment':
            raise TopologyError(
                f'码头 {node.id} 只有视觉退出实验模式支持退出转向')
    return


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
        _validate_dock_config(node)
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


def validate_dock_stations(graph):
    """Validate the station configuration on graph writes."""
    docks = [node for node in graph.nodes if node.kind == 'dock']
    if len(docks) > MAX_DOCKS_PER_MAP:
        raise TopologyError(f'每张地图最多配置 {MAX_DOCKS_PER_MAP} 个精停码头')
    bindings = {}
    for node in docks:
        ip = node.docking.plc_ip if node.docking is not None else None
        if ip is None:
            continue
        if ip in bindings:
            raise TopologyError(f'站台 PLC IP {ip} 已绑定码头 {bindings[ip]}')
        bindings[ip] = node.id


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
    """Hash a mission route payload.

    Historical payloads drop ``points``: the old compiler hashed the node/edge
    list only, and every stored mission must keep the exact hash it was created
    with.  The report 44 policy needs the per-point frozen heading, role and
    spin permission inside the hash, so a payload that names a known
    ``arrival_policy`` keeps ``points`` (and ``arrival_config``) and hashes the
    whole canonical object.  An unknown non-empty policy is refused rather than
    silently hashed with the legacy rule.
    """

    data = dict(payload or {})
    data.pop('route_hash', None)
    policy = normalize_arrival_policy(data.get('arrival_policy'))
    if policy is None:
        data.pop('points', None)
        data.pop('arrival_config', None)
    return _route_hash(data)


def explicit_route(graph, nodes, start_node, goal_node, ordered_node_ids):
    if (not isinstance(ordered_node_ids, list)
            or not 2 <= len(ordered_node_ids) <= 20
            or any(not isinstance(node_id, str) or not node_id
                   for node_id in ordered_node_ids)):
        raise TopologyError('自定义路线需要 2 至 20 个有效节点')
    if (ordered_node_ids[0] != start_node
            or ordered_node_ids[-1] != goal_node):
        raise TopologyError('自定义路线首末节点与起终点不一致')
    for node_id in ordered_node_ids:
        if node_id not in nodes or not nodes[node_id].enabled:
            raise TopologyError(f'节点不存在或未启用: {node_id}')
    directed = {(edge.from_node, edge.to_node): edge.id
                for edge in graph.edges if edge.enabled}
    edge_ids = []
    for pair in zip(ordered_node_ids, ordered_node_ids[1:]):
        if pair not in directed:
            raise TopologyError(f'缺少启用的有向边: {pair[0]} → {pair[1]}')
        edge_ids.append(directed[pair])
    return tuple(ordered_node_ids), tuple(edge_ids)


def compile_route(graph, start_node, goal_node, active_map_id,
                  active_map_revision, grid=None,
                  robot_radius=DEFAULT_ROBOT_RADIUS,
                  clearance_margin=DEFAULT_CLEARANCE_MARGIN,
                  require_clearance=False, pilot_version=None,
                  arrival_policy=None, ordinary_config=None,
                  execution_profile=None, implementation_id=None,
                  allow_test_evidence=False, ordered_node_ids=None):
    """Compile one directed route into waypoints.

    ``execution_profile`` is plan 50's versioned switch: it expands to the
    pilot, guidance policy, arrival policy and contract, and everything is
    frozen in the payload.  ``arrival_policy`` alone keeps report 44's opt-in
    behaviour (V1 unchanged); asking for the V2 policy without a profile is
    refused, because a route that names V2 must also name its contract.
    """

    expanded = expand_execution_profile(execution_profile)
    requested_policy = normalize_arrival_policy(arrival_policy)
    if expanded is not None:
        profile_policy = expanded['arrival_policy']
        if requested_policy is not None and requested_policy != profile_policy:
            raise TopologyError(
                f'arrival_policy 与 execution_profile={execution_profile} '
                '展开值不一致')
        requested_policy = profile_policy
        pilot_version = expanded['pilot_version']
    elif requested_policy == POLICY_INCOMING_HEADING_V2:
        raise TopologyError(
            '选择 incoming_heading_v2 时必须同时给出 execution_profile='
            + EXECUTION_PROFILE_NAV_LINE_STOP_V2)
    policy = requested_policy
    guidance_policy = (expanded or {}).get('guidance_policy')
    contract_version = normalize_contract_version(
        (expanded or {}).get('contract_version'))
    if contract_version is not None and expanded is None:
        raise TopologyError(
            '给出了 contract_version 但没有 execution_profile，拒绝编译')
    nodes = validate_graph(graph)
    if graph.map_id != active_map_id:
        raise TopologyError('路线图与活动地图不一致')
    if graph.map_revision != active_map_revision:
        raise TopologyError('路线图 revision 与活动地图 revision 不一致')
    if ordered_node_ids is None:
        node_ids, edge_ids = dijkstra(graph, start_node, goal_node)
    else:
        node_ids, edge_ids = explicit_route(
            graph, nodes, start_node, goal_node, ordered_node_ids)

    # A dock node's legacy approach_yaw/dock_mode are historical columns.  The
    # shared per-node stop policy must not read them as "fixed yaw"/"visual
    # docking": those meanings belong to the dock profile, and passing them here
    # would make an old value block a legitimate NAV_DOCK preview.
    node_facts = [
        {'id': item.id, 'kind': item.kind,
         'approach_yaw': (None if item.kind == 'dock'
                          else item.approach_yaw),
         'dock_mode': (None if item.kind == 'dock' else item.dock_mode)}
        for item in graph.nodes
    ]

    if policy == POLICY_INCOMING_HEADING_V2:
        validate_line_route(
            ordinary_config,
            map_id=graph.map_id, map_revision=graph.map_revision,
            graph_revision=graph.graph_revision, node_ids=node_ids,
            node_facts=node_facts,
            points=None,
            allow_test_evidence=allow_test_evidence)
        if pilot_version == 'navigation_v3_shadow':
            raise TopologyError(
                '新策略不能由影子控制器执行：影子只记录、不驱动')
    elif policy:
        # Refuses (with a stable code) when the route has no on-site
        # permission, a fixed approach yaw, docking semantics, or a stale map.
        validate_route(
            ordinary_config,
            map_id=graph.map_id, map_revision=graph.map_revision,
            graph_revision=graph.graph_revision, node_ids=node_ids,
            node_facts=node_facts)
        if pilot_version == 'navigation_v3_shadow':
            raise TopologyError(
                '新策略不能由影子控制器执行：影子只记录、不驱动')

    points = []
    total_length = 0.0
    edges = {edge.id: edge for edge in graph.edges}
    for index, node_id in enumerate(node_ids):
        node = nodes[node_id]
        final = index == len(node_ids) - 1
        if policy:
            if index == 0:
                points.append(Waypoint(
                    x=float(node.x), y=float(node.y), yaw=None,
                    node_id=node_id, stop_role=ROLE_START_ANCHOR,
                    yaw_source=YAW_SOURCE_NONE,
                    spin_allowed=ordinary_config.node_spin_allowed(node_id)))
            else:
                previous = nodes[node_ids[index - 1]]
                yaw = incoming_yaw((previous.x, previous.y),
                                   (node.x, node.y))
                if yaw is None or not math.isfinite(yaw):
                    raise TopologyError(
                        f'节点 {node_id} 与上一点过近，无法计算驶入朝向')
                through = (
                    (expanded or {}).get('execution_profile') == EXECUTION_PROFILE_NAV_LINE_STOP_V25
                    and ordered_node_ids is None and not final and node.kind == 'normal'
                    and node.docking is None and node.dock_distance is None
                    and node.dock_mode in (None, '', 'nav')
                    and straight_through(previous, node, nodes[node_ids[index + 1]]))
                points.append(Waypoint(
                    x=float(node.x), y=float(node.y), yaw=float(yaw),
                    node_id=node_id,
                    stop_role=(ROLE_PASS_THROUGH if through else ROLE_ORDINARY_STOP),
                    yaw_source=YAW_SOURCE_INCOMING,
                    spin_allowed=ordinary_config.node_spin_allowed(node_id)))
        else:
            points.append(Waypoint(
                x=float(node.x),
                y=float(node.y),
                yaw=(float(node.approach_yaw)
                     if final and node.approach_yaw is not None else None),
            ))
        if index > 0:
            total_length += _edge_length(nodes, edges[edge_ids[index - 1]])

    goal = nodes[goal_node]
    if goal.kind == 'dock':
        # A dock's real approach is the saved docking profile, not the legacy
        # dock_mode/dock_distance pair.  Those columns stay readable for history
        # but must never decide a new route.
        dock = 'nav'
        dock_distance = None
    else:
        dock = goal.dock_mode or 'aruco'
        dock_distance = goal.dock_distance
    if policy:
        # "Navigate and stop" only: the policy has no visual docking axis.
        # ``validate_route`` already refused an explicit ``dock_mode=aruco``;
        # the derived default above is a legacy fallback, not a dock request,
        # so the new policy freezes ``nav`` explicitly instead of inheriting
        # the "docking expected" meaning.
        dock = 'nav'
        if goal.kind != 'dock' and goal.dock_distance is not None:
            raise TopologyError(
                '目标点配置了精停距离，不能与普通节点停车策略混用')
    segment_capabilities = ()
    config_hash = None
    if policy == POLICY_INCOMING_HEADING_V2:
        # Preview-time capability proof: a too-short edge is refused here, not
        # discovered while the vehicle is already moving.  An
        # ``OrdinaryStopError`` is deliberately allowed to propagate so the HTTP
        # layer keeps its stable ``SEGMENT_TOO_SHORT`` code.
        from simple_follower_ros2.ordinary_arrival import (
            _check_segment_lengths)
        from simple_follower_ros2.path_guidance import GuidanceError
        try:
            segment_capabilities = tuple(
                _check_segment_lengths(points, ordinary_config))
        except GuidanceError as error:
            raise TopologyError(error.message) from error
        config_hash = ordinary_config.config_hash()
        if implementation_id is None:
            from simple_follower_ros2 import implementation_id as runtime_id
            implementation_id = runtime_id.implementation_id()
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
        dock_distance=dock_distance,
        route_hash='',
        pilot_version=pilot_version,
        arrival_policy=policy,
        arrival_config=(ordinary_config.to_snapshot() if policy else None),
        execution_profile=(expanded or {}).get('execution_profile'),
        guidance_policy=guidance_policy,
        contract_version=contract_version,
        implementation_id=(implementation_id
                           if policy == POLICY_INCOMING_HEADING_V2 else None),
        config_hash=config_hash,
        profile_label=(expanded or {}).get('label'),
        legacy_compat=bool((expanded or {}).get('legacy_compat')),
        segment_capabilities=segment_capabilities,
    )
    # One canonical payload for both the hash and the stored mission: compiling
    # and re-hashing must never disagree because one side rounded differently.
    compiled = replace(compiled,
                       route_hash=hash_route_payload(compiled.to_payload()))
    if require_clearance:
        if grid is None:
            raise TopologyError('启用几何校验时必须提供 occupancy grid')
        validate_route_geometry(
            grid, compiled, robot_radius=robot_radius,
            clearance_margin=clearance_margin)
    return compiled


def validate_route_geometry(grid, compiled, robot_radius=DEFAULT_ROBOT_RADIUS,
                            clearance_margin=DEFAULT_CLEARANCE_MARGIN,
                            spin_radius=None):
    radius = robot_radius + clearance_margin
    node_radius = max(radius, spin_radius) if spin_radius is not None else radius
    cells = max(0, math.ceil(node_radius / grid.resolution))
    span = (2 * cells + 1) * grid.resolution
    nodes = {
        point_index: point
        for point_index, point in enumerate(compiled.points)
    }
    for point_index, point in enumerate(compiled.points):
        if not grid.circle_clear(point.x, point.y, node_radius):
            raise TopologyError(
                f'节点 {compiled.node_ids[point_index]} 旋转净空不足'
                f'（检查 {2 * cells + 1}×{2 * cells + 1} 格 '
                f'≈ {span:.2f}×{span:.2f} m；'
                f'节点检查半径 {node_radius:.2f} m）')
    cells = max(0, math.ceil(radius / grid.resolution))
    span = (2 * cells + 1) * grid.resolution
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
    start = compiled.points[0]
    merged = False
    for point in compiled.points[1:]:
        if point.stop_role == ROLE_PASS_THROUGH:
            merged = True
            continue
        if merged and not grid.segment_clear((start.x, start.y), (point.x, point.y), radius):
            raise TopologyError(f'连续通过路段 {start.node_id}->{point.node_id} 净空不足')
        start = point
        merged = False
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
                'docking': (node.docking.to_dict()
                            if node.docking is not None else None),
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
                kind=str(item.get('kind', 'normal')),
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
                docking=dock_config_from_dict(item.get('docking')),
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
            kind='normal',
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
