"""Plan the approach to a directed topology from a localized map position."""
import heapq
import math
from dataclasses import replace

from simple_follower_ros2.topology import TopologyError, dijkstra, validate_graph

ENTRY_TOLERANCE = 0.03
ENTRY_WAYPOINT_TOLERANCE = 0.025
ENTRY_STOP_TOLERANCE = 0.05


def _edge_distance(origin, a, b):
    dx, dy = b.x - a.x, b.y - a.y
    fraction = ((origin[0] - a.x)*dx + (origin[1] - a.y)*dy) / (dx*dx + dy*dy)
    if not 0 <= fraction <= 1:
        return math.inf
    return math.hypot(origin[0] - a.x - fraction*dx, origin[1] - a.y - fraction*dy)


def _free_path(grid, start, goal, radius, clearance):
    if not grid.circle_clear(*goal, radius):
        return None
    if grid.segment_clear(start, goal, radius):
        return [start, goal]

    def cell(point):
        return (math.floor((point[0] - grid.origin_x) / grid.resolution),
                math.floor((point[1] - grid.origin_y) / grid.resolution))

    def center(key):
        return (grid.origin_x + (key[0] + .5)*grid.resolution,
                grid.origin_y + (key[1] + .5)*grid.resolution)

    def clear(key):
        if key not in clearance:
            clearance[key] = grid.circle_clear(*center(key), radius)
        return clearance[key]

    first, last = cell(start), cell(goal)
    queue = [(math.dist(first, last), 0., first)]
    previous = {first: None}
    cost = {first: 0.}
    while queue:
        _, distance, current = heapq.heappop(queue)
        if distance != cost[current]:
            continue
        if current == last:
            path = []
            while current is not None:
                path.append(center(current))
                current = previous[current]
            # Keep only corners that cannot be joined with a clearance-checked line.
            vertices = [start, *reversed(path), goal]
            simplified = [start]
            for i in range(1, len(vertices)-1):
                if not grid.segment_clear(simplified[-1], vertices[i+1], radius):
                    simplified.append(vertices[i])
            simplified.append(goal)
            if all(grid.segment_clear(a, b, radius) for a, b in zip(simplified, simplified[1:])):
                return simplified
            return None
        x, y = current
        for dx, dy in ((1,0),(-1,0),(0,1),(0,-1),(1,1),(1,-1),(-1,1),(-1,-1)):
            other = (x+dx, y+dy)
            if not clear(other) or (dx and dy and (not clear((x+dx,y)) or not clear((x,y+dy)))):
                continue
            new_cost = distance + math.hypot(dx, dy)
            if new_cost < cost.get(other, math.inf):
                cost[other] = new_cost
                previous[other] = current
                heapq.heappush(queue, (new_cost + math.dist(other,last), new_cost, other))
    return None


def entry_paths(graph, grid, origin, target, radius):
    """Yield admissible entries in increasing distance to the vehicle."""
    nodes = {k: n for k, n in validate_graph(graph).items() if n.enabled}
    if target not in nodes:
        raise TopologyError('目标节点不存在或未启用')
    if not grid.circle_clear(*origin, radius):
        raise TopologyError('车体当前位置的地图净空不足')
    edges = [e for e in graph.edges if e.enabled and e.from_node in nodes and e.to_node in nodes]
    # Working backwards gives exactly the anchors with a directed route to the goal.
    incoming = {}
    traversable = []
    geometry = {}
    for e in edges:
        link = tuple(sorted((e.from_node, e.to_node)))
        if link not in geometry:
            a, b = (nodes[k] for k in link)
            geometry[link] = grid.segment_clear((a.x, a.y), (b.x, b.y), radius)
        if geometry[link]:
            traversable.append(e)
            incoming.setdefault(e.to_node, []).append(e.from_node)
    route_graph = replace(graph, edges=tuple(traversable))
    reachable = {target}
    pending = [target]
    while pending:
        for predecessor in incoming.get(pending.pop(), ()):
            if predecessor not in reachable:
                reachable.add(predecessor)
                pending.append(predecessor)
    def distance(key):
        return math.hypot(nodes[key].x-origin[0], nodes[key].y-origin[1])

    nearest = min(nodes, key=lambda k: (distance(k), k))
    offsets = [(e, _edge_distance(origin, nodes[e.from_node], nodes[e.to_node])) for e in edges]
    nearest_edge = min((offset for _, offset in offsets), default=math.inf)
    edge_tolerance = max(ENTRY_TOLERANCE, min(grid.resolution, 0.05))
    if distance(nearest) <= ENTRY_TOLERANCE:
        mode, candidates = 'node', {nearest}
    elif nearest_edge <= edge_tolerance:
        mode = 'edge'
        candidates = {e.to_node for e, offset in offsets if abs(offset - nearest_edge) < 1e-8}
    else:
        mode, candidates = 'off_graph', reachable
    clearance = {}
    for key in sorted(candidates & reachable, key=lambda k: (distance(k), k)):
        goal = (nodes[key].x, nodes[key].y)
        if mode == 'off_graph':
            path = _free_path(grid, origin, goal, radius, clearance)
        else:
            path = [origin, goal] if grid.segment_clear(origin, goal, radius) else None
        if path:
            onward = [target] if key == target else list(dijkstra(route_graph, key, target)[0])
            yield key, {'mode': mode, 'points': [list(point) for point in path]}, onward
