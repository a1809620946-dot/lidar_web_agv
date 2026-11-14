#!/usr/bin/env python3
"""Plan 50 §7: turn mission evidence into the acceptance tables.

Two inputs are supported:

* a SQLite data root (``--data-root``): every mission is read through the same
  ``SiteStore`` the board uses, including the frozen route and events;
* one exported evidence JSON (``--evidence``): the file the task page downloads.

Outputs are the numbers the plan asks for, grouped by node/direction/load:
arrival success rate, ``e_lat``/``e_yaw`` mean and max magnitude, correction
frequency, and the last-segment angular-command distribution.  Failures are
counted in the success rate -- a report that only lists successes is rejected by
the plan, so the table always prints the denominator.

Usage::

    python scripts/export-mission-evidence.py --data-root ~/s100_data \
        --out-dir exports/plan50
    python scripts/export-mission-evidence.py --evidence mission-x.json --csv
"""

import argparse
import csv
import json
import math
from pathlib import Path
import sys


def _finite(value):
    return isinstance(value, (int, float)) and math.isfinite(float(value))


def _mean(values):
    values = [value for value in values if _finite(value)]
    if not values:
        return None
    return sum(values) / len(values)


def _max_abs(values):
    values = [abs(value) for value in values if _finite(value)]
    return max(values) if values else None


def _round(value, digits=5):
    if not _finite(value):
        return None
    return round(float(value), digits)


def _edge_for_point(point_index, edge_ids):
    """Incoming edge id for ``point_index`` (edge i-1 enters point i)."""

    if not isinstance(point_index, int) or point_index <= 0:
        return None
    index = point_index - 1
    if isinstance(edge_ids, list) and 0 <= index < len(edge_ids):
        return edge_ids[index]
    return None


def _incoming_bearing(points, point_index):
    """Frozen incoming direction in degrees, when the route points are known."""

    if not isinstance(point_index, int) or point_index <= 0:
        return None
    if not isinstance(points, list) or point_index >= len(points):
        return None
    try:
        previous = points[point_index - 1]
        current = points[point_index]
        dx = float(current['x']) - float(previous['x'])
        dy = float(current['y']) - float(previous['y'])
    except (KeyError, TypeError, ValueError):
        return None
    if abs(dx) < 1e-12 and abs(dy) < 1e-12:
        return None
    return round(math.degrees(math.atan2(dy, dx)), 4)


def node_rows(evidence):
    """One row per confirmed (or failed) node stop of one mission.

    Plan 54 G4: a row carries the incoming edge/direction and the recorded load
    so the aggregate can group by *how* a node was entered, not just by node
    id.  A missing field is reported as ``None``/``'unknown'`` with an explicit
    ``*_recorded`` flag; it is never silently invented.
    """

    mission = evidence.get('mission') or {}
    summary = evidence.get('summary') or {}
    route = evidence.get('route') or {}
    edge_ids = route.get('edge_ids') or []
    points = route.get('points') or []
    profile = (evidence.get('identity') or {}).get('execution_profile')
    load = evidence.get('load')
    if load is None:
        load = mission.get('load')
    rows = []
    stops = summary.get('node_stops') or []
    for stop in stops:
        point_index = stop.get('point_index')
        incoming_edge_id = (stop.get('incoming_edge_id')
                            or _edge_for_point(point_index, edge_ids))
        rows.append({
            'mission_id': mission.get('id'),
            'state': mission.get('state'),
            'reason_code': mission.get('reason_code'),
            'execution_profile': profile,
            'kind': mission.get('kind'),
            'node_id': stop.get('node_id'),
            'point_index': point_index,
            'incoming_edge_id': incoming_edge_id,
            'incoming_bearing_deg': _incoming_bearing(points, point_index),
            'load': load,
            'load_recorded': load is not None,
            'target_yaw_deg': _round(
                None if stop.get('target_yaw_rad') is None
                else math.degrees(stop['target_yaw_rad']), 4),
            'e_long_m': _round(stop.get('e_long_m')),
            'e_lat_m': _round(stop.get('e_lat_m')),
            'e_yaw_deg': _round(stop.get('e_yaw_deg'), 4),
            'correction_entries': stop.get('correction_entries'),
            'correction_seconds': stop.get('correction_seconds'),
            'confirmed': stop.get('confirmed'),
            'revoked': stop.get('revoked'),
            'guidance_policy': route.get('guidance_policy'),
            'contract_version': route.get('contract_version'),
            'implementation_id': route.get('implementation_id'),
            'config_hash': route.get('config_hash'),
        })
    if not stops:
        rows.append({
            'mission_id': mission.get('id'),
            'state': mission.get('state'),
            'reason_code': mission.get('reason_code'),
            'execution_profile': profile,
            'kind': mission.get('kind'),
            'node_id': None,
            'point_index': None,
            'incoming_edge_id': None,
            'incoming_bearing_deg': None,
            'load': load,
            'load_recorded': load is not None,
            'target_yaw_deg': None,
            'e_long_m': None,
            'e_lat_m': None,
            'e_yaw_deg': None,
            'correction_entries': None,
            'correction_seconds': None,
            'confirmed': False,
            'revoked': None,
            'guidance_policy': route.get('guidance_policy'),
            'contract_version': route.get('contract_version'),
            'implementation_id': route.get('implementation_id'),
            'config_hash': route.get('config_hash'),
        })
    return rows


def mission_rows(evidence):
    mission = evidence.get('mission') or {}
    summary = evidence.get('summary') or {}
    return {
        'mission_id': mission.get('id'),
        'state': mission.get('state'),
        'kind': mission.get('kind'),
        'reason_code': mission.get('reason_code'),
        'trigger_code': mission.get('trigger_code'),
        'failure_phase': mission.get('failure_phase'),
        'stop_confirmed': mission.get('stop_confirmed'),
        'node_count': summary.get('node_count'),
        'nodes_confirmed': summary.get('nodes_confirmed'),
        'max_correction_entries': summary.get('max_correction_entries'),
        'execution_profile': (evidence.get('identity') or {}
                              ).get('execution_profile'),
        'guidance_policy': (evidence.get('identity') or {}
                            ).get('guidance_policy'),
        'contract_version': (evidence.get('identity') or {}
                             ).get('contract_version'),
        'implementation_id': (evidence.get('identity') or {}
                              ).get('implementation_id'),
        'config_hash': (evidence.get('identity') or {}).get('config_hash'),
    }


def _direction_key(row):
    """Group key for the way a node was entered.

    The edge id is authoritative.  When an old evidence file has no edge list,
    the frozen incoming bearing is the honest fallback; otherwise the direction
    is explicitly ``unknown`` instead of pretending all entries are identical.
    """

    edge = row.get('incoming_edge_id')
    if edge:
        return ('edge', edge), 'edge'
    bearing = row.get('incoming_bearing_deg')
    if bearing is not None:
        return ('bearing', round(float(bearing), 1)), 'bearing'
    return ('unknown', None), 'unknown'


def aggregate(rows):
    """Success rate and *signed* error statistics per node/direction/load.

    Plan 54 G4: the previous code took ``abs`` before averaging and called the
    result ``e_yaw_mean_deg``, so ten +2 deg stops and ten -2 deg stops produced
    the same table.  Signed and absolute statistics are now separate fields, and
    the direction/load are part of the grouping.  Failed and revoked attempts
    stay in the denominator.
    """

    groups = {}
    for row in rows:
        direction, direction_source = _direction_key(row)
        load = row.get('load')
        load_key = load if load is not None else 'unknown'
        key = (row.get('node_id'), direction, load_key,
               row.get('execution_profile'))
        bucket = groups.setdefault(key, {
            'node_id': row.get('node_id'),
            'incoming_edge_id': row.get('incoming_edge_id'),
            'incoming_bearing_deg': row.get('incoming_bearing_deg'),
            'direction_source': direction_source,
            'load': load_key,
            'load_recorded': bool(row.get('load_recorded')),
            'execution_profile': row.get('execution_profile'),
            'attempts': 0, 'confirmed': 0, 'revoked': 0,
            'e_lat': [], 'e_yaw': [],
            'corrections': 0, 'correction_missions': 0,
        })
        bucket['attempts'] += 1
        if row.get('confirmed'):
            bucket['confirmed'] += 1
        if row.get('revoked'):
            bucket['revoked'] += 1
        if _finite(row.get('e_lat_m')):
            bucket['e_lat'].append(float(row['e_lat_m']))
        if _finite(row.get('e_yaw_deg')):
            bucket['e_yaw'].append(float(row['e_yaw_deg']))
        entries = row.get('correction_entries')
        if isinstance(entries, int) and entries > 0:
            bucket['correction_missions'] += 1
            bucket['corrections'] += entries
    table = []
    for key in sorted(groups, key=lambda item: (
            str(item[0]), str(item[1]), str(item[2]), str(item[3]))):
        bucket = groups[key]
        yaw = bucket['e_yaw']
        lat = bucket['e_lat']
        table.append({
            'node_id': bucket['node_id'],
            'incoming_edge_id': bucket['incoming_edge_id'],
            'incoming_bearing_deg': bucket['incoming_bearing_deg'],
            'direction_source': bucket['direction_source'],
            'load': bucket['load'],
            'load_recorded': bucket['load_recorded'],
            'execution_profile': bucket['execution_profile'],
            'attempts': bucket['attempts'],
            'confirmed': bucket['confirmed'],
            'failed': bucket['attempts'] - bucket['confirmed'],
            'revoked': bucket['revoked'],
            'success_rate': round(bucket['confirmed']
                                  / bucket['attempts'], 4)
            if bucket['attempts'] else None,
            'e_lat_signed_mean_m': _round(_mean(lat)),
            'e_lat_mean_abs_m': _round(_mean([abs(value) for value in lat])),
            'e_lat_max_abs_m': _round(_max_abs(lat)),
            'e_yaw_signed_mean_deg': _round(_mean(yaw), 4),
            'e_yaw_mean_abs_deg': _round(
                _mean([abs(value) for value in yaw]), 4),
            'e_yaw_max_abs_deg': _round(_max_abs(yaw), 4),
            'e_yaw_positive_count': sum(1 for value in yaw if value > 0.0),
            'e_yaw_negative_count': sum(1 for value in yaw if value < 0.0),
            'e_yaw_zero_count': sum(1 for value in yaw if value == 0.0),
            'e_yaw_samples': len(yaw),
            'missions_with_correction': bucket['correction_missions'],
            'correction_entries_total': bucket['corrections'],
        })
    return table


def load_from_data_root(root):
    board = Path(__file__).resolve().parents[1] / 'board' / 'simple_follower_ros2'
    sys.path.insert(0, str(board))
    from simple_follower_ros2.data_store import SiteStore

    store = SiteStore(root)
    try:
        identities = []
        for mission in store.list_missions(500):
            identities.append(store.mission_evidence(mission['id']))
        return identities
    finally:
        store.close()


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--data-root', default=None)
    parser.add_argument('--evidence', action='append', default=[])
    parser.add_argument('--out-dir', default=None)
    parser.add_argument('--csv', action='store_true')
    args = parser.parse_args(argv)
    evidences = []
    if args.data_root:
        evidences.extend(load_from_data_root(args.data_root))
    for path in args.evidence:
        evidences.append(json.loads(Path(path).read_text(encoding='utf-8')))
    if not evidences:
        parser.error('需要 --data-root 或至少一个 --evidence')
    nodes = []
    missions = []
    for evidence in evidences:
        nodes.extend(node_rows(evidence))
        missions.append(mission_rows(evidence))
    table = aggregate(nodes)
    payload = {
        'schema': 's100.acceptance-table/1',
        'missions': missions,
        'node_rows': nodes,
        'aggregate': table,
        'note': ('失败计入 attempts；表中不筛选成功样本。'
                 '固定观测偏置可能让估计通过而真值不通过，需另附物理基准。'),
    }
    out_dir = Path(args.out_dir) if args.out_dir else None
    if out_dir:
        out_dir.mkdir(parents=True, exist_ok=True)
        (out_dir / 'acceptance.json').write_text(
            json.dumps(payload, indent=2, ensure_ascii=False) + '\n',
            encoding='utf-8')
        for name, rows in (('missions.csv', missions),
                           ('node_stops.csv', nodes),
                           ('aggregate.csv', table)):
            with open(out_dir / name, 'w', encoding='utf-8', newline='') as fh:
                writer = csv.DictWriter(fh, fieldnames=list(rows[0]) if rows
                                        else ['empty'])
                writer.writeheader()
                writer.writerows(rows)
        print(json.dumps({'ok': True, 'out_dir': str(out_dir),
                          'missions': len(missions),
                          'node_rows': len(nodes)},
                         ensure_ascii=False))
    elif args.csv:
        writer = csv.DictWriter(sys.stdout, fieldnames=(
            list(table[0]) if table else ['empty']))
        writer.writeheader()
        writer.writerows(table)
    else:
        print(json.dumps(payload, indent=2, ensure_ascii=False))
    return 0


if __name__ == '__main__':
    sys.exit(main())
