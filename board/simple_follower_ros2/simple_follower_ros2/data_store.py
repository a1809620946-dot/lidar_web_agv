"""SQLite-backed site data: maps, graph revisions, missions, and events.

The store is the runtime authority.  YAML/PGM files are immutable per map
revision and are only imported/exported; the old stations.yaml is read-only
legacy input.  All write paths use temporary files plus os.replace.
"""

from contextlib import contextmanager
import json
import math
import os
from pathlib import Path
import re
import sqlite3
import tarfile
import tempfile
import threading
import time
import uuid

import yaml

from simple_follower_ros2.map_data import (
    MapError,
    load_map_yaml,
    load_occupancy,
    read_pgm,
)
from simple_follower_ros2.topology import (
    GraphSnapshot,
    TopologyError,
    graph_from_dict,
    legacy_graph_from_stations,
    validate_graph,
)


MAP_ID_PATTERN = re.compile(r'^[A-Za-z0-9][A-Za-z0-9_-]{0,63}$')
SCHEMA_VERSION = 2
MISSION_STATES = (
    'ACCEPTED', 'PREPARING', 'RUNNING', 'CANCELING', 'SUCCEEDED',
    'CANCELED', 'FAILED', 'BLOCKED',
)
TERMINAL_STATES = ('SUCCEEDED', 'CANCELED', 'FAILED')
MISSION_KINDS = ('NAV_ONLY', 'NAV_DOCK', 'DOCK_DEBUG', 'TRANSFER_CYCLE')
DEFAULT_MISSION_KIND = 'NAV_ONLY'
# Allowed forward transitions.  A repeated same-state write is an idempotent
# no-op (late callbacks arrive this way); anything else is a conflict, so a
# terminal mission can never be resurrected.
ALLOWED_MISSION_TRANSITIONS = {
    'ACCEPTED': ('PREPARING', 'RUNNING', 'CANCELING', 'FAILED', 'CANCELED'),
    'PREPARING': ('RUNNING', 'CANCELING', 'FAILED', 'CANCELED'),
    'RUNNING': ('CANCELING', 'SUCCEEDED', 'FAILED', 'CANCELED'),
    'CANCELING': ('CANCELED', 'FAILED'),
    'BLOCKED': ('CANCELING', 'FAILED', 'CANCELED'),
    'SUCCEEDED': (),
    'CANCELED': (),
    'FAILED': (),
}
MAX_EVENT_PAYLOAD = 32 * 1024
DEFAULT_DATA_ROOT = Path(
    os.environ.get('S100_DATA_DIR', '~/s100_data')).expanduser()


class StoreError(RuntimeError):
    pass


class NotFound(StoreError):
    pass


class Conflict(StoreError):
    pass


class ValidationError(StoreError):
    pass


def _slug(value, fallback='map'):
    slug = re.sub(r'[^A-Za-z0-9_-]+', '-', str(value)).strip('-_').lower()
    if not slug:
        slug = fallback
    return slug[:64]


def _json(value):
    return json.dumps(value, ensure_ascii=False, sort_keys=True)


def _loads(value, default=None):
    try:
        return json.loads(value)
    except (TypeError, ValueError):
        return default


class SiteStore:
    def __init__(self, root=None, clock=None, id_factory=None):
        self.root = Path(root or DEFAULT_DATA_ROOT).expanduser().resolve()
        self.root.mkdir(parents=True, exist_ok=True)
        self.maps_dir = self.root / 'maps'
        self.exports_dir = self.root / 'exports'
        self.backups_dir = self.root / 'backups'
        for directory in (self.maps_dir, self.exports_dir, self.backups_dir):
            directory.mkdir(parents=True, exist_ok=True)
        self._clock = clock or time.time
        self._id_factory = id_factory or (lambda: uuid.uuid4().hex)
        self._lock = threading.RLock()
        self._db = sqlite3.connect(
            str(self.root / 'state.db'), check_same_thread=False)
        self._db.row_factory = sqlite3.Row
        with self._lock:
            self._db.execute('PRAGMA journal_mode=WAL')
            self._db.execute('PRAGMA foreign_keys=ON')
            self._create_schema()
            self.schema_version = self._migrate()

    def close(self):
        with self._lock:
            self._db.close()

    def _create_schema(self):
        self._db.executescript('''
            CREATE TABLE IF NOT EXISTS maps (
                id TEXT NOT NULL,
                name TEXT NOT NULL,
                revision INTEGER NOT NULL,
                yaml_path TEXT NOT NULL,
                image_path TEXT NOT NULL,
                resolution REAL NOT NULL,
                origin_x REAL NOT NULL,
                origin_y REAL NOT NULL,
                origin_yaw REAL NOT NULL,
                thresholds TEXT NOT NULL,
                status TEXT NOT NULL,
                sha256 TEXT NOT NULL,
                created_at REAL NOT NULL,
                PRIMARY KEY (id, revision)
            );
            CREATE TABLE IF NOT EXISTS graphs (
                map_id TEXT NOT NULL,
                map_revision INTEGER NOT NULL,
                graph_revision INTEGER NOT NULL,
                created_at REAL NOT NULL,
                PRIMARY KEY (map_id, map_revision, graph_revision)
            );
            CREATE TABLE IF NOT EXISTS nodes (
                map_id TEXT NOT NULL,
                map_revision INTEGER NOT NULL,
                graph_revision INTEGER NOT NULL,
                id TEXT NOT NULL,
                kind TEXT NOT NULL,
                label TEXT NOT NULL,
                x REAL NOT NULL,
                y REAL NOT NULL,
                approach_yaw REAL,
                dock_mode TEXT,
                dock_distance REAL,
                enabled INTEGER NOT NULL,
                PRIMARY KEY (map_id, map_revision, graph_revision, id)
            );
            CREATE TABLE IF NOT EXISTS edges (
                map_id TEXT NOT NULL,
                map_revision INTEGER NOT NULL,
                graph_revision INTEGER NOT NULL,
                id TEXT NOT NULL,
                from_node TEXT NOT NULL,
                to_node TEXT NOT NULL,
                enabled INTEGER NOT NULL,
                PRIMARY KEY (map_id, map_revision, graph_revision, id)
            );
            CREATE TABLE IF NOT EXISTS missions (
                id TEXT PRIMARY KEY,
                map_id TEXT NOT NULL,
                map_revision INTEGER NOT NULL,
                graph_revision INTEGER NOT NULL,
                start_node TEXT NOT NULL,
                goal_node TEXT NOT NULL,
                node_ids TEXT NOT NULL,
                edge_ids TEXT NOT NULL,
                route_json TEXT NOT NULL,
                route_hash TEXT NOT NULL,
                state TEXT NOT NULL,
                actor TEXT NOT NULL,
                created_at REAL NOT NULL,
                updated_at REAL NOT NULL
            );
            CREATE TABLE IF NOT EXISTS events (
                id INTEGER PRIMARY KEY AUTOINCREMENT,
                ts REAL NOT NULL,
                level TEXT NOT NULL,
                kind TEXT NOT NULL,
                actor TEXT NOT NULL,
                operation_id TEXT,
                payload_json TEXT NOT NULL
            );
            CREATE TABLE IF NOT EXISTS settings (
                key TEXT PRIMARY KEY,
                value TEXT NOT NULL
            );
        ''')
        self._db.commit()

    # -- schema migrations ------------------------------------------------
    def _migrate(self):
        """Bring an existing ``state.db`` to :data:`SCHEMA_VERSION`.

        Every step is idempotent: it inspects the real schema before touching
        it, so a repeated run (or a fresh database that already has the base
        tables) is safe.  Live maps, graphs and parameters are never rewritten.
        """

        version = int(self._db.execute('PRAGMA user_version').fetchone()[0])
        if version < 1:
            version = 1
        if version < 2:
            self._migrate_v2()
            version = 2
        self._db.execute(f'PRAGMA user_version = {int(version)}')
        self._db.commit()
        return version

    def _migrate_v2(self):
        columns = {
            row['name']
            for row in self._db.execute('PRAGMA table_info(missions)')
        }
        additions = (
            ('kind', "TEXT NOT NULL DEFAULT ''"),
            ('phase', "TEXT NOT NULL DEFAULT ''"),
            ('reason_code', "TEXT NOT NULL DEFAULT ''"),
            ('reason_message', "TEXT NOT NULL DEFAULT ''"),
            ('request_id', 'TEXT'),
            ('operation_id', 'TEXT'),
            ('session_id', "TEXT NOT NULL DEFAULT ''"),
            ('generation', 'INTEGER NOT NULL DEFAULT 0'),
            ('config_hash', 'TEXT'),
            ('started_at', 'REAL'),
            ('finished_at', 'REAL'),
        )
        for name, spec in additions:
            if name not in columns:
                self._db.execute(
                    f'ALTER TABLE missions ADD COLUMN {name} {spec}')
        self._db.executescript('''
            CREATE TABLE IF NOT EXISTS activities (
                id INTEGER PRIMARY KEY AUTOINCREMENT,
                slot INTEGER NOT NULL DEFAULT 1,
                kind TEXT NOT NULL,
                ident TEXT NOT NULL,
                session TEXT NOT NULL DEFAULT '',
                generation INTEGER NOT NULL DEFAULT 0,
                claimed_at REAL NOT NULL,
                released_at REAL,
                release_reason TEXT NOT NULL DEFAULT ''
            );
            CREATE UNIQUE INDEX IF NOT EXISTS activities_one_open
                ON activities(slot) WHERE released_at IS NULL;
            CREATE UNIQUE INDEX IF NOT EXISTS missions_request_id
                ON missions(request_id) WHERE request_id IS NOT NULL;
            CREATE INDEX IF NOT EXISTS missions_state ON missions(state);
            CREATE INDEX IF NOT EXISTS events_ts ON events(ts);
        ''')
        self._db.commit()

    @contextmanager
    def _transaction(self):
        with self._lock:
            try:
                yield self._db
                self._db.commit()
            except Exception:
                self._db.rollback()
                raise

    def _row_to_map(self, row):
        data = dict(row)
        data['thresholds'] = _loads(data.get('thresholds'), {})
        return data

    def _write_atomic(self, path, data, mode='wb'):
        path = Path(path)
        path.parent.mkdir(parents=True, exist_ok=True)
        descriptor, temporary = tempfile.mkstemp(
            prefix=f'.{path.name}.', suffix='.tmp', dir=str(path.parent))
        try:
            with os.fdopen(descriptor, mode) as handle:
                handle.write(data)
                handle.flush()
                os.fsync(handle.fileno())
            os.replace(temporary, path)
        except Exception:
            try:
                os.unlink(temporary)
            except OSError:
                pass
            raise

    def _map_dir(self, map_id, revision):
        if not MAP_ID_PATTERN.fullmatch(str(map_id)):
            raise ValidationError('map_id 无效')
        return self.maps_dir / str(map_id) / str(int(revision))

    # Maps -----------------------------------------------------------------

    def import_map(self, yaml_path, name=None, actor='system',
                   map_id=None):
        yaml_path = Path(yaml_path).resolve()
        try:
            metadata = load_map_yaml(yaml_path)
            image_name = metadata.image_name
            image_path = (yaml_path.parent / image_name).resolve()
            if image_path.parent != yaml_path.parent:
                raise MapError('image 越出目录')
            image = read_pgm(image_path)
        except MapError as error:
            raise ValidationError(str(error)) from error
        if image.width <= 0 or image.height <= 0:
            raise ValidationError('PGM 尺寸无效')

        requested_id = map_id or _slug(name or yaml_path.stem)
        if not MAP_ID_PATTERN.fullmatch(requested_id):
            raise ValidationError('map_id 只能包含字母、数字、下划线和连字符')
        with self._lock:
            row = self._db.execute(
                'SELECT MAX(revision) AS revision FROM maps WHERE id = ?',
                (requested_id,)).fetchone()
            revision = int(row['revision'] or 0) + 1
        target_dir = self._map_dir(requested_id, revision)
        yaml_bytes = yaml.safe_dump({
            'image': 'map.pgm',
            'mode': metadata.mode,
            'resolution': metadata.resolution,
            'origin': [metadata.origin_x, metadata.origin_y,
                       metadata.origin_yaw],
            'negate': metadata.negate,
            'occupied_thresh': metadata.occupied_thresh,
            'free_thresh': metadata.free_thresh,
        }, sort_keys=False).encode('utf-8')
        pgm_bytes = image_path.read_bytes()
        digest = hashlib_sha256(yaml_bytes + pgm_bytes)
        self._write_atomic(target_dir / 'map.yaml', yaml_bytes)
        self._write_atomic(target_dir / 'map.pgm', pgm_bytes)
        thresholds = {
            'negate': metadata.negate,
            'occupied': metadata.occupied_thresh,
            'free': metadata.free_thresh,
            'mode': metadata.mode,
        }
        with self._transaction() as db:
            db.execute(
                'INSERT INTO maps (id, name, revision, yaml_path, image_path, '
                'resolution, origin_x, origin_y, origin_yaw, thresholds, '
                'status, sha256, created_at) VALUES (?,?,?,?,?,?,?,?,?,?,?,?,?)',
                (requested_id, name or requested_id, revision,
                 str(target_dir / 'map.yaml'), str(target_dir / 'map.pgm'),
                 metadata.resolution, metadata.origin_x, metadata.origin_y,
                 metadata.origin_yaw, _json(thresholds), 'candidate', digest,
                 float(self._clock())))
        self.add_event('info', 'map_imported', actor, None, {
            'map_id': requested_id,
            'revision': revision,
            'name': name or requested_id,
        })
        return self.get_map(requested_id, revision)

    def list_maps(self):
        with self._lock:
            rows = self._db.execute(
                'SELECT * FROM maps ORDER BY created_at DESC, id, revision DESC'
            ).fetchall()
        return [self._row_to_map(row) for row in rows]

    def get_map(self, map_id, revision=None):
        with self._lock:
            if revision is None:
                row = self._db.execute(
                    'SELECT * FROM maps WHERE id = ? '
                    'ORDER BY revision DESC LIMIT 1', (map_id,)).fetchone()
            else:
                row = self._db.execute(
                    'SELECT * FROM maps WHERE id = ? AND revision = ?',
                    (map_id, int(revision))).fetchone()
        if row is None:
            raise NotFound(f'地图不存在: {map_id}')
        return self._row_to_map(row)

    def activate_map(self, map_id, revision, actor='system'):
        record = self.get_map(map_id, revision)
        with self._transaction() as db:
            db.execute('UPDATE maps SET status = ? WHERE id != ?',
                       ('candidate', map_id))
            db.execute(
                'UPDATE maps SET status = ? WHERE id = ? AND revision = ?',
                ('active', map_id, int(revision)))
            db.execute(
                'UPDATE maps SET status = ? WHERE id = ? AND revision != ?',
                ('candidate', map_id, int(revision)))
            self._set_setting_locked(db, 'active_map_id', map_id)
            self._set_setting_locked(
                db, 'active_map_revision', int(revision))
        self._write_active_map_yaml(record)
        self.add_event('info', 'map_activated', actor, None, {
            'map_id': map_id,
            'revision': int(revision),
        })
        return self.get_map(map_id, revision)

    def _write_active_map_yaml(self, record):
        payload = yaml.safe_dump({
            'image': str(Path(record['image_path']).resolve()),
            'mode': record['thresholds'].get('mode', 'trinary'),
            'resolution': record['resolution'],
            'origin': [record['origin_x'], record['origin_y'],
                       record['origin_yaw']],
            'negate': record['thresholds'].get('negate', 0),
            'occupied_thresh': record['thresholds'].get('occupied', 0.65),
            'free_thresh': record['thresholds'].get('free', 0.25),
        }, sort_keys=False).encode('utf-8')
        self._write_atomic(self.exports_dir / 'active_map.yaml', payload)

    @property
    def active_map_yaml_path(self):
        return self.exports_dir / 'active_map.yaml'

    def active_map(self):
        map_id = self.get_setting('active_map_id')
        revision = self.get_setting('active_map_revision')
        if not map_id or revision is None:
            return None
        try:
            return self.get_map(map_id, int(revision))
        except NotFound:
            return None

    def read_grid(self, map_id, revision):
        row = self.get_map(map_id, revision)
        try:
            return load_occupancy(row['yaml_path'])
        except MapError as error:
            raise ValidationError(str(error)) from error

    # Graph ----------------------------------------------------------------

    def _graph_revision_setting(self, map_id, map_revision):
        return f'graph_revision:{map_id}:{int(map_revision)}'

    def get_graph(self, map_id, map_revision, graph_revision=None):
        if graph_revision is None:
            stored = self.get_setting(
                self._graph_revision_setting(map_id, map_revision))
            graph_revision = int(stored) if stored is not None else None
        with self._lock:
            if graph_revision is None:
                row = self._db.execute(
                    'SELECT MAX(graph_revision) AS revision FROM graphs '
                    'WHERE map_id = ? AND map_revision = ?',
                    (map_id, int(map_revision))).fetchone()
                graph_revision = (int(row['revision'])
                                  if row and row['revision'] is not None else 0)
            node_rows = self._db.execute(
                'SELECT * FROM nodes WHERE map_id = ? AND map_revision = ? '
                'AND graph_revision = ?',
                (map_id, int(map_revision), int(graph_revision))).fetchall()
            edge_rows = self._db.execute(
                'SELECT * FROM edges WHERE map_id = ? AND map_revision = ? '
                'AND graph_revision = ?',
                (map_id, int(map_revision), int(graph_revision))).fetchall()
        nodes = tuple({
            'id': row['id'],
            'kind': row['kind'],
            'label': row['label'],
            'x': row['x'],
            'y': row['y'],
            'approach_yaw': row['approach_yaw'],
            'dock_mode': row['dock_mode'],
            'dock_distance': row['dock_distance'],
            'enabled': bool(row['enabled']),
        } for row in node_rows)
        edges = tuple({
            'id': row['id'],
            'from_node': row['from_node'],
            'to_node': row['to_node'],
            'enabled': bool(row['enabled']),
        } for row in edge_rows)
        return graph_from_dict({
            'map_id': map_id,
            'map_revision': int(map_revision),
            'graph_revision': int(graph_revision),
            'nodes': list(nodes),
            'edges': list(edges),
        })

    def save_graph(self, graph, base_graph_revision, actor='system'):
        if not isinstance(base_graph_revision, int):
            raise ValidationError('base_graph_revision 必须是整数')
        try:
            validate_graph(graph)
        except TopologyError as error:
            raise ValidationError(str(error)) from error
        self.get_map(graph.map_id, graph.map_revision)
        current = self.get_graph(graph.map_id, graph.map_revision)
        if current.graph_revision != base_graph_revision:
            raise Conflict(
                f'图 revision 冲突，当前 {current.graph_revision}，'
                f'请求基于 {base_graph_revision}')
        new_revision = current.graph_revision + 1
        with self._transaction() as db:
            db.execute(
                'INSERT INTO graphs (map_id, map_revision, graph_revision, '
                'created_at) VALUES (?,?,?,?)',
                (graph.map_id, graph.map_revision, new_revision,
                 float(self._clock())))
            for node in graph.nodes:
                db.execute(
                    'INSERT INTO nodes (map_id, map_revision, graph_revision, '
                    'id, kind, label, x, y, approach_yaw, dock_mode, '
                    'dock_distance, enabled) VALUES (?,?,?,?,?,?,?,?,?,?,?,?)',
                    (graph.map_id, graph.map_revision, new_revision, node.id,
                     node.kind, node.label, node.x, node.y, node.approach_yaw,
                     node.dock_mode, node.dock_distance, int(node.enabled)))
            for edge in graph.edges:
                db.execute(
                    'INSERT INTO edges (map_id, map_revision, graph_revision, '
                    'id, from_node, to_node, enabled) VALUES (?,?,?,?,?,?,?)',
                    (graph.map_id, graph.map_revision, new_revision, edge.id,
                     edge.from_node, edge.to_node, int(edge.enabled)))
            self._set_setting_locked(
                db, self._graph_revision_setting(graph.map_id,
                                                 graph.map_revision),
                new_revision)
        saved = GraphSnapshot(
            map_id=graph.map_id,
            map_revision=graph.map_revision,
            graph_revision=new_revision,
            nodes=graph.nodes,
            edges=graph.edges,
        )
        self.add_event('info', 'graph_saved', actor, None, {
            'map_id': graph.map_id,
            'map_revision': graph.map_revision,
            'graph_revision': new_revision,
        })
        return saved

    # Missions -------------------------------------------------------------

    def create_mission(self, compiled, actor='system', operation_id=None,
                       kind=DEFAULT_MISSION_KIND, request_id=None,
                       session_id='', generation=0, config_hash=None):
        """Persist one mission and its first audit event in one transaction.

        ``request_id`` makes the call idempotent: the same id with the same
        payload returns the existing mission instead of creating a second one;
        the same id with a different payload is a conflict.  The unique partial
        index on ``request_id`` is the real guard under concurrency.
        """

        if kind not in MISSION_KINDS:
            raise ValidationError(f'未知任务类型: {kind}')
        active = self.active_map()
        if active is None:
            raise Conflict('没有活动地图')
        if (compiled.map_id != active['id']
                or compiled.map_revision != active['revision']):
            raise Conflict('任务地图与活动地图不一致')
        graph = self.get_graph(active['id'], active['revision'])
        if graph.graph_revision != compiled.graph_revision:
            raise Conflict('任务图 revision 已过期')
        if request_id:
            existing = self._mission_by_request(str(request_id))
            if existing is not None:
                if (existing['route_hash'] == compiled.route_hash
                        and existing['kind'] == kind
                        and existing['goal_node'] == compiled.goal_node):
                    return existing
                raise Conflict('request_id 已用于另一份任务请求')
        mission_id = f'mission-{self._id_factory()[:16]}'
        now = float(self._clock())
        payload = compiled.to_payload()
        try:
            with self._transaction() as db:
                db.execute(
                    'INSERT INTO missions (id, map_id, map_revision, '
                    'graph_revision, start_node, goal_node, node_ids, '
                    'edge_ids, route_json, route_hash, state, actor, '
                    'created_at, updated_at, kind, phase, request_id, '
                    'session_id, generation, config_hash, operation_id) '
                    'VALUES (?,?,?,?,?,?,?,?,?,?,?,?,?,?,?,?,?,?,?,?,?)',
                    (mission_id, compiled.map_id, compiled.map_revision,
                     compiled.graph_revision, compiled.start_node,
                     compiled.goal_node, _json(list(compiled.node_ids)),
                     _json(list(compiled.edge_ids)), _json(payload),
                     compiled.route_hash, 'ACCEPTED', actor, now, now,
                     kind, 'QUEUED',
                     (str(request_id) if request_id else None),
                     str(session_id or ''), int(generation or 0),
                     config_hash, operation_id))
                self._insert_event(
                    db, 'info', 'mission_created', actor, operation_id, {
                        'mission_id': mission_id,
                        'kind': kind,
                        'start_node': compiled.start_node,
                        'goal_node': compiled.goal_node,
                        'request_id': str(request_id or ''),
                    })
        except sqlite3.IntegrityError as error:
            if request_id:
                existing = self._mission_by_request(str(request_id))
                if existing is not None:
                    return existing
            raise Conflict(f'任务创建冲突: {error}') from error
        return self.get_mission(mission_id)

    def mission_by_request(self, request_id):
        """Return the mission created for ``request_id`` (idempotency lookup)."""

        if not request_id:
            return None
        return self._mission_by_request(str(request_id))

    def _mission_by_request(self, request_id):
        with self._lock:
            row = self._db.execute(
                'SELECT * FROM missions WHERE request_id = ?',
                (str(request_id),)).fetchone()
        return self.get_mission(row['id']) if row is not None else None

    def get_mission(self, mission_id):
        with self._lock:
            row = self._db.execute(
                'SELECT * FROM missions WHERE id = ?', (mission_id,)).fetchone()
        if row is None:
            raise NotFound(f'任务不存在: {mission_id}')
        data = dict(row)
        data['route'] = _loads(data.pop('route_json'), {})
        data['node_ids'] = _loads(data.get('node_ids'), [])
        data['edge_ids'] = _loads(data.get('edge_ids'), [])
        return data

    def list_missions(self, limit=50):
        with self._lock:
            rows = self._db.execute(
                'SELECT * FROM missions ORDER BY created_at DESC LIMIT ?',
                (max(1, min(int(limit), 200)),)).fetchall()
        return [self.get_mission(row['id']) for row in rows]

    def update_mission_state(self, mission_id, state, actor='system',
                             message=None, phase=None, reason_code=None,
                             expected=None, operation_id=None):
        """Transition one mission with a guarded, transactional write.

        ``expected`` implements compare-and-set (a late callback cannot
        overwrite a newer state).  The transition table makes terminal states
        final, and the audit event is written in the same transaction as the
        row, so a crash cannot leave a mission without its reason.
        """

        if state not in MISSION_STATES:
            raise ValidationError(f'未知任务状态: {state}')
        now = float(self._clock())
        with self._transaction() as db:
            row = db.execute(
                'SELECT * FROM missions WHERE id = ?', (mission_id,)).fetchone()
            if row is None:
                raise NotFound(f'任务不存在: {mission_id}')
            current = row['state']
            if expected is not None and current != expected:
                raise Conflict(
                    f'任务状态已变化（期望 {expected}，实际 {current}）')
            if current != state:
                allowed = ALLOWED_MISSION_TRANSITIONS.get(current, ())
                if state not in allowed:
                    raise Conflict(f'非法任务状态转移: {current} -> {state}')
            fields = {'state': state, 'updated_at': now}
            if phase is not None:
                fields['phase'] = str(phase)
            if message is not None:
                fields['reason_message'] = str(message)
            if reason_code is not None:
                fields['reason_code'] = str(reason_code)
            if state == 'RUNNING' and row['started_at'] is None:
                fields['started_at'] = now
            if state in TERMINAL_STATES:
                fields['finished_at'] = now
            assignments = ', '.join(f'{key} = ?' for key in fields)
            db.execute(
                f'UPDATE missions SET {assignments} WHERE id = ?',
                (*fields.values(), mission_id))
            self._insert_event(
                db, 'error' if state == 'FAILED' else 'info',
                'mission_state', actor, operation_id, {
                    'mission_id': mission_id,
                    'state': state,
                    'previous': current,
                    'phase': phase,
                    'reason_code': reason_code,
                    'message': message,
                })
        return self.get_mission(mission_id)

    # Activities -----------------------------------------------------------

    def claim_activity(self, kind, ident, session='', generation=0,
                       actor='system'):
        """Take the single activity slot, atomically.

        The unique partial index on the open row is the real guard: two
        concurrent requests cannot both believe they are the active task.
        """

        if not kind or not ident:
            raise ValidationError('活动必须带 kind 和 ident')
        now = float(self._clock())
        with self._transaction() as db:
            row = db.execute(
                'SELECT * FROM activities WHERE released_at IS NULL'
            ).fetchone()
            if row is not None:
                raise Conflict(
                    f'已有活动 {row["kind"]}:{row["ident"]} 占用')
            cursor = db.execute(
                'INSERT INTO activities (slot, kind, ident, session, '
                'generation, claimed_at) VALUES (1,?,?,?,?,?)',
                (str(kind), str(ident), str(session), int(generation), now))
            self._insert_event(
                db, 'info', 'activity_claimed', actor, None, {
                    'activity_id': cursor.lastrowid,
                    'kind': str(kind),
                    'ident': str(ident),
                })
            return {'id': cursor.lastrowid, 'kind': str(kind),
                    'ident': str(ident), 'session': str(session),
                    'generation': int(generation), 'claimed_at': now}

    def retarget_activity(self, ident, new_ident, actor='system'):
        """Rename the open activity once the real mission id exists."""

        with self._transaction() as db:
            row = db.execute(
                'SELECT * FROM activities WHERE released_at IS NULL'
            ).fetchone()
            if row is None or row['ident'] != str(ident):
                return False
            db.execute(
                'UPDATE activities SET ident = ? WHERE id = ?',
                (str(new_ident), row['id']))
            self._insert_event(
                db, 'info', 'activity_retargeted', actor, None, {
                    'from': str(ident), 'to': str(new_ident),
                    'kind': row['kind'],
                })
            return True

    def release_activity(self, ident=None, reason='done', actor='system'):
        now = float(self._clock())
        with self._transaction() as db:
            row = db.execute(
                'SELECT * FROM activities WHERE released_at IS NULL'
            ).fetchone()
            if row is None:
                return False
            if ident is not None and row['ident'] != str(ident):
                return False
            db.execute(
                'UPDATE activities SET released_at = ?, release_reason = ? '
                'WHERE id = ?', (now, str(reason), row['id']))
            self._insert_event(
                db, 'info', 'activity_released', actor, None, {
                    'kind': row['kind'],
                    'ident': row['ident'],
                    'reason': str(reason),
                })
            return True

    def active_activity(self):
        with self._lock:
            row = self._db.execute(
                'SELECT * FROM activities WHERE released_at IS NULL'
            ).fetchone()
        return dict(row) if row is not None else None

    def recover_interrupted_missions(self, actor='system'):
        """Fail missions a previous process left open; never replay them."""

        with self._lock:
            rows = self._db.execute(
                "SELECT id, state FROM missions WHERE state IN "
                "('ACCEPTED','PREPARING','RUNNING','CANCELING')"
            ).fetchall()
        recovered = []
        for row in rows:
            try:
                self.update_mission_state(
                    row['id'], 'FAILED', actor=actor,
                    message='服务重启，未完成任务（不自动续跑）',
                    reason_code='PROCESS_RESTARTED',
                    phase='ABORTED', expected=row['state'])
                recovered.append(row['id'])
            except (Conflict, NotFound):
                continue
        self.release_activity(reason='PROCESS_RESTARTED', actor=actor)
        return recovered

    # Events and settings --------------------------------------------------

    def add_event(self, level, kind, actor='system', operation_id=None,
                  payload=None):
        with self._transaction() as db:
            self._insert_event(db, level, kind, actor, operation_id, payload)

    def _insert_event(self, db, level, kind, actor, operation_id, payload):
        encoded = _json(payload or {})
        if len(encoded.encode('utf-8')) > MAX_EVENT_PAYLOAD:
            raise ValidationError('事件 payload 过大')
        db.execute(
            'INSERT INTO events (ts, level, kind, actor, operation_id, '
            'payload_json) VALUES (?,?,?,?,?,?)',
            (float(self._clock()), str(level), str(kind), str(actor),
             operation_id, encoded))

    def list_events(self, limit=100, since=None):
        limit = max(1, min(int(limit), 500))
        with self._lock:
            if since is None:
                rows = self._db.execute(
                    'SELECT * FROM events ORDER BY id DESC LIMIT ?',
                    (limit,)).fetchall()
            else:
                rows = self._db.execute(
                    'SELECT * FROM events WHERE ts >= ? '
                    'ORDER BY id DESC LIMIT ?', (float(since), limit)).fetchall()
        return [{
            'id': row['id'],
            'ts': row['ts'],
            'level': row['level'],
            'kind': row['kind'],
            'actor': row['actor'],
            'operation_id': row['operation_id'],
            'payload': _loads(row['payload_json'], {}),
        } for row in rows]

    def get_setting(self, key, default=None):
        with self._lock:
            row = self._db.execute(
                'SELECT value FROM settings WHERE key = ?', (key,)).fetchone()
        if row is None:
            return default
        return _loads(row['value'], row['value'])

    def set_setting(self, key, value):
        with self._transaction() as db:
            self._set_setting_locked(db, key, value)
        return value

    def _set_setting_locked(self, db, key, value):
        db.execute(
            'INSERT INTO settings (key, value) VALUES (?, ?) '
            'ON CONFLICT(key) DO UPDATE SET value = excluded.value',
            (key, _json(value)))

    # Legacy import, export, and backup ----------------------------------

    def import_legacy_stations(self, stations_path, actor='system'):
        active = self.active_map()
        if active is None:
            raise Conflict('导入旧站点前必须先激活地图')
        current = self.get_graph(active['id'], active['revision'])
        if current.graph_revision > 0:
            raise Conflict('当前地图已有图，拒绝重复导入旧站点')
        path = Path(stations_path)
        try:
            raw = yaml.safe_load(path.read_text(encoding='utf-8')) or {}
        except (OSError, yaml.YAMLError) as error:
            raise ValidationError(f'读取旧站点失败: {error}') from error
        stations = {}
        for item in raw.get('stations', []):
            name = str(item.get('name', '')).lower()
            if not name:
                continue
            if 'yaw' in item:
                yaw = float(item['yaw'])
            else:
                yaw = 2.0 * math.atan2(
                    float(item.get('oz', 0.0)), float(item.get('ow', 1.0)))
            stations[name] = {
                'x': float(item.get('x', 0.0)),
                'y': float(item.get('y', 0.0)),
                'yaw': yaw,
                'enabled': bool(item.get('enabled', True)),
                'dock': item.get('dock'),
                'dock_distance': item.get('dock_distance'),
            }
        if not stations:
            raise ValidationError('旧站点表为空')
        site = {
            'dock_mode': str(raw.get('dock_mode', 'aruco')).lower(),
            'dock_distance': float(raw.get('dock_distance', 0.25)),
        }
        try:
            graph = legacy_graph_from_stations(
                stations, site, active['id'], active['revision'])
        except TopologyError as error:
            raise ValidationError(str(error)) from error
        saved = self.save_graph(graph, 0, actor=actor)
        self.add_event('info', 'legacy_stations_imported', actor, None, {
            'map_id': active['id'],
            'stations': sorted(stations),
        })
        return saved

    def import_legacy_routes(self, routes_dir):
        routes = []
        for path in sorted(Path(routes_dir).glob('*.yaml')):
            try:
                data = yaml.safe_load(path.read_text(encoding='utf-8')) or {}
            except (OSError, yaml.YAMLError):
                continue
            if not isinstance(data, dict) or 'points' not in data:
                continue
            routes.append({'name': path.stem, 'data': data})
        return routes

    def export_snapshot(self):
        return {
            'exported_at': float(self._clock()),
            'maps': self.list_maps(),
            'missions': self.list_missions(200),
            'events': self.list_events(500),
            'settings': {
                'active_map': self.active_map(),
            },
        }

    def backup(self, actor='system'):
        timestamp = time.strftime('%Y%m%d-%H%M%S')
        target = self.backups_dir / f's100-data-{timestamp}.tar.gz'
        with tempfile.TemporaryDirectory(prefix='s100-backup-') as directory:
            snapshot_db = Path(directory) / 'state.db'
            destination = sqlite3.connect(str(snapshot_db))
            try:
                with self._lock:
                    self._db.backup(destination)
            finally:
                destination.close()
            with tarfile.open(target, 'w:gz') as archive:
                archive.add(snapshot_db, arcname='state.db')
                archive.add(self.maps_dir, arcname='maps')
                if self.exports_dir.exists():
                    archive.add(self.exports_dir, arcname='exports')
        self.add_event('info', 'backup_created', actor, None, {
            'path': str(target),
        })
        return str(target)


def hashlib_sha256(data):
    import hashlib
    return hashlib.sha256(data).hexdigest()
