"""Application service for maps, graphs, missions, modes, and initial pose.

This module has no aiohttp dependency.  It coordinates the SQLite store, pure
topology compiler, mode state machine, command bus, and systemd profile
gateway.  HTTP handlers are thin adapters over these methods.
"""

import io
import math
from pathlib import Path
import uuid
import zipfile

import yaml

from simple_follower_ros2.data_store import Conflict
from simple_follower_ros2.map_data import MAP_ID_PATTERN, read_pgm
from simple_follower_ros2.motion_supervisor import (
    LEGACY_STATE_MAP,
    evaluate_readiness,
)
from simple_follower_ros2.topology import (
    DEFAULT_CLEARANCE_MARGIN,
    DEFAULT_ROBOT_RADIUS,
    TopologyError,
    compile_route,
    graph_from_dict,
    validate_route_geometry,
)
from simple_follower_ros2.web_backend.commands import CommandError
from simple_follower_ros2.web_backend.control import (
    PROFILE_UNITS,
    ControlError,
    profile_ready,
)
from simple_follower_ros2.web_backend.map_image import pgm_to_png
from simple_follower_ros2.web_backend.modules import ModuleControlError


PROFILE_TO_MODE = {
    'mapping': 'MAPPING',
    'localization': 'LOCALIZATION',
    'topology': 'TOPOLOGY',
    'legacy_nav': 'LEGACY_NAV',
}

MISSION_KINDS = ('NAV_ONLY', 'NAV_DOCK', 'DOCK_DEBUG')
READINESS_SCHEMA_VERSION = 2
# Blockers that mean "do not even create the task"; the rest are short-lived
# health waits the controller handles in PREPARING.
HARD_MISSION_BLOCKERS = (
    'ESTOP', 'IMU_NOT_CALIBRATED', 'CALIBRATION_ACTIVE', 'TASK_BUSY',
    'CONTROL_SOURCE_CONFLICT', 'POSE_UNCONFIRMED', 'MAP_REVISION_STALE',
    'CONFIG_INVALID', 'DOCKING_NOT_AVAILABLE', 'DOCK_EXIT_REQUIRED',
    'PROCESS_RESTARTED',
)


def _motion_state_name(status):
    state = (status or {}).get('state') or 'IDLE'
    mapped = LEGACY_STATE_MAP.get(state)
    return mapped.value if mapped is not None else state


class ApiError(RuntimeError):
    def __init__(self, message, status=400, code='bad_request'):
        super().__init__(message)
        self.status = status
        self.code = code


class SiteService:
    def __init__(self, store, gateway, mode_manager, arbiter, pose_gate,
                 command_bus, shared_status, stations_provider=None,
                 clock=None):
        self.store = store
        self.gateway = gateway
        self.modes = mode_manager
        self.arbiter = arbiter
        self.pose_gate = pose_gate
        self.command_bus = command_bus
        self.shared_status = shared_status
        self.stations_provider = stations_provider or (lambda: {})
        self._clock = clock
        # A fresh process owns a fresh task session: interrupted missions are
        # closed with their real reason instead of being replayed.
        self.session_id = uuid.uuid4().hex[:16]
        self._generation = 0
        try:
            recovered = store.recover_interrupted_missions(actor='system')
        except Exception:  # pragma: no cover - stores without the method
            recovered = []
        self.recovered_missions = tuple(recovered)
        # The gate is memory-only: re-arm it on start so a restarted station_web
        # cannot treat the active map as localized without a fresh /initialpose.
        try:
            active = store.active_map()
        except Exception:
            active = None
        if active is not None:
            self.pose_gate.require(active['id'], active['revision'])
            self.shared_status.update({
                'active_map_id': active['id'],
                'active_map_revision': active['revision'],
            })
        self._restore_mode_from_units()

    def _restore_mode_from_units(self):
        """Recover the mode a restarted station_web lost from memory.

        The mode lives in this process; systemd keeps running the profile unit.
        Without this, a restart leaves the UI on IDLE while s100-slam or
        s100-localization is still active, so the next start request plans from
        the wrong state and the readiness/ownership checks lie.
        """
        if self.modes.mode != 'IDLE':
            return
        probe = getattr(self.gateway, 'service_properties', None)
        if probe is None:
            return
        for profile in ('mapping', 'localization', 'legacy_nav'):
            units = PROFILE_UNITS.get(profile, ())
            states = []
            for unit in units:
                try:
                    states.append(probe(unit).get('ActiveState'))
                except Exception:
                    states = []
                    break
            if states and all(
                    state in ('active', 'activating') for state in states):
                mode = PROFILE_TO_MODE[profile]
                self.modes.commit(mode, profile)
                self.shared_status.update(
                    {'mode': mode, 'profile': profile})
                try:
                    self.store.add_event(
                        'info', 'mode_restored', 'system', None,
                        {'profile': profile})
                except Exception:
                    pass
                return

    def _status(self):
        return self.shared_status.get()

    def _active(self):
        active = self.store.active_map()
        if active is None:
            raise ApiError('没有活动地图', 409, 'no_active_map')
        return active

    def _active_graph(self):
        active = self._active()
        return active, self.store.get_graph(active['id'], active['revision'])

    def _require_mode(self, modes):
        mode = self._status().get('mode')
        if mode not in modes:
            raise ApiError(
                f'当前模式 {mode} 不允许此操作，需要 {"/".join(modes)}',
                409, 'mode_denied')

    def _require_pose(self):
        status = self._status()
        if status.get('pose_required') and not status.get('pose_confirmed'):
            raise ApiError(
                '需要新的初始定位并等待新的 AMCL 位姿'
                '（切图或重启 localization 后必须重新定位）',
                409, 'pose_required')

    def _require_single_cmd_vel(self):
        publishers = self._status().get('cmd_vel_publishers', 0)
        if publishers > 1:
            raise ApiError(
                f'检测到 {publishers} 个 /cmd_vel publisher，'
                '拓扑任务要求只有 StationController', 409,
                'duplicate_cmd_vel')

    def _sync_map_status(self, active):
        self.shared_status.update({
            'active_map_id': active['id'],
            'active_map_revision': active['revision'],
        })

    def _rearm_pose_gate(self, reason):
        """A restarted localization loses AMCL's pose; the gate must follow.

        Without this, ``pose_confirmed`` stays true from the previous AMCL
        process, the UI offers "创建并启动", and the controller fails later with
        a raw tf2 extrapolation error because there is no map pose any more.
        """
        try:
            active = self.store.active_map()
        except Exception:
            active = None
        if active is None:
            return
        self.pose_gate.require(active['id'], active['revision'])
        self.shared_status.update({
            **self.pose_gate.snapshot(),
            'active_map_id': active['id'],
            'active_map_revision': active['revision'],
        })
        try:
            self.store.add_event(
                'warn', 'pose_gate_rearmed', 'system', None,
                {'reason': reason,
                 'map_id': active['id'], 'map_revision': active['revision']})
        except Exception:
            pass

    # Maps -----------------------------------------------------------------

    def list_maps(self):
        active = self.store.active_map()
        maps = self.store.list_maps()
        for item in maps:
            item['active'] = bool(
                active and item['id'] == active['id']
                and item['revision'] == active['revision'])
        return maps

    def import_map(self, yaml_path, name=None, actor='system'):
        try:
            record = self.store.import_map(
                yaml_path, name=name, actor=actor)
        except Exception as error:
            raise ApiError(str(error), 400, 'map_invalid') from error
        return record

    def map_record(self, map_id, revision=None):
        try:
            return self.store.get_map(map_id, revision)
        except Exception as error:
            raise ApiError(str(error), 404, 'map_not_found') from error

    def map_preview_png(self, map_id, revision=None):
        """Render a stored map as PNG so the browser needs no PGM parser."""
        record = self.map_record(map_id, revision)
        image = read_pgm(record['image_path'])
        return pgm_to_png(image)

    def map_archive(self, map_id, revision=None):
        """Return a zip holding map.yaml + map.pgm, ready to keep locally."""
        record = self.map_record(map_id, revision)
        thresholds = record.get('thresholds') or {}
        descriptor = {
            'image': 'map.pgm',
            'mode': thresholds.get('mode', 'trinary'),
            'resolution': record['resolution'],
            'origin': [record['origin_x'], record['origin_y'],
                       record['origin_yaw']],
            'negate': thresholds.get('negate', 0),
            'occupied_thresh': thresholds.get('occupied', 0.65),
            'free_thresh': thresholds.get('free', 0.25),
        }
        buffer = io.BytesIO()
        with zipfile.ZipFile(buffer, 'w', zipfile.ZIP_DEFLATED) as archive:
            archive.writestr(
                'map.yaml', yaml.safe_dump(descriptor, sort_keys=False))
            archive.writestr(
                'map.pgm', Path(record['image_path']).read_bytes())
        return buffer.getvalue()

    def activate_map(self, map_id, revision, actor='system'):
        status = self._status()
        if status.get('state') in ('COARSE', 'FINE', 'CANCELING'):
            raise ApiError('车辆有活动任务，不能切换地图', 409, 'robot_busy')
        if self.arbiter.snapshot().get('owner'):
            raise ApiError('运动控制被占用，不能切换地图', 409, 'control_busy')
        mode = status.get('mode')
        if mode not in ('IDLE', 'LOCALIZATION'):
            # TOPOLOGY shares the localization unit but also owns the pilot;
            # restarting it behind the operator's back would silently drop the
            # mode.  Make the operator stop the profile explicitly instead.
            raise ApiError(
                '切图前先停止当前 profile（MAPPING/TOPOLOGY/LEGACY_NAV）'
                '，回到 IDLE 或 LOCALIZATION 再激活',
                409, 'profile_running')
        try:
            active = self.store.activate_map(map_id, revision, actor=actor)
        except Exception as error:
            raise ApiError(str(error), 400, 'map_activate_failed') from error
        self._sync_map_status(active)
        self.pose_gate.require(active['id'], active['revision'])
        self.shared_status.update({
            **self.pose_gate.snapshot(),
            'active_map_id': active['id'],
            'active_map_revision': active['revision'],
        })
        # map_server reads the map once at start, so an activation while
        # localization is already running must reload the unit, otherwise the
        # running map keeps answering /map and /initialpose is judged against
        # the old image.
        if mode == 'LOCALIZATION':
            try:
                self.stop_profile(actor)
                self.start_profile('localization', actor)
            except (ApiError, ControlError) as error:
                self.store.add_event(
                    'warn', 'localization_reload_failed', actor, None,
                    {'message': str(error)})
                raise ApiError(
                    f'地图已激活，但 localization 重载失败：{error}。'
                    '请手动停止并重新启动 localization',
                    500, 'localization_reload_failed') from error
        elif (status.get('mode') == 'IDLE'
                and status.get('base_available')
                and status.get('lidar_available')):
            try:
                self.start_profile('localization', actor)
            except ApiError as error:
                self.store.add_event(
                    'warn', 'localization_autostart_failed', actor, None,
                    {'message': str(error)})
        return active

    # Graph ----------------------------------------------------------------

    def get_graph(self):
        active, graph = self._active_graph()
        return {
            'map': active,
            'graph': graph,
        }

    def save_graph(self, payload, base_graph_revision, actor='system'):
        try:
            graph = graph_from_dict(payload)
        except TopologyError as error:
            raise ApiError(str(error), 400, 'graph_invalid') from error
        active = self._active()
        if (graph.map_id != active['id']
                or graph.map_revision != active['revision']):
            raise ApiError('图与活动地图不一致', 409, 'map_mismatch')
        try:
            saved = self.store.save_graph(
                graph, base_graph_revision, actor=actor)
        except Exception as error:
            raise ApiError(str(error), 409, 'graph_conflict') from error
        return saved

    # Readiness ------------------------------------------------------------

    def _readiness_snapshot(self, kind):
        """Collect the boolean facts the pure readiness rules consume."""

        status = self._status()
        try:
            activity = self.store.active_activity()
        except Exception:
            activity = None
        try:
            active_map = self.store.active_map()
        except Exception:
            active_map = None
        pose_required = bool(status.get('pose_required'))
        return {
            'estop': bool(status.get('estop_active')),
            'calibration_active': bool(
                activity is not None and activity.get('kind') == 'calibration'),
            'task_busy': activity is not None,
            'control_conflict': int(
                status.get('cmd_vel_publishers') or 0) > 1,
            'stopping': status.get('state') == 'CANCELING',
            'restart_recovery': False,
            'imu_ready': bool(
                status.get('imu_bias_ready')
                and status.get('imu_bias_fresh')),
            'imu_heartbeat_fresh': bool(status.get('imu_bias_fresh')),
            'imu_data_fresh': bool(status.get('imu_data_fresh')),
            # The freeze handshake belongs to PREPARING and is enforced by the
            # control thread (it can only be verified after the policy for this
            # task has been published), so it must not block task *creation*.
            'freeze_ack': True,
            'pose_confirmed': (
                (not pose_required) or bool(status.get('pose_confirmed'))),
            'tf_fresh': bool(status.get('amcl_available')),
            'map_current': active_map is not None,
            'scan_fresh': bool(status.get('lidar_available')),
            'base_fresh': bool(status.get('base_available')),
            'config_ok': bool(status.get('docking_config_ok', True)),
            'dock_exit_done': not bool(status.get('docked_lock', False)),
            # Automatic docking stays closed until a measured capture zone and
            # envelope exist (plan 7.3); DOCK_DEBUG is the only motion entry.
            'dock_enabled': False,
            'dock_tag_fresh': bool(status.get('marker_visible')),
            'dock_envelope_ok': bool(
                status.get('docking_envelope_ok', True)),
        }

    def readiness(self, kind='NAV_ONLY'):
        if kind not in MISSION_KINDS:
            raise ApiError(f'未知任务类型: {kind}', 422, 'invalid_kind')
        status = self._status()
        activity = self.store.active_activity()
        blockers = evaluate_readiness(kind, self._readiness_snapshot(kind))
        return {
            'schema_version': READINESS_SCHEMA_VERSION,
            'kind': kind,
            'can_start': not blockers,
            'motion_state': _motion_state_name(status),
            'blockers': [item.to_dict() for item in blockers],
            'imu': {
                'state': status.get('imu_bias_state'),
                'ready': bool(status.get('imu_bias_ready')),
                'heartbeat_fresh': bool(status.get('imu_bias_fresh')),
                'data_fresh': bool(status.get('imu_data_fresh')),
                'bias_epoch': status.get('imu_bias_epoch'),
            },
            'active_operation': activity,
            'session_id': self.session_id,
        }

    # Routes and missions --------------------------------------------------

    def _mission_kind(self, payload):
        kind = payload.get('kind')
        if kind in (None, ''):
            dock = payload.get('dock')
            if dock in ('nav', 'none'):
                return 'NAV_ONLY'
            if dock in ('aruco', 'dock', 'fine'):
                return 'NAV_DOCK'
            raise ApiError(
                '必须显式指定任务类型 kind（NAV_ONLY 或 NAV_DOCK）',
                422, 'KIND_REQUIRED')
        kind = str(kind).upper()
        if kind == 'TRANSFER_CYCLE':
            raise ApiError(
                '传送带交接/退站功能尚未提供', 422, 'FEATURE_NOT_AVAILABLE')
        if kind not in MISSION_KINDS:
            raise ApiError(f'未知任务类型: {kind}', 422, 'invalid_kind')
        return kind

    def plan_route(self, payload):
        active, graph = self._active_graph()
        start = str(payload.get('start_node') or payload.get('start') or '')
        goal = str(payload.get('goal_node') or payload.get('goal') or '')
        if not start or not goal:
            raise ApiError('必须指定 start_node 和 goal_node', 400)
        try:
            compiled = compile_route(
                graph, start, goal, active['id'], active['revision'])
        except TopologyError as error:
            raise ApiError(str(error), 409, 'route_unreachable') from error
        grid = self.store.read_grid(active['id'], active['revision'])
        try:
            robot_radius = float(
                payload.get('robot_radius', DEFAULT_ROBOT_RADIUS))
            margin = float(
                payload.get('clearance_margin', DEFAULT_CLEARANCE_MARGIN))
            validate_route_geometry(
                grid, compiled, robot_radius=robot_radius,
                clearance_margin=margin)
            safe = True
            errors = []
        except (TopologyError, ValueError) as error:
            safe = False
            errors = [str(error)]
        return {
            'route': compiled.to_payload(),
            'safe': safe,
            'errors': errors,
        }

    def create_mission(self, payload, actor='system', request_id=None):
        """Create and queue one mission with atomic acceptance semantics.

        Order matters: hard readiness blockers are rejected *before* a row
        exists (no doomed task), the single activity slot is claimed before the
        mission is written (no two missions can both believe they own the
        robot), and a queue failure closes the row and frees the slot.
        """

        kind = self._mission_kind(payload)
        if request_id:
            existing = self.store.mission_by_request(request_id)
            if existing is not None:
                return existing
        self._require_mode(('TOPOLOGY',))
        snapshot = self._readiness_snapshot(kind)
        blockers = [
            item for item in evaluate_readiness(kind, snapshot)
            if item.code in HARD_MISSION_BLOCKERS
        ]
        if blockers:
            first = blockers[0]
            raise ApiError(first.message, 409, first.code)
        plan = self.plan_route(payload)
        if not plan['safe']:
            raise ApiError(
                '路线静态几何校验未通过，禁止启动: '
                + '; '.join(plan['errors']), 409, 'route_unsafe')
        active, graph = self._active_graph()
        start = str(payload.get('start_node') or payload.get('start') or '')
        goal = str(payload.get('goal_node') or payload.get('goal') or '')
        compiled = compile_route(
            graph, start, goal, active['id'], active['revision'])
        self._generation += 1
        generation = self._generation
        ident = str(request_id) if request_id else uuid.uuid4().hex[:12]
        try:
            self.store.claim_activity(
                'mission', ident, self.session_id, generation)
        except Conflict as error:
            raise ApiError(str(error), 409, 'TASK_BUSY') from error
        try:
            mission = self.store.create_mission(
                compiled, actor=actor, kind=kind, request_id=request_id,
                session_id=self.session_id, generation=generation)
        except Exception:
            self.store.release_activity(ident, reason='create_failed')
            raise
        self.store.retarget_activity(ident, mission['id'])
        try:
            command = self.command_bus.submit('mission', mission['id'])
        except CommandError as error:
            self.store.update_mission_state(
                mission['id'], 'FAILED', actor=actor, message=str(error),
                reason_code='QUEUE_FULL', phase='REJECTED')
            self.store.release_activity(mission['id'], reason='queue_full')
            raise ApiError(str(error), 429, error.code) from error
        mission['operation_id'] = command.operation_id
        mission['revision'] = self.shared_status.revision
        return mission

    def list_missions(self, limit=50):
        return self.store.list_missions(limit)

    def get_mission(self, mission_id):
        try:
            return self.store.get_mission(mission_id)
        except Exception as error:
            raise ApiError(str(error), 404, 'not_found') from error

    def cancel_mission(self, mission_id, actor='system'):
        mission = self.get_mission(mission_id)
        if mission['state'] in ('SUCCEEDED', 'CANCELED', 'FAILED'):
            raise ApiError('任务已经结束', 409, 'mission_finished')
        self.store.update_mission_state(
            mission_id, 'CANCELING', actor=actor, phase='CANCELING',
            reason_code='OPERATOR_CANCEL')
        activity = self.store.active_activity()
        owns = activity is not None and activity.get('ident') == mission_id
        if not owns:
            # Nobody can be executing it (no slot), so close it now instead of
            # leaving a CANCELING ghost that needs a controller round-trip.
            self.store.update_mission_state(
                mission_id, 'CANCELED', actor=actor,
                message='任务尚未启动，已直接取消',
                reason_code='OPERATOR_CANCEL', phase='CANCELED')
            return {
                'mission_id': mission_id,
                'state': 'CANCELED',
                'operation_id': None,
                'revision': self.shared_status.revision,
            }
        try:
            command = self.command_bus.submit('cancel', mission_id)
        except CommandError as error:
            raise ApiError(str(error), 409, 'mission_cancel_failed') from error
        except Exception as error:
            raise ApiError(str(error), 409, 'mission_cancel_failed') from error
        return {
            'mission_id': mission_id,
            'state': 'CANCELING',
            'operation_id': command.operation_id,
            'revision': self.shared_status.revision,
        }

    def initial_pose(self, payload, actor='operator'):
        self._require_mode(('LOCALIZATION', 'TOPOLOGY'))
        status = self._status()
        if not status.get('amcl_available'):
            raise ApiError('AMCL 未就绪，不能设置初始位姿',
                           409, 'amcl_unavailable')
        active = self._active()
        if (str(payload.get('map_id')) != active['id']
                or int(payload.get('map_revision', -1)) != active['revision']):
            raise ApiError('初始位姿必须绑定活动地图和 revision',
                           409, 'map_mismatch')
        if payload.get('confirm') is not True:
            raise ApiError('必须显式确认初始位姿', 400, 'confirmation_required')
        try:
            x = float(payload.get('x'))
            y = float(payload.get('y'))
            yaw = float(payload.get('yaw'))
        except (TypeError, ValueError) as error:
            raise ApiError('初始位姿必须是有限数值', 400) from error
        if not all(math.isfinite(value) for value in (x, y, yaw)):
            raise ApiError('初始位姿必须是有限数值', 400)
        value = f'{x},{y},{yaw}'
        try:
            command = self.command_bus.submit('initial_pose', value)
        except CommandError as error:
            raise ApiError(str(error), 409, error.code) from error
        self.pose_gate.mark_sent()
        self.shared_status.update({
            **self.pose_gate.snapshot(),
            'pose_required': True,
            'pose_confirmed': False,
        })
        self.store.add_event('info', 'initial_pose_requested', actor, None, {
            'map_id': active['id'],
            'map_revision': active['revision'],
            'x': x, 'y': y, 'yaw': yaw,
        })
        return {
            'operation_id': command.operation_id,
            'revision': self.shared_status.revision,
            'pose': {'x': x, 'y': y, 'yaw': yaw},
        }

    # Profiles -------------------------------------------------------------

    def profiles(self):
        payload = self.gateway.profiles_payload(self._status())
        payload['mode'] = self.modes.snapshot()
        return payload

    def start_profile(self, profile, actor='admin'):
        if profile not in PROFILE_TO_MODE:
            raise ApiError('未知 profile', 404)
        target = PROFILE_TO_MODE[profile]
        try:
            plan = self.modes.plan(
                target, self._status(),
                self.arbiter.snapshot().get('owner'))
        except ControlError as error:
            raise ApiError(str(error), error.status, error.code) from error
        try:
            for unit in plan.stop_units:
                self.gateway.control_unit(unit, 'stop')
            for unit in plan.start_units:
                self.gateway.control_unit(unit, 'start')
        except ModuleControlError as error:
            for started_unit in plan.start_units:
                try:
                    self.gateway.control_unit(started_unit, 'stop')
                except ModuleControlError:
                    pass
            self.modes.commit('IDLE')
            self.shared_status.update({
                'mode': 'IDLE', 'profile': None, 'profile_ready': False,
            })
            raise ApiError(str(error), error.status) from error
        state = self.modes.commit(target, plan.profile)
        self.shared_status.update({
            'mode': state.mode,
            'profile': state.profile,
            'profile_ready': profile_ready(plan.profile, self._status()),
        })
        self.store.add_event('info', 'profile_started', actor, None, {
            'profile': profile,
            'profile_mode': target,
            'start_units': list(plan.start_units),
            'stop_units': list(plan.stop_units),
        })
        if 's100-localization.service' in (
                set(plan.stop_units) | set(plan.start_units)):
            self._rearm_pose_gate(f'启动 {profile} profile 时重启了 localization')
        if profile == 'mapping':
            # Clear the previous session's "saved" state so the UI warns before
            # stopping an unsaved map.
            try:
                self.command_bus.submit('mapping_started')
            except CommandError:
                pass
        return state

    def stop_profile(self, actor='admin'):
        try:
            plan = self.modes.plan(
                'IDLE', self._status(),
                self.arbiter.snapshot().get('owner'))
        except ControlError as error:
            raise ApiError(str(error), error.status, error.code) from error
        try:
            for unit in plan.stop_units:
                self.gateway.control_unit(unit, 'stop')
        except ModuleControlError as error:
            raise ApiError(str(error), error.status) from error
        state = self.modes.commit('IDLE')
        self.shared_status.update({
            'mode': 'IDLE', 'profile': None, 'profile_ready': False,
        })
        if 's100-localization.service' in plan.stop_units:
            self._rearm_pose_gate('停止 profile 后 localization 已关闭')
        self.store.add_event('info', 'profile_stopped', actor, None, {
            'previous': plan.previous,
        })
        return state

    # Events and legacy ----------------------------------------------------

    def events(self, limit=100, since=None):
        return self.store.list_events(limit=limit, since=since)

    def import_legacy_stations(self, stations_path, actor='admin'):
        try:
            saved = self.store.import_legacy_stations(
                stations_path, actor=actor)
        except Exception as error:
            raise ApiError(str(error), 409) from error
        return saved

    def save_map(self, name, actor='operator'):
        self._require_mode(('MAPPING',))
        name = str(name or '').strip()
        if not name:
            raise ApiError('缺少地图名称', 400)
        if not MAP_ID_PATTERN.fullmatch(name):
            raise ApiError(
                '地图名称只能包含字母、数字、下划线和连字符，'
                '并以字母或数字开头（最长 64）', 400, 'invalid_name')
        try:
            command = self.command_bus.submit('save_map', name)
        except CommandError as error:
            raise ApiError(str(error), 409, error.code) from error
        self.store.add_event('info', 'map_save_requested', actor, None, {
            'name': name,
        })
        return {
            'operation_id': command.operation_id,
            'revision': self.shared_status.revision,
        }
