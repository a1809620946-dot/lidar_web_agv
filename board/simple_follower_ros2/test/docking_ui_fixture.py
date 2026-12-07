"""Local-only UI fixture. No ROS, SSH, systemctl, or vehicle connection.

Plan 123 C05: the fixture also owns the conveyor endpoints, because the page
tests must exercise the *real* API, role checks and ``CommandBus`` instead of a
stub that answers 404.  Output writes are recorded in memory only: nothing here
instantiates GPIO, imports Hobot.GPIO, connects to a board or moves anything.
"""
import asyncio
import io
import json
import sys
import tempfile
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from aiohttp import web
from PIL import Image, ImageDraw
from simple_follower_ros2.conveyor_control import DO_BACKWARD, DO_FORWARD
from simple_follower_ros2.conveyor_tasks import ConveyorTaskStore
from simple_follower_ros2.conveyor_manual import parse_manual_payload
from simple_follower_ros2.docking_debug import CameraPreview, DockingSettings
from simple_follower_ros2.web_backend.app import create_app
from simple_follower_ros2.web_backend.commands import CommandBus
from simple_follower_ros2.web_backend.state import SharedStatus
from simple_follower_ros2.web_backend.streams import ScanBuffer, PoseBuffer

class Gateway:
    def modules_payload(self, *args):
        return {'modules': []}

bus = CommandBus()
fixture_dir = tempfile.TemporaryDirectory(prefix='s100-docking-fixture-')
settings = DockingSettings(Path(fixture_dir.name) / 'ui-settings.json')
conveyor_store = ConveyorTaskStore(Path(fixture_dir.name) / 'conveyor-task.json')
status = SharedStatus({'state': 'IDLE', 'mode': 'TOPOLOGY', 'base_available': True,
                       'lidar_available': True, 'camera_available': True, 'aruco_available': True})
preview = CameraPreview()
image = Image.new('RGB', (640, 480), '#263c31')
draw = ImageDraw.Draw(image)
draw.rectangle((255, 160, 385, 290), fill='white')
draw.text((220, 310), 'LOCAL UI FIXTURE - NO CAMERA', fill='white')
buffer = io.BytesIO()
image.save(buffer, 'JPEG')
commands = []
command_log = []
paused = False
FRAME_STAMP = 123000000
frame_seq = 0
CORNERS = [[255, 160], [385, 160], [385, 290], [255, 290]]


class SimulatedConveyor:
    """In-memory conveyor plant: records writes, never touches hardware."""

    def __init__(self):
        self.writes = []
        self.outputs = {channel: False for channel in range(8)}
        self.operations = []
        self.operation = None
        self.available = True
        self.interlock = None
        self.reject_message = ''
        self.task = {'active': False, 'index': 0, 'count': 0,
                     'mission_id': None, 'error': '', 'remaining_s': None}
        self.manual_action = None
        self.manual_deadline = None
        self._seq = 0

    # -- test controls --------------------------------------------------
    def configure(self, payload):
        if 'available' in payload:
            self.available = bool(payload['available'])
        if 'interlock' in payload:
            self.interlock = payload['interlock'] or None
        if 'reject_message' in payload:
            self.reject_message = str(payload['reject_message'] or '')
        if 'task' in payload:
            task = payload['task'] or {}
            self.task = {'active': bool(task.get('active')),
                         'index': int(task.get('index') or 0),
                         'count': int(task.get('count') or 0),
                         'mission_id': task.get('mission_id'),
                         'error': str(task.get('error') or ''),
                         'remaining_s': task.get('remaining_s')}
        if payload.get('reset_operations'):
            self.operations = []
            self.operation = None
        if payload.get('reset'):
            self.configure({'available': True, 'interlock': None,
                            'reject_message': '', 'reset_operations': True})
            self.task = {'active': False, 'index': 0, 'count': 0,
                         'mission_id': None, 'error': '', 'remaining_s': None}
            self.manual_action = None
            self.manual_deadline = None
            self.writes = []
            self.outputs = {channel: False for channel in range(8)}

    # -- simulated control thread ---------------------------------------
    def _write(self, channel, enabled):
        self.writes.append((channel, bool(enabled)))
        self.outputs[channel] = bool(enabled)

    def _note(self, operation_id, action, state, message='', seconds=None):
        now = time.monotonic()
        record = None
        for item in self.operations:
            if item['operation_id'] == operation_id:
                record = item
                break
        if record is None:
            self._seq += 1
            record = {'operation_id': operation_id, 'action': action,
                      'seconds': seconds, 'state': 'received', 'message': '',
                      'seq': self._seq, 'updated_at': now}
            self.operations.append(record)
            del self.operations[:-12]
        if record['state'] not in ('done', 'rejected', 'failed'):
            record['state'] = state
            record['message'] = message
            record['updated_at'] = now
        self.operation = record
        return record

    def _stop_manual(self, message):
        for channel in (DO_BACKWARD, DO_FORWARD):
            self._write(channel, False)
        operation_id = self._manual_operation_id
        self._manual_operation_id = None
        self.manual_action = None
        self.manual_deadline = None
        if operation_id:
            self._note(operation_id, 'manual', 'done', message)

    def handle(self, command):
        action, value = command.action, command.value
        if action == 'conveyor_manual':
            try:
                direction, seconds = parse_manual_payload(value)
            except ValueError as error:
                self._note(command.operation_id, 'manual', 'rejected', str(error))
                return
            if not self.available:
                self._note(command.operation_id, 'manual', 'rejected',
                           'GPIO 未初始化或被其他 IO 控制器占用')
                return
            if self.reject_message:
                self._note(command.operation_id, 'manual', 'rejected',
                           self.reject_message)
                return
            if self.interlock:
                self._note(command.operation_id, 'manual', 'rejected',
                           f'传送带互锁未通过：{self.interlock}')
                return
            if self.task['active']:
                self._note(command.operation_id, 'manual', 'rejected',
                           '车辆忙碌，拒绝手动传送带动作')
                return
            self._stop_manual('切换方向')
            channel = DO_FORWARD if direction == 'forward' else DO_BACKWARD
            self._write(channel, True)
            self.manual_action = direction
            self.manual_deadline = time.monotonic() + float(seconds)
            self._manual_operation_id = command.operation_id
            self._note(command.operation_id, direction, 'running',
                       f'模拟{direction}运行中，最多 {seconds:g} 秒',
                       seconds=float(seconds))
            return
        if action == 'conveyor_stop':
            self._stop_manual('已停止手动动作')
            if self.task['active']:
                self.task = {'active': False, 'index': 0, 'count': 0,
                             'mission_id': None,
                             'error': '操作员停止传送带', 'remaining_s': None}
            self._note(command.operation_id, 'stop', 'done',
                       '已停止传送带输出')
            return

    _manual_operation_id = None

    def tick(self):
        if self.manual_deadline is not None and time.monotonic() >= self.manual_deadline:
            self._stop_manual('手动动作到时')

    def snapshot(self):
        now = time.monotonic()
        operations = []
        for record in reversed(self.operations):
            item = dict(record)
            item['age_s'] = round(now - record['updated_at'], 3)
            operations.append(item)
        latest = None if not self.operations else operations[0]
        return {
            'available': self.available,
            'reason': '' if self.available else 'GPIO 未初始化或被其他 IO 控制器占用',
            'outputs': dict(self.outputs),
            'interlock': self.interlock,
            'task': dict(self.task),
            'manual_active': self.manual_deadline is not None,
            'output_events': list(self.writes[-24:]),
            'operation': latest,
            'operations': operations,
        }


conveyor = SimulatedConveyor()


async def loop(app):
    global frame_seq
    while True:
        for command in bus.drain():
            commands.append(command.action)
            command_log.append({'action': command.action,
                                'value': command.value,
                                'operation_id': command.operation_id,
                                'high_priority': command.high_priority})
            del command_log[:-80]
            if command.action == 'docking_config':
                request = json.loads(command.value)
                settings.save(request['config'], request['request_id'])
            elif command.action in ('conveyor_manual', 'conveyor_stop'):
                conveyor.handle(command)
        conveyor.tick()
        if not paused:
            # A unique stamp per frame: reusing one value makes
            # CameraPreview's bounded overlay history evict the only key.
            frame_seq += 1
            stamp = str(FRAME_STAMP + frame_seq)
            preview.update(buffer.getvalue(), 0., stamp)
            preview.remember(stamp, {
                'stamp': stamp, 'corners': CORNERS, 'margin': .2,
                'distance': .65, 'lateral': .008, 'yaw_deg': 1.2,
                'width': 640, 'height': 480})
            status.update({'docking': {**settings.snapshot(), 'updated_at': int(time.time()),
                'entry': {'can_start': True, 'code': 'READY', 'blockers': [],
                          'warnings': [], 'checks': []},
                'start_blocked': '', 'phase': 'idle', 'phase_label': '观察中',
                'active': False, 'message': 'LOCAL UI FIXTURE',
                'sample': {'distance': .65, 'lateral': .008, 'yaw_deg': 1.2,
                           'age': .05, 'range': .65, 'stamp': stamp,
                           'stamp_str': stamp, 'corners': CORNERS,
                           'margin': .2},
                'result': None, 'operation': None,
                'calibration': {'status': 'none', 'points': [], 'model': None,
                                'error': ''},
                'controller': None,
                'reference': {'u': 320, 'v': 240, 'band': .05, 'target_z': .4},
                'camera': {'width': 640, 'height': 480, 'frame': 'camera_optical',
                           'fx': 600, 'fy': 600, 'cx': 320, 'cy': 240},
                'camera_fresh': True, 'detector_fresh': True,
                'detector': {'marker_id': 582, 'marker_size': .1},
                'health': {'freeze': 'CONFIRMED', 'imu_ready': True,
                           'stable': True, 'stable_frames': 5},
                }})
            status.update({'conveyor': conveyor.snapshot()})
        await asyncio.sleep(.1)

async def context(app):
    task = asyncio.create_task(loop(app))
    yield
    task.cancel()
    try:
        await task
    except asyncio.CancelledError:
        pass

async def fixture_status(request):
    return web.json_response({
        'commands': commands, 'command_log': command_log, 'paused': paused,
        'conveyor': conveyor.snapshot(),
        'conveyor_task': conveyor_store.load(),
        'outputs': dict(conveyor.outputs),
    })

async def set_status(request):
    """Test-only: drive the six-step dock progress without a real mission."""
    payload = await request.json()
    status.update(payload)
    return web.json_response({'ok': True})

async def set_conveyor(request):
    """Test-only: drive the simulated conveyor plant (available/interlock/task)."""
    payload = await request.json()
    conveyor.configure(payload)
    status.update({'conveyor': conveyor.snapshot()})
    return web.json_response({'ok': True, 'conveyor': conveyor.snapshot()})

async def reset_fixture(request):
    """Test-only: clear recorded commands and simulated plant state."""
    global paused
    commands.clear()
    command_log.clear()
    paused = False
    conveyor.configure({'reset': True})
    conveyor_store.save({'steps': []})
    status.update({'conveyor': conveyor.snapshot()})
    return web.json_response({'ok': True})

async def pause(request):
    global paused
    paused = not paused
    return web.json_response({'paused': paused})

app = create_app(bus, status, ScanBuffer(), PoseBuffer(),
    systemd_gateway=Gateway(), docking_settings=settings, camera_preview=preview,
    conveyor_store=conveyor_store)
app.cleanup_ctx.append(context)
app.router.add_get('/fixture-status', fixture_status)
app.router.add_post('/fixture-status', set_status)
app.router.add_post('/fixture-conveyor', set_conveyor)
app.router.add_post('/fixture-reset', reset_fixture)
app.router.add_post('/fixture-pause', pause)
web.run_app(app, host='127.0.0.1', port=18088, print=None)
