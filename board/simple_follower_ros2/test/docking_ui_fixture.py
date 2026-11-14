"""Local-only UI fixture. No ROS, SSH, systemctl, or vehicle connection."""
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
paused = False
FRAME_STAMP = 123000000
frame_seq = 0
CORNERS = [[255, 160], [385, 160], [385, 290], [255, 290]]

async def loop(app):
    global frame_seq
    while True:
        for command in bus.drain():
            commands.append(command.action)
            if command.action == 'docking_config':
                request = json.loads(command.value)
                settings.save(request['config'], request['request_id'])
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
    return web.json_response({'commands': commands, 'paused': paused})

async def set_status(request):
    """Test-only: drive the six-step dock progress without a real mission."""
    payload = await request.json()
    status.update(payload)
    return web.json_response({'ok': True})

async def pause(request):
    global paused
    paused = not paused
    return web.json_response({'paused': paused})

app = create_app(bus, status, ScanBuffer(), PoseBuffer(),
    systemd_gateway=Gateway(), docking_settings=settings, camera_preview=preview)
app.cleanup_ctx.append(context)
app.router.add_get('/fixture-status', fixture_status)
app.router.add_post('/fixture-status', set_status)
app.router.add_post('/fixture-pause', pause)
web.run_app(app, host='127.0.0.1', port=18088, print=None)
