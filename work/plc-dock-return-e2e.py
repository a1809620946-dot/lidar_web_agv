import asyncio
from pathlib import Path
import socketserver
import tempfile
import time
from types import SimpleNamespace

from aiohttp.test_utils import TestClient, TestServer
from simple_follower_ros2.web_backend.app import create_app
from simple_follower_ros2.web_backend.commands import CommandBus
from simple_follower_ros2.web_backend.state import SharedStatus
from simple_follower_ros2.web_backend.streams import ScanBuffer, PoseBuffer
from test_bridge import Rig, PlcHandler, server
from bridge import Agv, ModbusTcpClient, WebWorker

async def test(root, port, rig, scenario):
    class Site:
        store = SimpleNamespace(root=root)

        def create_mission(self, body, actor, request_id):
            return dict(rig.arrival, state='RUNNING', id=request_id, goal_node=body['goal_node'], kind=body['kind'])

        def get_mission(self, mission_id):
            if not rig.ready:
                return dict(rig.arrival, id=mission_id, kind='NAV_DOCK', phase='DOCKING', state='RUNNING')
            return dict(rig.arrival, id=mission_id, state='RUNNING', kind='NAV_DOCK', phase='PLC_HANDOFF', route={'plc_handoff': True})

        def list_missions(self, limit):
            return [self.get_mission('new'), rig.older]

    status = SharedStatus()
    bus = CommandBus()
    stop_at = 0
    active_operation = None
    reversing = False

    async def simulate_controller():
        nonlocal stop_at, active_operation, reversing
        while True:
            for command in bus.drain():
                if command.action == 'plc_handoff_belt':
                    rig.events.append(('agv', 'backward'))
                    stop_at = time.monotonic() + 1
                    active_operation = {'operation_id': command.operation_id, 'state': 'running'}
                elif command.action == 'plc_handoff_finish':
                    rig.events.append(('agv', 'return'))
                    reversing = True
                elif command.action == 'conveyor_stop':
                    rig.events.append(('agv', 'stop'))
                    stop_at = 0
            if active_operation and active_operation['state'] == 'running' and time.monotonic() >= stop_at:
                active_operation.update(state='done', message='手动动作到时')
            rig.op = active_operation
            rig.deadline = stop_at
            info = rig.status()
            if rig.ready:
                info.update(state='CONVEYOR_TASK', mission_id='new')
                info['conveyor']['plc_handoff'] = 'new'
            if reversing:
                info['state'] = 'RETURN'
                info['conveyor']['plc_return_started'] = 'new'
            info['conveyor']['outputs'] = {
                int(channel): value for channel, value in info['conveyor']['outputs'].items()
            }
            status.update({**info, 'status_mono': time.monotonic()})
            await asyncio.sleep(.015)

    controller = asyncio.create_task(simulate_controller())
    try:
        app = create_app(bus, status, ScanBuffer(), PoseBuffer(), site_service=Site(), conveyor_store=object())
        async with TestClient(TestServer(app)) as client:
            url = str(client.make_url('/'))
            with ModbusTcpClient('127.0.0.1', port, timeout=.2) as plc:
                worker = WebWorker(Agv(url), plc, None if scenario == 'no_sensor' else 5)
                async def tick():
                    await asyncio.to_thread(worker.tick)
                async def post(path, body):
                    return await client.post('/api/v1/' + path, json=body)
                async def job():
                    response = await client.get('/api/v1/plc-link')
                    return (await response.json())['job']
                await tick()
                normal = await post('missions', {'kind': 'NAV_ONLY', 'goal_node': 'n2', 'request_id': 'regular'})
                assert normal.status == 202
                await tick()
                assert await job() is None and not rig.events
                response = await post('missions', {'kind': 'NAV_DOCK', 'goal_node': 'n2',
                                                    'request_id': 'new', 'plc_link': {'seconds': 1}})
                assert response.status == 202, await response.text()
                assert (await job())['phase'] == 'WAITING_ARRIVAL'
                await tick()
                assert not rig.events
                if scenario == 'no_sensor':
                    original_status = rig.status

                    def waiting_status():
                        info = original_status()
                        info['conveyor']['interlock'] = 'waiting for stationary dwell'
                        return info

                    rig.status = waiting_status
                rig.ready = True
                rig.registers[5] = 0
                await asyncio.sleep(.04)
                await tick()
                assert (await job())['phase'] == 'WAITING_STATION'
                assert not rig.events
                if scenario == 'no_sensor':
                    assert 'waiting for stationary dwell' in (await job())['message'], await job()
                    rig.status = original_status
                    await asyncio.sleep(.04)
                if scenario == 'start_ack_lost':
                    rig.drop_start_ack = True
                rig.registers.update({1:1, 2:1})
                rig.registers[5] = 1
                moving = asyncio.create_task(tick())
                if scenario == 'cancel':
                    for _ in range(100):
                        if ('agv', 'backward') in rig.events:
                            break
                        await asyncio.sleep(.015)
                    else:
                        raise AssertionError(rig.events)
                    response = await post('plc-link/cancel', {'mission_id': 'new'})
                    assert response.status == 200
                await moving
                expected = {'cancel': 'CANCELED', 'sensor': 'COMPLETED', 'no_sensor': 'COMPLETED',
                            'start_ack_lost': 'FAILED'}[scenario]
                assert (await job())['phase'] == expected, await job()
                if scenario in ('sensor', 'no_sensor'):
                    assert rig.events == [('plc', 1, 1), ('agv', 'backward'), ('agv', 'return'), ('plc', 2, 1)], rig.events
                elif scenario == 'start_ack_lost':
                    assert rig.events == [('plc', 1, 1), ('plc', 2, 1)], rig.events
                else:
                    assert rig.events[:3] == [('plc', 1, 1), ('agv', 'backward'), ('plc', 2, 1)], rig.events
                await tick()
                assert rig.events.count(('plc', 1, 1)) == 1
                await asyncio.sleep(.05)
                assert (('agv', 'return') in rig.events) == (scenario in ('sensor', 'no_sensor')), rig.events
                print(scenario, expected, rig.events)
    finally:
        controller.cancel()
        try:
            await controller
        except asyncio.CancelledError:
            pass

for scenario in ('no_sensor', 'sensor', 'cancel', 'start_ack_lost'):
    rig = Rig()
    with tempfile.TemporaryDirectory() as directory, server(socketserver.ThreadingTCPServer, PlcHandler, rig) as port:
        asyncio.run(test(Path(directory), port, rig, scenario))
