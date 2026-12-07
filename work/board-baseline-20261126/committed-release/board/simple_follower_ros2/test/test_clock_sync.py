import asyncio
from pathlib import Path
from subprocess import CompletedProcess

from aiohttp.test_utils import TestClient, TestServer
import pytest

from simple_follower_ros2.web_backend import app as web_app
from simple_follower_ros2.web_backend.commands import CommandBus
from simple_follower_ros2.web_backend.security import SecurityManager, hash_password
from simple_follower_ros2.web_backend.state import SharedStatus
from simple_follower_ros2.web_backend.streams import PoseBuffer, ScanBuffer


@pytest.mark.parametrize('https, auth_enabled, role, status_fields, epoch, password_code, helper_code, expected', [
    (False, False, 'admin', {}, 1795400000, 0, 0, 403),
    (True, False, 'admin', {}, 1795400000, 0, 0, 200),
    (True, True, 'viewer', {}, 1795400000, 0, 0, 403),
    (True, True, 'admin', {}, True, 0, 0, 400),
    (True, False, 'admin', {}, 1795400000, 7, 0, 401),
    (True, True, 'admin', {'mode': 'TOPOLOGY'}, 1795400000, 0, 0, 409),
    (True, True, 'admin', {'base_available': True}, 1795400000, 0, 0, 409),
    (True, True, 'admin', {'mission_id': 'active'}, 1795400000, 0, 0, 409),
    (True, True, 'admin', {}, 1795400000, 0, 3, 409),
    (True, True, 'admin', {}, 1795400000, 0, 5, 503),
    (True, True, 'admin', {}, 1795400000, 0, 0, 200),
])
def test_web_clock_sync(monkeypatch, https, auth_enabled, role, status_fields,
                        epoch, password_code, helper_code, expected):
    from aiohttp.web_request import Request

    calls = []

    def run(argv, **kwargs):
        calls.append((argv, kwargs['input']))
        code = password_code if argv[0].endswith('unix_chkpwd') else helper_code
        return CompletedProcess(argv, code)

    real_is_file = Path.is_file
    monkeypatch.setattr(Path, 'is_file', lambda path:
                        path.name in ('s100-web-set-time', 'unix_chkpwd') or real_is_file(path))
    monkeypatch.setattr(web_app.subprocess, 'run', run)
    monkeypatch.setattr(Request, 'secure', property(lambda _request: https))

    async def scenario():
        security = SecurityManager({'enabled': auth_enabled, 'users': {
            'tester': {'role': role, 'password_hash': hash_password('test-session')}}})
        status = SharedStatus({'state': 'IDLE', 'mode': 'IDLE', **status_fields})
        app = web_app.create_app(CommandBus(), status, ScanBuffer(), PoseBuffer(),
                                 security=security)
        async with TestClient(TestServer(app)) as client:
            origin = str(client.make_url('/')).replace('http:', 'https:').rstrip('/')
            headers = {'Origin': origin}
            if auth_enabled:
                session = security.login('tester', 'test-session')
                headers.update({
                    'Cookie': f'{security.cookie_name}={session.token}',
                    'X-CSRF-Token': session.csrf,
                })
            body = {'epoch': epoch, 'password': 'test-system-password'}
            if role == 'admin' and expected == 200:
                invalid = await client.post('/api/v1/clock/sync', json=body,
                                            headers={**headers, 'Origin': 'https://other.invalid'})
                assert invalid.status == 403
            response = await client.post('/api/v1/clock/sync', json=body, headers=headers)
            assert response.status == expected, await response.text()
            if expected == 200:
                assert (await response.json())['server_time'] > 1700000000

    asyncio.run(scenario())
    expected_calls = []
    if https and role == 'admin' and epoch is not True:
        expected_calls.append((['/usr/sbin/unix_chkpwd', 'wheeltec', 'nonull'],
                               b'test-system-password\0'))
        if not password_code and not status_fields:
            expected_calls.append((['/usr/bin/sudo', '-n', '/usr/local/sbin/s100-web-set-time'],
                                   f'{epoch}\n'))
    assert calls == expected_calls
