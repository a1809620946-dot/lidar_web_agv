#!/usr/bin/env python3
"""Stationary smoke test for the S100 workbench HTTP API.

The test never starts a profile, publishes a velocity, or creates a mission
that could move the vehicle. It exercises authentication, CSRF/Origin checks,
map upload/activation, graph revision rules, route planning, and the mission
gate that must reject work while the vehicle is not localized.

Run it against a shadow instance so the live site data is not touched:

    STATION_WEB_PORT=8089 S100_DATA_DIR=$HOME/s100_data_smoke \
      STATION_AUTH_FILE=$HOME/s100-smoke-auth.json \
      ros2 run simple_follower_ros2 station_web

    python3 scripts/board_smoke_test.py --base-url http://127.0.0.1:8089 \
      --user admin --password ... --viewer viewer --viewer-password ...

Exit code 0 means every check passed; 1 means at least one failed.
"""

import argparse
import json
import secrets
import sys
import urllib.error
import urllib.request
from http.cookiejar import CookieJar


class Client:
    def __init__(self, base_url):
        self.base_url = base_url.rstrip('/')
        self.jar = CookieJar()
        self.opener = urllib.request.build_opener(
            urllib.request.HTTPCookieProcessor(self.jar))
        self.csrf = ''

    def request(self, method, path, body=None, content_type=None,
                csrf=False, origin=True):
        url = self.base_url + path
        headers = {'Accept': 'application/json'}
        if content_type:
            headers['Content-Type'] = content_type
        if csrf:
            headers['X-CSRF-Token'] = self.csrf
        if origin:
            headers['Origin'] = self.base_url
        request = urllib.request.Request(
            url, data=body, headers=headers, method=method)
        try:
            with self.opener.open(request, timeout=20) as response:
                return response.status, dict(response.headers), response.read()
        except urllib.error.HTTPError as error:
            return error.code, dict(error.headers), error.read()

    def json(self, method, path, payload=None, **kwargs):
        body = None
        content_type = None
        if payload is not None:
            body = json.dumps(payload).encode('utf-8')
            content_type = 'application/json'
        status, headers, raw = self.request(
            method, path, body, content_type, **kwargs)
        try:
            data = json.loads(raw.decode('utf-8')) if raw else None
        except (UnicodeDecodeError, json.JSONDecodeError):
            data = None
        return status, data


def multipart(parts):
    boundary = '----s100smoke' + secrets.token_hex(8)
    chunks = []
    for name, filename, content, content_type in parts:
        disposition = f'form-data; name="{name}"'
        if filename:
            disposition += f'; filename="{filename}"'
        chunks.append(f'--{boundary}\r\n'.encode('ascii'))
        chunks.append(f'Content-Disposition: {disposition}\r\n'.encode('ascii'))
        if content_type:
            chunks.append(f'Content-Type: {content_type}\r\n'.encode('ascii'))
        chunks.append(b'\r\n' + content + b'\r\n')
    chunks.append(f'--{boundary}--\r\n'.encode('ascii'))
    return b''.join(chunks), f'multipart/form-data; boundary={boundary}'


def pgm(width=60, height=40, value=254):
    header = f'P5\n{width} {height}\n255\n'.encode('ascii')
    return header + bytes([value]) * (width * height)


MAP_YAML = b"""image: map.pgm
resolution: 0.05
origin: [-1.5, -1.0, 0.0]
negate: 0
occupied_thresh: 0.65
free_thresh: 0.196
"""


class Smoke:
    def __init__(self):
        self.passed = 0
        self.failed = 0

    def expect(self, label, status, data, wanted):
        if status in wanted:
            self.passed += 1
            print(f'PASS {label} -> {status}')
            return True
        self.failed += 1
        detail = data if isinstance(data, (str, bytes)) else json.dumps(
            data, ensure_ascii=False)[:300]
        print(f'FAIL {label} -> {status} (wanted {sorted(wanted)}) {detail}')
        return False

    def check(self, label, ok, detail=''):
        if ok:
            self.passed += 1
            print(f'PASS {label}')
        else:
            self.failed += 1
            print(f'FAIL {label} {detail}')


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--base-url', default='http://127.0.0.1:8088')
    parser.add_argument('--user', default='admin')
    parser.add_argument('--password', required=True)
    parser.add_argument('--viewer', default='viewer')
    parser.add_argument('--viewer-password', default=None)
    args = parser.parse_args(argv)

    smoke = Smoke()
    admin = Client(args.base_url)
    anonymous = Client(args.base_url)

    status, data = anonymous.json('GET', '/api/v1/health')
    smoke.expect('health is public', status, data, {200})

    status, data = anonymous.json('GET', '/api/v1/status')
    smoke.expect('status requires a session', status, data, {401})

    status, data = anonymous.json(
        'POST', '/api/v1/auth/login',
        {'user': args.user, 'password': 'definitely-wrong'})
    smoke.expect('wrong password is rejected', status, data, {401})

    status, data = admin.json(
        'POST', '/api/v1/auth/login',
        {'user': args.user, 'password': args.password})
    smoke.expect('admin login', status, data, {200})
    admin.csrf = (data or {}).get('csrf_token', '')

    status, data = admin.json('GET', '/api/v1/status')
    smoke.expect('admin reads status', status, data, {200})
    print('     mode=%s state=%s pose_required=%s cmd_vel_publishers=%s' % (
        (data or {}).get('mode'), (data or {}).get('state'),
        (data or {}).get('pose_required'),
        (data or {}).get('cmd_vel_publishers')))

    status, data = admin.json('GET', '/api/v1/profiles')
    smoke.expect('profiles are readable', status, data, {200})

    status, data = admin.json('GET', '/api/v1/maps')
    smoke.expect('maps list', status, data, {200})

    body, content_type = multipart([
        ('name', None, b'smoke', None),
        ('yaml', 'map.yaml', MAP_YAML, 'application/x-yaml'),
        ('pgm', 'map.pgm', pgm(), 'image/x-portable-graymap'),
    ])
    status, _, raw = admin.request('POST', '/api/v1/maps', body, content_type)
    record = {}
    try:
        record = json.loads(raw.decode('utf-8'))
    except (UnicodeDecodeError, json.JSONDecodeError):
        pass
    smoke.expect('map upload without CSRF', status, record, {403})

    status, _, raw = admin.request(
        'POST', '/api/v1/maps', body, content_type, csrf=True)
    record = json.loads(raw.decode('utf-8')) if raw else {}
    if not smoke.expect('map upload with CSRF', status, record, {201}):
        return 1
    map_id = record['id']
    map_revision = record['revision']
    print(f'     map={map_id} revision={map_revision}')

    status, data = admin.json(
        'POST', f'/api/v1/maps/{map_id}/{map_revision}/activate',
        csrf=True)
    smoke.expect('activate map', status, data, {200})

    status, data = admin.json('GET', '/api/v1/status')
    smoke.expect('status after activation', status, data, {200})
    smoke.check('activation requires a new pose',
                bool((data or {}).get('pose_required')),
                json.dumps(data, ensure_ascii=False)[:200])

    status, data = admin.json(
        'POST', '/api/v1/localization/initial-pose',
        {'map_id': map_id, 'map_revision': map_revision,
         'x': -0.5, 'y': 0.0, 'yaw': 0.0, 'confirm': True},
        csrf=True)
    smoke.expect('initial pose gated by mode/AMCL', status, data,
                 {400, 403, 409})

    status, headers, raw = admin.request(
        'GET', f'/api/v1/maps/{map_id}/{map_revision}/image')
    smoke.expect('map image download', status, raw[:20], {200})
    smoke.check('map image is a P5 PGM', raw.startswith(b'P5'), raw[:20])

    nodes = [
        {'id': 'n1', 'kind': 'station', 'label': 'A', 'x': -0.5, 'y': 0.0,
         'approach_yaw': 0.0, 'enabled': True},
        {'id': 'n2', 'kind': 'junction', 'label': 'B', 'x': 0.2, 'y': 0.3,
         'enabled': True},
        {'id': 'n3', 'kind': 'station', 'label': 'C', 'x': 0.8, 'y': -0.3,
         'approach_yaw': 1.57, 'enabled': True},
    ]
    edges = [
        {'id': 'e1', 'from_node': 'n1', 'to_node': 'n2', 'enabled': True},
        {'id': 'e2', 'from_node': 'n2', 'to_node': 'n3', 'enabled': True},
    ]
    status, data = admin.json(
        'PUT', '/api/v1/graph',
        {'base_graph_revision': 0,
         'graph': {'map_id': 'other', 'map_revision': map_revision,
                   'nodes': nodes, 'edges': edges}},
        csrf=True)
    smoke.expect('graph rejects another map', status, data, {409})

    status, data = admin.json(
        'PUT', '/api/v1/graph',
        {'base_graph_revision': 0,
         'graph': {'map_id': map_id, 'map_revision': map_revision,
                   'nodes': nodes, 'edges': edges}},
        csrf=True)
    smoke.expect('graph save', status, data, {200})

    status, data = admin.json(
        'PUT', '/api/v1/graph',
        {'base_graph_revision': 0,
         'graph': {'map_id': map_id, 'map_revision': map_revision,
                   'nodes': nodes, 'edges': edges}},
        csrf=True)
    smoke.expect('stale graph revision is rejected', status, data, {409})

    status, data = admin.json('GET', '/api/v1/graph')
    smoke.expect('graph read back', status, data, {200})
    if status == 200:
        graph = data.get('graph') or {}
        smoke.check(
            'graph contains 3 nodes / 2 edges',
            len(graph.get('nodes') or []) == 3
            and len(graph.get('edges') or []) == 2,
            json.dumps(graph, ensure_ascii=False)[:200])

    status, data = admin.json(
        'POST', '/api/v1/routes/plan',
        {'start_node': 'n1', 'goal_node': 'n3'}, csrf=True)
    smoke.expect('route plan', status, data, {200})
    if status == 200:
        print(f"     safe={data.get('safe')} errors={data.get('errors')}")

    status, data = admin.json(
        'POST', '/api/v1/routes/plan',
        {'start_node': 'n1', 'goal_node': 'missing'}, csrf=True)
    smoke.expect('route plan rejects unknown node', status, data, {400, 409})

    status, data = admin.json(
        'POST', '/api/v1/missions',
        {'start_node': 'n1', 'goal_node': 'n3'}, csrf=True)
    smoke.expect('mission is gated without LOCALIZATION/pose', status, data,
                 {400, 403, 409})
    status, data = admin.json('GET', '/api/v1/missions')
    missions = (data or {}).get('missions') or []
    smoke.check('no mission was created',
                status == 200 and not missions,
                json.dumps(missions, ensure_ascii=False)[:200])

    for label, path in (
            ('events', '/api/v1/events'),
            ('diagnostics', '/api/v1/diagnostics'),
            ('export', '/api/v1/export'),
            ('legacy status', '/api/status')):
        status, data = admin.json('GET', path)
        smoke.expect(label, status, data, {200})

    for label, path in (
            ('index page', '/'),
            ('workbench.js', '/static/workbench.js'),
            ('auth.js', '/static/auth.js')):
        status, headers, raw = admin.request('GET', path)
        smoke.expect(label, status, raw[:60], {200})

    if args.viewer_password:
        viewer = Client(args.base_url)
        status, data = viewer.json(
            'POST', '/api/v1/auth/login',
            {'user': args.viewer, 'password': args.viewer_password})
        smoke.expect('viewer login', status, data, {200})
        viewer.csrf = (data or {}).get('csrf_token', '')
        status, data = viewer.json('GET', '/api/v1/status')
        smoke.expect('viewer reads status', status, data, {200})
        status, _, raw = viewer.request(
            'POST', '/api/v1/maps', body, content_type, csrf=True)
        smoke.expect('viewer cannot upload a map', status, raw[:120], {403})

    status, data = admin.json('POST', '/api/v1/auth/logout', {}, csrf=True)
    smoke.expect('logout', status, data, {200})
    status, data = admin.json('GET', '/api/v1/status')
    smoke.expect('session is gone after logout', status, data, {401})

    print(f'\n{smoke.passed} passed, {smoke.failed} failed')
    return 0 if smoke.failed == 0 else 1


if __name__ == '__main__':
    sys.exit(main())
