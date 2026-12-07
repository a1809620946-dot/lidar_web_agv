"""The ``/ws/visual`` payload contract after V3 S1.

The page decides between "paired by scan stamp" and the historical
"newest scan + newest pose" purely on the presence of the ``visual`` block, so
that presence has to be a contract, not an accident.
"""

import unittest

from simple_follower_ros2.web_backend.commands import CommandBus
from simple_follower_ros2.web_backend.state import SharedStatus
from simple_follower_ros2.web_backend.streams import PoseBuffer, ScanBuffer

try:
    from aiohttp.test_utils import TestClient, TestServer
except ImportError:  # pragma: no cover - board dependency, local convenience
    TestClient = None
    TestServer = None


class _Feed:
    """Duck-typed stand-in for web_backend.visual_feed.VisualFeed."""

    def __init__(self, payload=None):
        self.payload = payload
        self.latest_calls = 0
        self.waiting_calls = 0

    def latest(self):
        self.latest_calls += 1
        return self.payload

    def waiting_payload(self):
        self.waiting_calls += 1
        return {
            'schema_version': 1,
            'available': False,
            'drop_reason': 'waiting',
            'tf_status': 'WAITING',
            'scan': None,
        }

    def snapshot(self):
        return {'attempts': 0, 'available': False}


def _payload():
    return {
        'schema_version': 1,
        'available': True,
        'drop_reason': None,
        'tf_status': 'OK',
        'pairing': 'scan_stamp',
        'scan': {'seq': 7, 'stamp': 10.0, 'frame_id': 'laser', 'age_s': 0.02},
        'transform': {
            'stamp': 10.0,
            'age_s': 0.01,
            'scan_to_map': {'x': 1.0, 'y': 2.0, 'yaw': 0.1},
        },
        'base': {'x': 1.0, 'y': 2.0, 'yaw': 0.1, 'stamp': 10.0, 'age_s': 0.01},
    }


@unittest.skipUnless(TestClient is not None, 'aiohttp is not installed')
class VisualSocketTest(unittest.IsolatedAsyncioTestCase):
    async def make_client(self, feed):
        from simple_follower_ros2.web_backend.app import create_app

        app = create_app(
            CommandBus(), SharedStatus(), ScanBuffer(), PoseBuffer(),
            visual_feed=feed)
        client = TestClient(TestServer(app))
        await client.start_server()
        self.addAsyncCleanup(client.close)
        return client

    async def test_the_pairing_block_is_sent_when_enabled(self):
        client = await self.make_client(_Feed(_payload()))
        socket = await client.ws_connect('/ws/visual')
        message = await socket.receive_json(timeout=1.0)
        await socket.close()

        self.assertEqual(message['type'], 'visual')
        # The old fields stay untouched: an old page keeps working.
        self.assertIn('scan', message)
        self.assertIn('pose', message)
        self.assertTrue(message['visual']['available'])
        self.assertEqual(message['visual']['pairing'], 'scan_stamp')
        self.assertEqual(
            message['visual']['transform']['scan_to_map']['x'], 1.0)

    async def test_the_block_is_present_even_before_the_first_pair(self):
        feed = _Feed(None)
        client = await self.make_client(feed)
        socket = await client.ws_connect('/ws/visual')
        message = await socket.receive_json(timeout=1.0)
        await socket.close()

        self.assertIn('visual', message)
        self.assertFalse(message['visual']['available'])
        self.assertEqual(message['visual']['drop_reason'], 'waiting')
        self.assertEqual(feed.waiting_calls, 1)

    async def test_an_old_backend_has_no_block_at_all(self):
        client = await self.make_client(None)
        socket = await client.ws_connect('/ws/visual')
        message = await socket.receive_json(timeout=1.0)
        await socket.close()

        self.assertNotIn('visual', message)

    async def test_a_failed_lookup_is_reported_not_hidden(self):
        payload = _payload()
        payload['available'] = False
        payload['drop_reason'] = 'tf_missing'
        payload['transform'] = None
        payload['base'] = None
        client = await self.make_client(_Feed(payload))
        socket = await client.ws_connect('/ws/visual')
        message = await socket.receive_json(timeout=1.0)
        await socket.close()

        self.assertFalse(message['visual']['available'])
        self.assertEqual(message['visual']['drop_reason'], 'tf_missing')
        self.assertIsNone(message['visual']['transform'])


if __name__ == '__main__':
    unittest.main()
