"""Regression tests for signal-safe station-web shutdown."""

import ast
import pathlib
from types import SimpleNamespace
import unittest


SOURCE = (pathlib.Path(__file__).resolve().parents[1]
          / 'simple_follower_ros2' / 'station_web.py')


def _load_stop_request():
    tree = ast.parse(SOURCE.read_text(encoding='utf-8'))
    function = next(node for node in tree.body
                    if isinstance(node, ast.FunctionDef)
                    and node.name == '_request_stop')
    module = ast.Module(body=[function], type_ignores=[])
    ast.fix_missing_locations(module)
    namespace = {}
    exec(compile(module, str(SOURCE), 'exec'), namespace)
    return namespace['_request_stop']


class _Event:
    def __init__(self):
        self.set_calls = 0
        self.is_set_calls = 0

    def set(self):
        self.set_calls += 1

    def is_set(self):
        self.is_set_calls += 1
        return self.set_calls > 0

    def wait(self, timeout):
        return self.is_set()


class _Controller:
    def __init__(self):
        self.running = True
        self.spin_calls = 0
        self.shutdown_calls = 0
        self.in_spin = False
        self.docking = SimpleNamespace(close=lambda: None)

    def spin_some(self, _timeout):
        self.spin_calls += 1

    def shutdown(self, **_kwargs):
        if self.in_spin:
            raise AssertionError('shutdown re-entered an active spin')
        self.shutdown_calls += 1

    def status_snapshot(self):
        return {}

    def destroy_node(self):
        pass


class _Thread:
    def __init__(self, **_kwargs):
        pass

    def start(self):
        pass


def _run_main_control_section(controller, event, handlers):
    """Run the actual main try/finally with ROS and server startup replaced."""
    tree = ast.parse(SOURCE.read_text(encoding='utf-8'))
    main = next(node for node in tree.body
                if isinstance(node, ast.FunctionDef) and node.name == 'main')
    # Execute the production loop and its entire cleanup block, rather than
    # recreating their ordering in the test.  Startup objects are simple fakes.
    control = next(node for node in main.body
                   if isinstance(node, ast.Try) and node.finalbody)
    request = next(node for node in tree.body
                   if isinstance(node, ast.FunctionDef)
                   and node.name == '_request_stop')
    noop = lambda *_args, **_kwargs: None
    namespace = dict.fromkeys((
        'command_bus', 'scan_buffer', 'pose_buffer', 'map_buffer',
        'teleop_manager', 'systemd_gateway', 'security', 'site_service',
        'arbiter', 'host', 'port', 'docking_settings', 'camera_preview'), None)
    namespace.update({
        'controller': controller,
        'stop_event': event,
        'ready_event': _Event(),
        'shared_status': SimpleNamespace(update=noop),
        'pose_gate': SimpleNamespace(observe=noop, snapshot=lambda: {}),
        'threading': SimpleNamespace(Thread=_Thread),
        'signal': SimpleNamespace(
            SIGINT=2, SIGTERM=15,
            signal=lambda number, handler: handlers.__setitem__(number, handler)),
        'time': SimpleNamespace(monotonic=lambda: 0.0),
        'rclpy': SimpleNamespace(shutdown=noop),
        '_run_server': noop,
        'SPIN_TIMEOUT_SECONDS': 0.2,
        'SYSTEM_TRACE_SECONDS': 1.0,
        'fatal': None,
        'visual_feed': None,
        'site_store': None,
    })
    wrapper = ast.FunctionDef(
        name='_run',
        args=ast.arguments(posonlyargs=[], args=[], kwonlyargs=[],
                           kw_defaults=[], defaults=[]),
        body=[ast.Assign(targets=[ast.Name(id='fatal', ctx=ast.Store())],
                         value=ast.Constant(value=None)), control],
        decorator_list=[])
    module = ast.Module(body=[request, wrapper], type_ignores=[])
    ast.fix_missing_locations(module)
    exec(compile(module, str(SOURCE), 'exec'), namespace)
    namespace['_run']()


class StationWebShutdownTests(unittest.TestCase):
    def test_signal_request_only_sets_flags(self):
        request_stop = _load_stop_request()
        event = _Event()
        controller = _Controller()

        request_stop(event, controller)

        self.assertEqual(event.set_calls, 1)
        self.assertFalse(controller.running)
        self.assertEqual(controller.shutdown_calls, 0)

    def test_signal_during_spin_defers_shutdown_until_finally(self):
        event = _Event()
        controller = _Controller()
        handlers = {}

        # Deliver both registered handlers during an active spin.  Any ROS
        # cleanup here raises, reproducing the re-entry that caused the hang.
        def spin_with_signal(_timeout):
            controller.spin_calls += 1
            controller.in_spin = True
            try:
                handlers[15](15, None)
                handlers[2](2, None)
                self.assertEqual(controller.shutdown_calls, 0)
            finally:
                controller.in_spin = False

        controller.spin_some = spin_with_signal
        _run_main_control_section(controller, event, handlers)

        self.assertEqual(controller.spin_calls, 1)
        self.assertEqual(controller.shutdown_calls, 1)
        self.assertFalse(controller.running)
        # A repeated signal after cleanup remains a harmless stop request.
        handlers[15](15, None)
        self.assertEqual(controller.shutdown_calls, 1)
        self.assertGreaterEqual(event.set_calls, 3)


if __name__ == '__main__':
    unittest.main()
