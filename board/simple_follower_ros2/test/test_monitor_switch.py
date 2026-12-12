from concurrent.futures import Future
from types import SimpleNamespace

import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor

from simple_follower_ros2.monitor_switch import monitor
from simple_follower_ros2.return_executor import TimedExecutor
from simple_follower_ros2.station_demo import StationController


@pytest.mark.parametrize('enabled', [False, True, None])
def test_mode_in_exported_mission(tmp_path, enabled):
    from simple_follower_ros2.data_store import SiteStore
    from simple_follower_ros2.topology import compile_route
    from test_data_store_v2 import graph, write_map
    store = SiteStore(tmp_path)
    try:
        record = store.import_map(write_map(tmp_path), name='warehouse')
        store.activate_map(record['id'], record['revision'])
        plan = compile_route(store.save_graph(graph(), 0), 'a', 'b', 'warehouse', 1)
        ident = store.create_mission(plan)['id']
        store.update_mission_state(ident, 'PREPARING', performance_monitor=enabled)
        assert store.mission_evidence(ident)['summary']['performance_monitor'] is enabled
    finally:
        store.close()


def test_executor_switch_keeps_node_and_resumes_timing(tmp_path, monkeypatch):
    monkeypatch.setattr(monitor, 'directory', str(tmp_path))
    monkeypatch.setattr(monitor, 'station_enabled', False)
    monkeypatch.setattr(monitor, 'pending', None)
    rclpy.init()
    node = rclpy.create_node('monitor_switch_replay')
    executor = TimedExecutor(None)
    executor.add_node(node)
    controller = SimpleNamespace(_executor=executor, _cb_total=0,
        _tick_calls=0, _spin_calls=0, _spin_empty=0, state='IDLE',
        mission_id=None, estop_active=False, _web_teleop_claimed=lambda: False,
        docking=None, return_timing=None)
    def change(on):
        ack = Future()
        monitor.pending = (on, ack)
        StationController.spin_some(controller, 0)
        return ack.result()
    try:
        for _ in range(2):
            change(True)
            assert executor.spin_once.__func__ is TimedExecutor.spin_once
            assert executor.get_nodes() == [node]
            assert controller.return_timing.spans
            controller.state = 'RUNNING'
            with pytest.raises(RuntimeError):
                change(False)
            controller.state = 'IDLE'
            writer = change(False)
            writer.join(3)
            assert not writer.is_alive()
            assert controller.return_timing is None
            assert executor.spin_once.__func__ is SingleThreadedExecutor.spin_once
            assert executor.wait_for_ready_callbacks.__func__ is SingleThreadedExecutor.wait_for_ready_callbacks
            assert executor.get_nodes() == [node]
    finally:
        if controller.return_timing:
            controller.return_timing.stop.set()
            controller.return_timing.thread.join(3)
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()
