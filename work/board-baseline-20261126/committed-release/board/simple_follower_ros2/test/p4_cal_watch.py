#!/usr/bin/env python3
"""Request one IMU calibration through the supervisor and watch it finish.

Read-only apart from the calibration request itself (which only commands an
authorisation; it never publishes velocity).
"""

import json
import sys
import time

import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from rclpy.node import Node
from std_srvs.srv import Trigger


def values_of(message):
    if not message.status:
        return {}
    return {item.key: item.value for item in message.status[0].values}


class Watch(Node):
    def __init__(self):
        super().__init__('p4_cal_watch')
        self.snapshot = {}
        self.updated = 0.0
        self.create_subscription(
            DiagnosticArray, '/imu_bias/diagnostics', self._on_diag, 10)
        self.client = self.create_client(
            Trigger, '/motion/calibration/start')

    def _on_diag(self, message):
        self.snapshot = values_of(message)
        self.updated = time.monotonic()


def wait_for(node, seconds):
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.2)


def main():
    rclpy.init()
    node = Watch()
    wait_for(node, 2.0)
    before = int(node.snapshot.get('bias_epoch') or 0)
    print('epoch_before=%d state=%s' % (before, node.snapshot.get('state')))
    if not node.client.wait_for_service(timeout_sec=5.0):
        print('calibration start service unavailable')
        return 2
    future = node.client.call_async(Trigger.Request())
    rclpy.spin_until_future_complete(node, future, timeout_sec=10.0)
    response = future.result()
    print('request: success=%s message=%s' % (
        None if response is None else response.success,
        None if response is None else response.message))
    if response is None or not response.success:
        return 2

    deadline = time.monotonic() + 150.0
    last = ''
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.2)
        snap = node.snapshot
        epoch = int(snap.get('bias_epoch') or 0)
        line = 't=%5.1fs state=%s epoch=%s samples=%s warmup=%s reason=%s' % (
            time.monotonic() - (deadline - 150.0),
            snap.get('state'), epoch, snap.get('window_samples'),
            snap.get('warmup_remaining'), snap.get('last_reason'))
        if line != last:
            print(line)
            last = line
        if epoch > before:
            print('DONE epoch=%d bias=%s r_gz=%s mad=%s' % (
                epoch, snap.get('bias_z'), snap.get('r_gz'),
                snap.get('mad', snap.get('last_reason'))))
            node.destroy_node()
            rclpy.shutdown()
            return 0
        if snap.get('state') == 'REJECTED':
            print('REJECTED reason=%s' % snap.get('last_reason'))
            node.destroy_node()
            rclpy.shutdown()
            return 1
    print('timeout')
    node.destroy_node()
    rclpy.shutdown()
    return 1


if __name__ == '__main__':
    sys.exit(main())
