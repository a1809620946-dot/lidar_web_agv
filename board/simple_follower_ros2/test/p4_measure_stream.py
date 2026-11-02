#!/usr/bin/env python3
"""Measure the corrected IMU stream after calibration (read-only, no motion).

Checks the static acceptance items of the V2 plan:
  * corrected /imu/data_ekf rate >= 15 Hz and max receive gap <= 0.20 s
  * raw and corrected frames correspond one-to-one
  * corrected gyro_z mean close to zero while the vehicle is still
  * no /cmd_vel message at all (and no non-zero command)
"""

import json
import math
import statistics
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from sensor_msgs.msg import Imu


def stamp_of(message):
    return message.header.stamp.sec + message.header.stamp.nanosec * 1e-9


class Measure(Node):
    def __init__(self, seconds):
        super().__init__('p4_measure')
        self.deadline = time.monotonic() + seconds
        self.raw = []
        self.corrected = []
        self.cmd = []
        self.create_subscription(Imu, '/imu/data_raw', self._raw, 100)
        self.create_subscription(Imu, '/imu/data_ekf', self._corrected, 100)
        self.create_subscription(Twist, '/cmd_vel', self._cmd, 100)

    def _raw(self, message):
        self.raw.append((time.monotonic(), stamp_of(message),
                         message.angular_velocity.z))

    def _corrected(self, message):
        self.corrected.append((time.monotonic(), stamp_of(message),
                               message.angular_velocity.z))

    def _cmd(self, message):
        nonzero = any(abs(value) > 1e-9 for value in (
            message.linear.x, message.linear.y, message.linear.z,
            message.angular.x, message.angular.y, message.angular.z))
        self.cmd.append((time.monotonic(), nonzero))


def gaps(samples):
    if len(samples) < 2:
        return [float('inf')]
    return [b[0] - a[0] for a, b in zip(samples, samples[1:])]


def report(node, seconds):
    out = {'seconds': seconds}
    raw = node.raw
    cor = node.corrected
    out['raw_samples'] = len(raw)
    out['corrected_samples'] = len(cor)
    if cor:
        out['corrected_rate_hz'] = round(len(cor) / seconds, 2)
        out['corrected_max_gap'] = round(max(gaps(cor)), 4)
        cor_gaps = gaps(cor)
        out['corrected_gap_over_0_15'] = sorted(
            (round(gap, 3) for gap in cor_gaps if gap > 0.15),
            reverse=True)[:5]
        out['corrected_gap_offsets'] = [
            round(sum(cor_gaps[:index + 1]), 1)
            for index, gap in enumerate(cor_gaps) if gap > 0.15][:5]
        z = [item[2] for item in cor]
        out['corrected_mean'] = round(statistics.fmean(z), 9)
        out['corrected_std'] = round(statistics.pstdev(z), 9)
        out['corrected_min'] = round(min(z), 9)
        out['corrected_max'] = round(max(z), 9)
    if raw:
        rz = [item[2] for item in raw]
        out['raw_mean'] = round(statistics.fmean(rz), 9)
        out['raw_mad'] = round(statistics.median(
            [abs(value - statistics.median(rz)) for value in rz]), 9)
        raw_gaps = gaps(raw)
        out['raw_rate_hz'] = round(len(raw) / seconds, 2)
        out['raw_max_gap'] = round(max(raw_gaps), 4)
        out['raw_gap_over_0_15'] = sorted(
            (round(gap, 3) for gap in raw_gaps if gap > 0.15),
            reverse=True)[:5]
        out['raw_gap_offsets'] = [
            round(sum(raw_gaps[:index + 1]), 1)
            for index, gap in enumerate(raw_gaps) if gap > 0.15][:5]
    out['cmd_messages'] = len(node.cmd)
    out['cmd_nonzero'] = sum(1 for item in node.cmd if item[1])
    if raw and cor:
        raw_stamps = {round(item[1], 6) for item in raw}
        cor_stamps = {round(item[1], 6) for item in cor}
        out['matched_stamps'] = len(raw_stamps & cor_stamps)
        out['corrected_without_raw'] = len(cor_stamps - raw_stamps)
    return out


def main():
    rclpy.init()
    seconds = 65.0
    node = Measure(seconds)
    try:
        while time.monotonic() < node.deadline:
            rclpy.spin_once(node, timeout_sec=0.2)
        print(json.dumps(report(node, seconds), ensure_ascii=False))
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
