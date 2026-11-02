#!/usr/bin/env python3
"""Run imu_bias_filter with fast test parameters (offline P1 checks)."""

import sys

sys.argv = [
    'imu_bias_filter',
    '--ros-args',
    '-p', 'warmup_seconds:=1.0',
    '-p', 'collection_seconds:=2.0',
    '-p', 'collection_min_samples:=120',
    '-p', 'verification_seconds:=1.0',
    '-p', 'verification_min_samples:=50',
    '-p', 'attempt_timeout:=25.0',
]

from simple_follower_ros2.imu_bias_filter import main  # noqa: E402

main()
