#!/usr/bin/env python3
"""Run motion_policy_node with test parameters (offline P1 checks)."""

import sys

sys.argv = [
    'motion_policy_node',
    '--ros-args',
    '-p', 'calibration_ack_timeout:=3.0',
    '-p', 'residual_allow_seconds:=60.0',
]

from simple_follower_ros2.motion_policy_node import main  # noqa: E402

main()
