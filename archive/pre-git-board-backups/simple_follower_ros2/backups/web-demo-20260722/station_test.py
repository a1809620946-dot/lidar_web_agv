#!/usr/bin/env python3
"""Start ArUco detection and the interactive station controller together."""

import os
import signal
import subprocess
import time

from simple_follower_ros2.station_demo import main as station_main


def _ros2_list(kind):
    try:
        result = subprocess.run(
            ['ros2', kind, 'list'],
            check=False,
            capture_output=True,
            text=True,
            timeout=6,
        )
    except subprocess.TimeoutExpired:
        return None
    return set(result.stdout.splitlines()) if result.returncode == 0 else None


def _check_prerequisites():
    actions = _ros2_list('action')
    topics = _ros2_list('topic')

    if actions is None or topics is None:
        print('[ERROR] ROS 2 graph check timed out. Check that the ROS environment is sourced.')
        return False

    missing = []
    if '/navigate_to_pose' not in actions:
        missing.append('NAV2 action /navigate_to_pose')
    if '/camera/color/image_raw' not in topics:
        missing.append('camera topic /camera/color/image_raw')
    if '/camera/color/camera_info' not in topics:
        missing.append('camera topic /camera/color/camera_info')

    if missing:
        print('[ERROR] Start NAV2 and the camera first:')
        for item in missing:
            print(f'  - {item}')
        return False
    return True


def _stop_process_group(process):
    if process.poll() is not None:
        return
    os.killpg(process.pid, signal.SIGINT)
    try:
        process.wait(timeout=5)
    except subprocess.TimeoutExpired:
        os.killpg(process.pid, signal.SIGTERM)
        try:
            process.wait(timeout=2)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)


def main():
    if not _check_prerequisites():
        return 2

    command = [
        'ros2', 'launch', 'aruco_ros', 'single.launch.py',
        'marker_size:=0.1', 'marker_id:=582',
    ]
    print('[station_test] Starting ArUco marker detection...')
    aruco_process = subprocess.Popen(command, start_new_session=True)

    try:
        time.sleep(2)
        if aruco_process.poll() is not None:
            print(f'[ERROR] ArUco exited with code {aruco_process.returncode}.')
            return aruco_process.returncode or 1

        print('[station_test] Ready. Enter a/b/c, f for fine docking, or s for status.')
        station_main()
        return 0
    finally:
        print('[station_test] Stopping ArUco...')
        _stop_process_group(aruco_process)


if __name__ == '__main__':
    raise SystemExit(main())
