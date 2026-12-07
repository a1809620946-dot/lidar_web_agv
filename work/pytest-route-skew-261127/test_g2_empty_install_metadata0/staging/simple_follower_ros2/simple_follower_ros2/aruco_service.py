#!/usr/bin/env python3
"""Standalone ArUco detector process for fine docking.

Run this module as ``s100-aruco.service`` (or
``ros2 run simple_follower_ros2 aruco_service``) for legacy operation. The
workbench commissioning page can alternatively start its own detector through
DockingRuntime, and refuses to start if this service is already publishing.
A detector crash does not terminate the control Web entry point.
"""

import os
import re
import signal
import subprocess
import sys


DEFAULT_MARKER_SIZE = '0.1'
DEFAULT_MARKER_ID = '582'
MARKER_SIZE_PATTERN = re.compile(r'^[0-9]+(?:\.[0-9]+)?$')
MARKER_ID_PATTERN = re.compile(r'^[0-9]+$')


def launch_command(environ=None):
    """Build the fixed argv list for the ArUco launch, without a shell."""

    environment = os.environ if environ is None else environ
    marker_size = str(
        environment.get('ARUCO_MARKER_SIZE', DEFAULT_MARKER_SIZE))
    marker_id = str(environment.get('ARUCO_MARKER_ID', DEFAULT_MARKER_ID))
    if not MARKER_SIZE_PATTERN.fullmatch(marker_size):
        raise ValueError('ARUCO_MARKER_SIZE must be a positive decimal')
    if not MARKER_ID_PATTERN.fullmatch(marker_id):
        raise ValueError('ARUCO_MARKER_ID must be a non-negative integer')
    return [
        'ros2', 'launch', 'aruco_ros', 'single.launch.py',
        f'marker_size:={marker_size}',
        f'marker_id:={marker_id}',
    ]


def _stop_process_group(process):
    if process is None or process.poll() is not None:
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


def supervise(spawn=None, environ=None):
    """Run the detector and return its exit code without raising on failure."""

    spawn = spawn or subprocess.Popen
    try:
        command = launch_command(environ)
    except ValueError as error:
        print(f'[aruco_service] invalid configuration: {error}',
              file=sys.stderr)
        return 2
    try:
        process = spawn(command, start_new_session=True)
    except OSError as error:
        print(f'[aruco_service] launch failed: {error}', file=sys.stderr)
        return 127

    print(f'[aruco_service] started: {" ".join(command)}', flush=True)
    try:
        return_code = process.wait()
    except KeyboardInterrupt:
        _stop_process_group(process)
        return 130
    print(
        f'[aruco_service] ArUco exited with code {return_code}',
        file=sys.stderr,
        flush=True,
    )
    return return_code


def main():
    return supervise()


if __name__ == '__main__':
    raise SystemExit(main())
