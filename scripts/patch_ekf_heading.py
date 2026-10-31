#!/usr/bin/env python3
"""Patch the vendor EKF config so a parked S100 does not rotate in map.

The S100 IMU reports a valid yaw (covariance 1e-6) and a gyro z rate with a
small positive bias.  The vendor ``ekf.yaml`` fuses both, while the wheel
odometry yaw is ignored.  While the robot is parked this makes
``odom_combined -> base_footprint`` rotate about 0.07 rad/min; AMCL follows
that rotation, and after several minutes the map pose is tens of centimetres
away from the node the vehicle is actually standing on.

This patcher sets all 15 ``imu0_config`` flags to false.  ``odom0_config``
already fuses vx/vy/vyaw, so the wheel odometry angular rate keeps the EKF
heading stable when ``/odom`` twist is zero.  The IMU stays subscribed but no
longer contributes to the 2D state.

Usage (on the board or from a copied file):
    python3 patch_ekf_heading.py --path /path/to/ekf.yaml --check
    python3 patch_ekf_heading.py --path /path/to/ekf.yaml

Exit code 0 means the file is patched or already patched; 1 means the file is
missing or does not look like the expected 15-value EKF config.
"""

import argparse
import datetime
import pathlib
import re
import shutil
import sys

DEFAULT_PATH = (
    '/home/wheeltec/wheeltec_ros2/src/turn_on_wheeltec_robot/config/ekf.yaml')
IMU_BLOCK = re.compile(
    r'(?m)^(?P<indent>[ \t]*)imu0_config:\s*\[[^\]]*\]')
ODOM_BLOCK = re.compile(
    r'(?m)^(?P<indent>[ \t]*)odom0_config:\s*\[[^\]]*\]')
BOOL_VALUE = re.compile(r'\b(?:true|false)\b')


def fail(message):
    print(f'ERROR: {message}', file=sys.stderr)
    return 1


def block_values(match):
    return [item.lower() for item in BOOL_VALUE.findall(match.group(0))]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--path', default=DEFAULT_PATH)
    parser.add_argument(
        '--check', action='store_true',
        help='report what would change without writing the file')
    args = parser.parse_args()

    path = pathlib.Path(args.path)
    if not path.is_file():
        return fail(f'{path} does not exist')
    text = path.read_text(encoding='utf-8')

    odom = ODOM_BLOCK.search(text)
    if not odom:
        return fail('odom0_config block not found')
    odom_values = block_values(odom)
    if len(odom_values) != 15:
        return fail(
            f'odom0_config has {len(odom_values)} values, expected 15')
    if odom_values[11] != 'true':
        return fail(
            'odom0_config[11] (yaw angular velocity) is false; patching the '
            'IMU heading would leave the EKF with no yaw-rate input')

    imu = IMU_BLOCK.search(text)
    if not imu:
        return fail('imu0_config block not found')
    imu_values = block_values(imu)
    if len(imu_values) != 15:
        return fail(
            f'imu0_config has {len(imu_values)} values, expected 15')

    print('current imu0_config:')
    print(imu.group(0))
    if all(value == 'false' for value in imu_values):
        print('already patched: all imu0_config values are false')
        return 0

    indent = imu.group('indent')
    continuation = indent + ' ' * 14
    new_block = (
        f'{indent}imu0_config: [false, false, false,\n'
        f'{continuation}false, false, false,\n'
        f'{continuation}false, false, false,\n'
        f'{continuation}false, false, false,\n'
        f'{continuation}false, false, false]')

    if args.check:
        print('would replace imu0_config with:')
        print(new_block)
        return 0

    stamp = datetime.datetime.now().strftime('%Y%m%d-%H%M%S')
    backup = path.with_name(f'{path.name}.bak.{stamp}')
    shutil.copy2(path, backup)
    text = text[:imu.start()] + new_block + text[imu.end():]
    path.write_text(text, encoding='utf-8')

    print(f'backup: {backup}')
    print('patched:')
    print(new_block)
    print('Restart s100-base.service and s100-localization.service, then '
          'refresh the page and set the initial pose again.')
    return 0


if __name__ == '__main__':
    sys.exit(main())
