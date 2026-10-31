import os
import stat
import tempfile
import unittest
from unittest import mock

import yaml

from simple_follower_ros2 import imu_ekf_config
from simple_follower_ros2.imu_ekf_config import (
    ConfigError,
    TARGET_IMU_CONFIG,
    TARGET_IMU_TOPIC,
    TARGET_IMU_TWIST_REJECTION,
    TARGET_ODOM_CONFIG,
    apply,
    check,
    load_ekf_parameters,
    patch_ekf_text,
    patch_launch_text,
    rollback,
)


EKF_TEMPLATE = """### ekf config file ###
ekf_filter_node:
    ros__parameters:
        frequency: 10.0
        two_d_mode: true
        imu0:  /imu/data_raw  #  /imu/data_raw    #/imu/data_filtered
        imu0_config: [false, false, false,
                      false, false, true,
                      false, false, false,
                      false, false, true,
                      false, false, false]
        imu0_differential: false
        imu0_relative: true
        imu0_twist_rejection_threshold: 1.542 # 角速度异常过滤(如yaw_vel跳变)
        odom0: odom
        odom0_config: [false, false, false,
                       false, false, false,
                       true,  true,  false,
                       false, false, true,
                       false, false, false]
        odom0_differential: true
        process_noise_covariance: [0.05]
"""

LAUNCH_TEMPLATE = """import os
import launch_ros.actions
from launch import LaunchDescription


def generate_launch_description():
    robot_ekf = object()
    ld = LaunchDescription()
    ld.add_action(robot_ekf)
    return ld
"""


def write_fixture(directory, ekf_text=EKF_TEMPLATE,
                  launch_text=LAUNCH_TEMPLATE):
    ekf_path = os.path.join(directory, 'ekf.yaml')
    launch_path = os.path.join(directory, 'turn_on_wheeltec_robot.launch.py')
    with open(ekf_path, 'w', encoding='utf-8', newline='') as handle:
        handle.write(ekf_text)
    with open(launch_path, 'w', encoding='utf-8', newline='') as handle:
        handle.write(launch_text)
    os.chmod(ekf_path, 0o640)
    os.chmod(launch_path, 0o644)
    return ekf_path, launch_path


class PatchTextTest(unittest.TestCase):
    def test_ekf_patch_sets_all_fifteen_items_and_preserves_other_params(self):
        patched, changed = patch_ekf_text(EKF_TEMPLATE)
        self.assertTrue(changed)
        parameters = load_ekf_parameters(patched)
        self.assertEqual(parameters['imu0'], TARGET_IMU_TOPIC)
        self.assertEqual(parameters['imu0_config'], TARGET_IMU_CONFIG)
        self.assertEqual(parameters['odom0_config'], TARGET_ODOM_CONFIG)
        self.assertFalse(parameters['imu0_differential'])
        self.assertTrue(parameters['odom0_differential'])
        self.assertEqual(
            parameters['imu0_twist_rejection_threshold'],
            TARGET_IMU_TWIST_REJECTION)
        self.assertEqual(parameters['frequency'], 10.0)
        self.assertEqual(parameters['process_noise_covariance'], [0.05])
        # The vendor comments survive the surgical text replacement.
        self.assertIn('### ekf config file ###', patched)
        self.assertIn('#/imu/data_filtered', patched)
        self.assertIn('# 角速度异常过滤', patched)

    def test_ekf_patch_refuses_missing_twist_threshold(self):
        text = EKF_TEMPLATE.replace(
            'imu0_twist_rejection_threshold:', 'imu0_rate_gate_broken:')
        with self.assertRaises(ConfigError):
            patch_ekf_text(text)

    def test_ekf_patch_is_idempotent(self):
        patched, _changed = patch_ekf_text(EKF_TEMPLATE)
        again, changed = patch_ekf_text(patched)
        self.assertFalse(changed)
        self.assertEqual(again, patched)

    def test_ekf_patch_refuses_missing_config_block(self):
        text = EKF_TEMPLATE.replace('imu0_config:', 'imu0_config_broken:')
        with self.assertRaises(ConfigError):
            patch_ekf_text(text)

    def test_launch_patch_adds_node_before_robot_ekf(self):
        patched, changed = patch_launch_text(LAUNCH_TEMPLATE)
        self.assertTrue(changed)
        self.assertEqual(patched.count("executable='imu_bias_filter'"), 1)
        self.assertEqual(patched.count('ld.add_action(imu_bias_filter)'), 1)
        self.assertLess(
            patched.index('ld.add_action(imu_bias_filter)'),
            patched.index('ld.add_action(robot_ekf)'))
        compile(patched, 'patched', 'exec')

    def test_launch_patch_is_idempotent(self):
        patched, _changed = patch_launch_text(LAUNCH_TEMPLATE)
        again, changed = patch_launch_text(patched)
        self.assertFalse(changed)
        self.assertEqual(again, patched)

    def test_launch_patch_refuses_missing_anchor(self):
        text = LAUNCH_TEMPLATE.replace('robot_ekf', 'something_else')
        with self.assertRaises(ConfigError):
            patch_launch_text(text)

    def test_launch_patch_refuses_partial_patch(self):
        text = LAUNCH_TEMPLATE.replace(
            'ld.add_action(robot_ekf)',
            'ld.add_action(imu_bias_filter)\n    ld.add_action(robot_ekf)')
        with self.assertRaises(ConfigError):
            patch_launch_text(text)


class ApplyAndRollbackTest(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.ekf_path, self.launch_path = write_fixture(self.directory.name)
        self.backup_dir = os.path.join(self.directory.name, 'backup')
        self.ekf_mode = stat.S_IMODE(os.stat(self.ekf_path).st_mode)
        with open(self.ekf_path, 'rb') as handle:
            self.original_ekf = handle.read()
        with open(self.launch_path, 'rb') as handle:
            self.original_launch = handle.read()

    def tearDown(self):
        self.directory.cleanup()

    def test_check_is_read_only(self):
        result = check(self.ekf_path, self.launch_path)
        self.assertTrue(result['ekf']['changed'])
        self.assertTrue(result['launch']['changed'])
        self.assertFalse(result['patched'])
        with open(self.ekf_path, 'rb') as handle:
            self.assertEqual(handle.read(), self.original_ekf)
        with open(self.launch_path, 'rb') as handle:
            self.assertEqual(handle.read(), self.original_launch)

    def test_apply_creates_manifest_and_second_apply_is_idempotent(self):
        result = apply(self.ekf_path, self.launch_path, self.backup_dir)
        self.assertEqual(result['status'], 'applied')
        self.assertTrue(os.path.exists(result['manifest']))
        self.assertEqual(len(result['files']), 2)

        parameters = load_ekf_parameters(
            open(self.ekf_path, encoding='utf-8').read())
        self.assertEqual(parameters['imu0'], TARGET_IMU_TOPIC)
        self.assertEqual(parameters['imu0_config'], TARGET_IMU_CONFIG)
        self.assertEqual(parameters['odom0_config'], TARGET_ODOM_CONFIG)
        self.assertFalse(parameters['imu0_config'][5])
        self.assertTrue(parameters['imu0_config'][11])
        self.assertFalse(parameters['odom0_config'][11])
        self.assertEqual(
            parameters['imu0_twist_rejection_threshold'],
            TARGET_IMU_TWIST_REJECTION)

        with open(self.ekf_path, 'rb') as handle:
            patched_ekf = handle.read()
        second = apply(self.ekf_path, self.launch_path, self.backup_dir)
        self.assertEqual(second['status'], 'already-applied')
        with open(self.ekf_path, 'rb') as handle:
            self.assertEqual(handle.read(), patched_ekf)

    def test_rollback_restores_exact_original_bytes(self):
        apply(self.ekf_path, self.launch_path, self.backup_dir)
        result = rollback(self.backup_dir)
        self.assertEqual(result['status'], 'rolled-back')
        with open(self.ekf_path, 'rb') as handle:
            self.assertEqual(handle.read(), self.original_ekf)
        with open(self.launch_path, 'rb') as handle:
            self.assertEqual(handle.read(), self.original_launch)
        self.assertEqual(stat.S_IMODE(os.stat(self.ekf_path).st_mode),
                         self.ekf_mode)

    def test_rollback_refuses_manual_change(self):
        apply(self.ekf_path, self.launch_path, self.backup_dir)
        with open(self.ekf_path, 'a', encoding='utf-8') as handle:
            handle.write('# manual edit\n')
        with self.assertRaises(ConfigError):
            rollback(self.backup_dir)

    def test_second_write_failure_restores_first_file(self):
        real_atomic_write = imu_ekf_config._atomic_write

        def flaky(path, data, mode=None):
            if (os.path.basename(path)
                    == 'turn_on_wheeltec_robot.launch.py'):
                raise OSError('simulated launch write failure')
            return real_atomic_write(path, data, mode)

        with mock.patch.object(
                imu_ekf_config, '_atomic_write', side_effect=flaky):
            with self.assertRaises(OSError):
                apply(self.ekf_path, self.launch_path, self.backup_dir)
        with open(self.ekf_path, 'rb') as handle:
            self.assertEqual(handle.read(), self.original_ekf)
        with open(self.launch_path, 'rb') as handle:
            self.assertEqual(handle.read(), self.original_launch)

    def test_anchor_mismatch_refuses_before_writing(self):
        mismatched = LAUNCH_TEMPLATE.replace(
            'ld.add_action(robot_ekf)', 'ld.add_action(navigation)')
        with open(self.launch_path, 'w', encoding='utf-8') as handle:
            handle.write(mismatched)
        with self.assertRaises(ConfigError):
            apply(self.ekf_path, self.launch_path, self.backup_dir)
        with open(self.ekf_path, 'rb') as handle:
            self.assertEqual(handle.read(), self.original_ekf)

    def test_target_yaml_is_still_valid_yaml(self):
        apply(self.ekf_path, self.launch_path, self.backup_dir)
        with open(self.ekf_path, encoding='utf-8') as handle:
            document = yaml.safe_load(handle)
        self.assertIn('ekf_filter_node', document)


if __name__ == '__main__':
    unittest.main()
