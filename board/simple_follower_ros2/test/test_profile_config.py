"""Static configuration tests for profiles, Nav2 defaults, and units."""

import os
from pathlib import Path
import unittest


HERE = Path(__file__).resolve()
REPO = HERE.parents[3]


def _first_existing(*candidates):
    for candidate in candidates:
        if candidate.exists():
            return candidate
    return candidates[0]


# The repository keeps ROS packages under board/; a board workspace keeps them
# under src/. Both layouts must pass the same checks.
NAV2 = _first_existing(
    REPO / 'board' / 'wheeltec_robot_nav2',
    REPO / 'src' / 'wheeltec_robot_nav2',
)
# Unit files are installed by an administrator, so a board checkout usually has
# none; S100_SYSTEMD_DIR points the checks at a staging copy during deployment.
SYSTEMD = (Path(os.environ['S100_SYSTEMD_DIR']).expanduser()
           if os.environ.get('S100_SYSTEMD_DIR')
           else REPO / 'deployment' / 'systemd')


class ProfileConfigTest(unittest.TestCase):
    def test_localization_launch_is_localization_only(self):
        text = (NAV2 / 'launch' / 'localization_only.launch.py').read_text(
            encoding='utf-8')
        self.assertIn("'localization_launch.py'", text)
        self.assertNotIn("'navigation_launch.py'", text)
        self.assertIn('param_S100_diff.yaml', text)
        # IfCondition evaluates the substituted string as Python, so booleans
        # passed to nav2_bringup must be spelled True/False, never true/false.
        self.assertIn("'use_composition': 'False'", text)
        self.assertIn("'use_respawn': 'False'", text)

    def test_mapping_launch_only_starts_slam_and_map_saver(self):
        import re
        text = (NAV2 / 'launch' / 'mapping.launch.py').read_text(
            encoding='utf-8')
        # Ignore the module docstring: it explains the outage and therefore
        # mentions the forbidden files by name.
        code = re.sub(r'""".*?"""', '', text, flags=re.S)
        self.assertIn('async_slam_toolbox_node', code)
        self.assertIn("executable='map_saver_server'", code)
        # 2026-10-30 16:41 outage: wheeltec_slam_toolbox's online_async_launch.py
        # starts turn_on_wheeltec_robot + wheeltec_lidar itself.  With s100-base
        # and s100-lidar already running, the second wheeltec_robot_node opened
        # the same /dev/ttyACM0 and killed the original (SerialException), so
        # there was no odometry and no map.  This launch must never include it.
        self.assertNotIn('online_async_launch.py', code)
        self.assertNotIn('turn_on_wheeltec_robot', code)
        self.assertNotIn('wheeltec_lidar', code)
        # map_saver is a lifecycle node: without a manager it stays inactive and
        # every /map_saver/save_map call fails, which is what "保存地图" hit.
        self.assertIn('nav2_lifecycle_manager', code)
        self.assertIn("name='map_saver'", code)
        self.assertIn("'node_names': ['map_saver']", code)

    def test_slam_mapping_params_match_this_robot(self):
        import yaml
        path = NAV2 / 'param' / 'slam_mapping.yaml'
        params = yaml.safe_load(path.read_text(encoding='utf-8'))
        slam = params['slam_toolbox']['ros__parameters']
        # There is no plain `odom` frame on this chassis; the EKF publishes
        # odom_combined -> base_footprint.
        self.assertEqual(slam['odom_frame'], 'odom_combined')
        self.assertEqual(slam['base_frame'], 'base_footprint')
        self.assertEqual(slam['map_frame'], 'map')
        self.assertEqual(slam['scan_topic'], '/scan')
        self.assertEqual(slam['mode'], 'mapping')
        self.assertLessEqual(slam['map_update_interval'], 2.0)

    def test_waypoint_cycle_is_opt_in(self):
        for name in ('wheeltec_nav2_only.launch.py',
                     'wheeltec_nav2.launch.py'):
            with self.subTest(name=name):
                text = (NAV2 / 'launch' / name).read_text(encoding='utf-8')
                self.assertIn('start_waypoint_cycle', text)
                # Lowercase 'false' makes IfCondition raise NameError at launch.
                self.assertIn("default_value='False'", text)
                self.assertNotIn("default_value='false'", text)
                self.assertIn('IfCondition', text)

    def test_profile_units_and_sudoers_are_exact(self):
        if not SYSTEMD.is_dir():
            self.skipTest(
                'unit files are not part of the board source tree; '
                'set S100_SYSTEMD_DIR to a staging copy')
        expected = {
            's100-localization.service': 'localization_only.launch.py',
            's100-slam.service': 'mapping.launch.py',
            's100-nav2.service': 'wheeltec_nav2_only.launch.py',
            's100-camera-stream.service': 'camera_stream',
        }
        for unit, token in expected.items():
            with self.subTest(unit=unit):
                text = (SYSTEMD / unit).read_text(encoding='utf-8')
                self.assertIn(token, text)
                self.assertIn('User=wheeltec', text)
        sudoers = (SYSTEMD / 's100-module-control').read_text(
            encoding='utf-8')
        for unit in ('s100-slam.service', 's100-localization.service',
                     's100-nav2.service'):
            self.assertIn(f'/usr/bin/systemctl start {unit}', sudoers)
            self.assertIn(f'/usr/bin/systemctl stop {unit}', sudoers)
        self.assertNotIn('/bin/sh', sudoers)
        self.assertNotIn('ALL=(root) NOPASSWD: ALL', sudoers)


if __name__ == '__main__':
    unittest.main()
