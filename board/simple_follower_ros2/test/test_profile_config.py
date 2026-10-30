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

    def test_mapping_launch_uses_slam_and_map_saver(self):
        text = (NAV2 / 'launch' / 'mapping.launch.py').read_text(
            encoding='utf-8')
        self.assertIn('online_async_launch.py', text)
        self.assertIn('map_saver_server', text)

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
