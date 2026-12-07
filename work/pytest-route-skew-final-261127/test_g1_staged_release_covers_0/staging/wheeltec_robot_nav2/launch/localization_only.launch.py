"""Localization-only profile: map_server + AMCL, no planner/controller.

Used by the LOCALIZATION and TOPOLOGY modes so no Nav2 controller can publish
/cmd_vel while WaypointPilot owns motion.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    nav_dir = get_package_share_directory('wheeltec_nav2')
    bringup_dir = get_package_share_directory('nav2_bringup')
    map_default = os.path.join(nav_dir, 'map', 'WHEELTEC.yaml')
    params_default = os.path.join(
        nav_dir, 'param', 'wheeltec_params', 'param_S100_diff.yaml')
    # Fast DDS 2.6 can discover restarted participants while their SHM data
    # path no longer delivers samples. In the 2026-11-11 incident AMCL accepted
    # initialpose over UDP but not the default path, and stopped consuming TF /
    # scans. Scope UDP to this localization launch; device processes and AMCL
    # algorithm parameters keep their existing configuration.
    transport_profile = os.path.join(nav_dir, 'param', 'fastdds_localization_udp.xml')

    map_file = LaunchConfiguration('map', default=map_default)
    params_file = LaunchConfiguration('params', default=params_default)
    use_sim_time = LaunchConfiguration('use_sim_time', default='false')

    return LaunchDescription([
        DeclareLaunchArgument('map', default_value=map_default),
        DeclareLaunchArgument('params', default_value=params_default),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        SetEnvironmentVariable(
            'FASTRTPS_DEFAULT_PROFILES_FILE', transport_profile),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(bringup_dir, 'launch',
                             'localization_launch.py')),
            launch_arguments={
                'map': map_file,
                'use_sim_time': use_sim_time,
                'params_file': params_file,
                'autostart': 'true',
                'use_composition': 'False',
                'use_respawn': 'False',
            }.items(),
        ),
    ])
