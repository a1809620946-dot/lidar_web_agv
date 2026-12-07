"""Mapping profile: SLAM Toolbox plus an autostarted nav2 map saver.

Started by ``s100-slam.service`` when the Web workbench switches to MAPPING.

Hard rule learned on 2026-10-30 16:41: this launch file must NOT start the
chassis or the lidar.  It used to include ``wheeltec_slam_toolbox``'s
``online_async_launch.py``, which itself launches
``turn_on_wheeltec_robot.launch.py`` + ``wheeltec_lidar.launch.py``.  Those
units (``s100-base`` / ``s100-lidar``) are already running and required by the
mode gate, so a second ``wheeltec_robot_node`` opened the same
``/dev/ttyACM0`` and killed the original base node (SerialException), while a
second lidar driver produced CRC errors.  Result: no odometry, no SLAM, and a
dead chassis link. The mapping odometry node only subscribes to ROS topics.

``map_saver_server`` is a lifecycle node: without the lifecycle manager it stays
inactive and every ``/map_saver/save_map`` call fails.  The manager also makes
the service address ``/map_saver/save_map`` (node name ``map_saver``), which is
what ``station_demo`` subscribes to.
"""

import os
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share_dir = get_package_share_directory('wheeltec_nav2')
    default_params = os.path.join(share_dir, 'param', 'slam_mapping.yaml')

    params_file = LaunchConfiguration('slam_params_file')
    use_sim_time = LaunchConfiguration('use_sim_time')
    autostart = LaunchConfiguration('autostart')
    save_map_timeout = LaunchConfiguration('save_map_timeout')

    return LaunchDescription([
        DeclareLaunchArgument(
            'slam_params_file', default_value=default_params,
            description='slam_toolbox parameter file'),
        DeclareLaunchArgument(
            'use_sim_time', default_value='false',
            description='Use simulation clock'),
        DeclareLaunchArgument(
            'autostart', default_value='true',
            description='Automatically configure and activate map_saver'),
        DeclareLaunchArgument(
            'save_map_timeout', default_value='20.0',
            description='Seconds map_saver waits for the map to be valid'),

        ExecuteProcess(
            cmd=[sys.executable, os.path.join(os.path.dirname(__file__), 'mapping_odometry.py'),
                 '--ros-args', '-p', ['use_sim_time:=', use_sim_time]],
            output='screen',
        ),
        Node(
            package='slam_toolbox',
            executable='async_slam_toolbox_node',
            name='slam_toolbox',
            output='screen',
            parameters=[params_file, {'use_sim_time': use_sim_time}],
        ),
        Node(
            package='nav2_map_server',
            executable='map_saver_server',
            name='map_saver',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'save_map_timeout': save_map_timeout,
                'free_thresh_default': 0.25,
                'occupied_thresh_default': 0.65,
            }],
        ),
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_slam',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'autostart': autostart,
                'node_names': ['map_saver'],
            }],
        ),
    ])
