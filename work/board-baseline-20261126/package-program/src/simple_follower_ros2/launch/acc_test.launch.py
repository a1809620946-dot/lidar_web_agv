"""精度测试专用启动：nav2 原样拉起来，外加 acc_test 旁听节点。

用法（板卡）：
    ros2 launch simple_follower_ros2 acc_test.launch.py

它做的事和 `ros2 launch wheeltec_nav2 wheeltec_nav2_only.launch.py` 完全一样，
只是多起一个 acc_test（只订阅 /goal_pose 和 TF，不发目标、不发速度），
让你在 RViz 里点完目标点就能看到偏差，不必再开第二个终端。

只想起测试节点（nav2 已经在跑）：
    ros2 run simple_follower_ros2 acc_test
"""

import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    robot_dir = get_package_share_directory('turn_on_wheeltec_robot')
    nav_dir = get_package_share_directory('wheeltec_nav2')

    with open(os.path.join(robot_dir, 'config', 'wheeltec_param.yaml'), 'r') as stream:
        car_mode = yaml.safe_load(stream)['car_mode']

    default_map = os.path.join(nav_dir, 'map', 'WHEELTEC.yaml')
    default_params = os.path.join(
        nav_dir, 'param', 'wheeltec_params', 'param_{}.yaml'.format(car_mode))

    return LaunchDescription([
        DeclareLaunchArgument('map', default_value=default_map),
        DeclareLaunchArgument('params', default_value=default_params),
        DeclareLaunchArgument('use_sim_time', default_value='false'),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(nav_dir, 'launch', 'wheeltec_nav2_only.launch.py')),
            launch_arguments={
                'map': LaunchConfiguration('map'),
                'params': LaunchConfiguration('params'),
                'use_sim_time': LaunchConfiguration('use_sim_time'),
            }.items(),
        ),

        Node(
            package='simple_follower_ros2',
            executable='acc_test',
            name='acc_test',
            output='screen',
            parameters=[{
                'settle_time': 1.0,
                'arrive_radius': 0.35,
                'snap_radius': 0.30,
            }],
        ),
    ])
