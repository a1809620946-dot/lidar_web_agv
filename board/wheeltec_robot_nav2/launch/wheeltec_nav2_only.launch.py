import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml


def load_yaml(file_path):
    with open(file_path, 'r') as stream:
        return yaml.safe_load(stream)


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time', default='false')
    robot_dir = get_package_share_directory('turn_on_wheeltec_robot')
    nav_dir = get_package_share_directory('wheeltec_nav2')
    config = load_yaml(os.path.join(robot_dir, 'config', 'wheeltec_param.yaml'))
    car_mode = config['car_mode']

    map_file = LaunchConfiguration(
        'map', default=os.path.join(nav_dir, 'map', 'WHEELTEC.yaml'))
    params_file = LaunchConfiguration(
        'params',
        default=os.path.join(
            nav_dir, 'param', 'wheeltec_params', f'param_{car_mode}.yaml'),
    )

    return LaunchDescription([
        DeclareLaunchArgument('map', default_value=map_file),
        DeclareLaunchArgument('params', default_value=params_file),
        DeclareLaunchArgument(
            'start_waypoint_cycle',
            default_value='False',
            description='Legacy cyclic waypoint follower; off by default.'),
        Node(
            name='waypoint_cycle',
            package='nav2_waypoint_cycle',
            executable='nav2_waypoint_cycle',
            condition=IfCondition(
                LaunchConfiguration('start_waypoint_cycle')),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(robot_dir, 'launch', 'imu_processor.launch.py')),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(nav_dir, 'launch', 'bringup_launch.py')),
            launch_arguments={
                'map': map_file,
                'use_sim_time': use_sim_time,
                'params_file': params_file,
            }.items(),
        ),
    ])
