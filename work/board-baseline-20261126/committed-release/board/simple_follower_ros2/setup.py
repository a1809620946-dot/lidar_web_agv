from setuptools import find_packages, setup

package_name = 'simple_follower_ros2'
data_files = []
data_files.append(('share/ament_index/resource_index/packages', ['resource/' + package_name]))
data_files.append(('share/' + package_name, ['launch/line_follower.launch.py']))
data_files.append(('share/' + package_name, ['launch/laser_follower.launch.py']))
data_files.append(('share/' + package_name, ['launch/visual_follower.launch.py']))
data_files.append(('share/' + package_name, ['launch/visual_follower.launch.py']))
data_files.append(('share/' + package_name, ['launch/adjust_hsv.launch.py']))
data_files.append(('share/' + package_name, ['launch/aruco_follower.launch.py']))
data_files.append(('share/' + package_name, ['launch/radar_follower.launch.py']))
data_files.append(('share/' + package_name, ['launch/radar_tracker.launch.py']))
data_files.append(('share/' + package_name, ['launch/acc_test.launch.py']))

data_files.append(('share/' + package_name, ['package.xml']))

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test', 'test.*']),
    data_files=data_files,
    install_requires=['setuptools', 'launch', 'aiohttp'],
    package_data={package_name: [
        'web/*.html', 'web/*.css', 'web/*.js',
        'web/assets/*.pgm', 'web/assets/*.json',
        'web/assets/s100/*.STL', 'web/assets/s100/*.urdf',
        'web/vendor/*.js', 'web/vendor/*.txt',
    ]},
    include_package_data=True,
    zip_safe=True,
    maintainer='wheeltec',
    maintainer_email='powrbv@gmail.com',
    description='TODO: Package description',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'line_follow = simple_follower_ros2.line_follow:main',
            'laserfollower = simple_follower_ros2.laserfollower:main',
            'visualtracker = simple_follower_ros2.visualTracker:main',
            'visualfollow = simple_follower_ros2.visualFollower:main',
            'adjust_hsv = simple_follower_ros2.adjust_hsv:main',
            'lasertracker = simple_follower_ros2.laserTracker:main',
            'arfollower = simple_follower_ros2.ar_follow:main',
            'radarfollower = simple_follower_ros2.radarfollower:main',
            'radarkeyboard = simple_follower_ros2.radarkeyboard:main',
            'radarTracker = simple_follower_ros2.radarTracker:main',
            'line_follow_model = simple_follower_ros2.line_follow_model:main',
            'station_demo = simple_follower_ros2.station_demo:main',
            'route_teach = simple_follower_ros2.route_teach:main',
            'route_runner = simple_follower_ros2.route_runner:main',
            'pose_capture = simple_follower_ros2.pose_capture:main',
            'acc_test = simple_follower_ros2.acc_test:main',
            'station_teach = simple_follower_ros2.station_teach:main',
            'station_test = simple_follower_ros2.station_test:main',
            'station_web = simple_follower_ros2.station_web:main',
            'aruco_service = simple_follower_ros2.aruco_service:main',
            'auth_tool = simple_follower_ros2.auth_tool:main',
            'camera_stream = simple_follower_ros2.camera_stream:main',
            'imu_bias_filter = simple_follower_ros2.imu_bias_filter:main',
            'motion_policy_node = simple_follower_ros2.motion_policy_node:main',
            'imu_ekf_config = simple_follower_ros2.imu_ekf_config:main',
            'drift_probe = simple_follower_ros2.drift_probe:main',
            'tf_probe = simple_follower_ros2.tf_probe:main',
        ],
    },
)
