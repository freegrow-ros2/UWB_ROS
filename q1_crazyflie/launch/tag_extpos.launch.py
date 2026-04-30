"""
tag_extpos 단독 런치.

q1_gateway의 serial_listener_node가 별도로 동작 중이어야 합니다
(노트북에 listener USB 연결 후):
  ros2 launch q1_gateway q1_listener.launch.py serial_port:=/dev/ttyUSB0
또는:
  ros2 run q1_gateway serial_listener --ros-args -p serial_port:=/dev/ttyUSB0
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_dir = get_package_share_directory('q1_crazyflie')
    default_params = os.path.join(pkg_dir, 'config', 'tag_extpos_params.yaml')

    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=default_params),
        Node(
            package='q1_crazyflie',
            executable='tag_extpos',
            name='tag_extpos',
            parameters=[LaunchConfiguration('params_file')],
            output='screen',
        ),
    ])
