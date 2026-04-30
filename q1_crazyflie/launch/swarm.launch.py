"""
다중 드론 군집 비행 풀 스택 런치.

구성:
  1. serial_listener_node                — USB Listener → q1/tags
  2. crazyflie_driver_node               — 다중 드론 (uris 리스트)
  3. tag_extpos_node                     — q1/tags → /cfN/external_position
  4. swarm_controller_node               — 편대 제어

사용:
  ros2 launch q1_crazyflie swarm.launch.py serial_port:=/dev/ttyUSB0

이륙: ros2 topic pub --once /swarm/takeoff std_msgs/Empty {}
편대 중심: ros2 topic pub --once /swarm/center geometry_msgs/Point "{x: 3.0, y: 3.5, z: 0.0}"
착륙: ros2 topic pub --once /swarm/land std_msgs/Empty {}
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    cf_dir = get_package_share_directory('q1_crazyflie')

    return LaunchDescription([
        DeclareLaunchArgument('serial_port', default_value='/dev/ttyUSB0'),
        DeclareLaunchArgument('baud_rate', default_value='115200'),
        DeclareLaunchArgument(
            'cf_params',
            default_value=os.path.join(cf_dir, 'config', 'crazyflie_params_swarm.yaml')),
        DeclareLaunchArgument(
            'extpos_params',
            default_value=os.path.join(cf_dir, 'config', 'tag_extpos_params_swarm.yaml')),
        DeclareLaunchArgument(
            'swarm_params',
            default_value=os.path.join(cf_dir, 'config', 'swarm_params.yaml')),

        Node(
            package='q1_gateway',
            executable='serial_listener',
            name='q1_listener',
            parameters=[
                os.path.join(cf_dir, 'config', 'serial_listener_params.yaml'),
                {
                    'serial_port': LaunchConfiguration('serial_port'),
                    'baud_rate': LaunchConfiguration('baud_rate'),
                },
            ],
            output='screen',
        ),
        Node(
            package='q1_crazyflie',
            executable='crazyflie_driver',
            name='crazyflie_driver',
            parameters=[LaunchConfiguration('cf_params')],
            output='screen',
        ),
        Node(
            package='q1_crazyflie',
            executable='tag_extpos',
            name='tag_extpos',
            parameters=[LaunchConfiguration('extpos_params')],
            output='screen',
        ),
        Node(
            package='q1_crazyflie',
            executable='swarm_controller',
            name='swarm_controller',
            parameters=[LaunchConfiguration('swarm_params')],
            output='screen',
        ),
    ])
