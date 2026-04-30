"""
단일 드론 호버링 전용 런치 (cf1, 1m).

구성 (drone_follow_me.launch.py에서 follow 노드만 뺀 형태):
  1. serial_listener_node (q1_gateway)        — USB Listener → q1/tags (앵커 1회 + 태그 스트림)
  2. crazyflie_driver_node                    — Crazyradio + Flow deck (cf1)
  3. tag_extpos_node                          — q1/tags(GR2F99) → /cf1/external_position

사용 (별도 터미널):
  ros2 launch q1_crazyflie hover.launch.py serial_port:=/dev/ttyUSB0
  ros2 topic pub --once /cf1/takeoff std_msgs/Float32 "data: 1.0"
  ros2 topic pub --once /cf1/cmd_pos geometry_msgs/Point "{x: 3.0, y: 3.5, z: 1.0}"
  ros2 topic pub --once /cf1/land std_msgs/Empty {}

사람 추종까지 하려면 drone_follow_me.launch.py를 사용.
군집 비행은 swarm.launch.py.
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
            default_value=os.path.join(cf_dir, 'config', 'crazyflie_params.yaml')),
        DeclareLaunchArgument(
            'extpos_params',
            default_value=os.path.join(cf_dir, 'config', 'tag_extpos_params.yaml')),

        # 1. UWB Listener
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
        # 2. Crazyflie 드라이버 (Flow deck + UWB extpos 수신)
        Node(
            package='q1_crazyflie',
            executable='crazyflie_driver',
            name='crazyflie_driver',
            parameters=[LaunchConfiguration('cf_params')],
            output='screen',
        ),
        # 3. tag_extpos 브릿지 (GR2F99 → /cf1/external_position)
        Node(
            package='q1_crazyflie',
            executable='tag_extpos',
            name='tag_extpos',
            parameters=[LaunchConfiguration('extpos_params')],
            output='screen',
        ),
    ])
