"""
드론 사람 추종 풀 스택 런치.

구성:
  1. serial_listener_node (q1_gateway)        — USB Listener → q1/tags
  2. crazyflie_driver_node                    — Crazyradio + Flow deck
  3. tag_extpos_node                          — q1/tags → /cfN/external_position
  4. drone_follow_me_node                      — 사람 위치 → /cfN/cmd_pos

런치 인자:
  serial_port      Listener USB 포트 (기본 /dev/ttyUSB0)
  cf_params        crazyflie_params.yaml 경로
  extpos_params    tag_extpos_params.yaml 경로
  follow_params    drone_follow_me_params.yaml 경로

사용:
  ros2 launch q1_crazyflie drone_follow_me.launch.py serial_port:=/dev/ttyUSB0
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
        DeclareLaunchArgument(
            'follow_params',
            default_value=os.path.join(cf_dir, 'config', 'drone_follow_me_params.yaml')),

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
                    'lpf_alpha': 0.3,   # 팔로우미용 스무딩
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
        # 3. tag_extpos 브릿지
        Node(
            package='q1_crazyflie',
            executable='tag_extpos',
            name='tag_extpos',
            parameters=[LaunchConfiguration('extpos_params')],
            output='screen',
        ),
        # 4. follow-me
        Node(
            package='q1_crazyflie',
            executable='drone_follow_me',
            name='drone_follow_me',
            parameters=[LaunchConfiguration('follow_params')],
            output='screen',
        ),
    ])
