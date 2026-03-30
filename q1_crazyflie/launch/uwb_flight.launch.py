"""
UWB 기반 Crazyflie 비행 통합 런치 파일.

실행 순서:
  1. crazyswarm2 서버 (cflib backend)
  2. uwb_extpos 브릿지 노드 (UWB → /poses)

사전 조건:
  - serial_tag_node가 별도로 실행 중이어야 함 (q1/tag/pose 발행)
  - 또는 mqtt_bridge_node가 실행 중 (use_gateway: true)
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    q1_cf_dir = get_package_share_directory('q1_crazyflie')
    cs2_dir = get_package_share_directory('crazyflie')

    crazyflies_yaml = os.path.join(q1_cf_dir, 'config', 'crazyflies.yaml')
    extpos_params = os.path.join(q1_cf_dir, 'config', 'uwb_extpos_params.yaml')

    return LaunchDescription([
        DeclareLaunchArgument(
            'crazyflies_yaml_file',
            default_value=crazyflies_yaml),
        DeclareLaunchArgument(
            'extpos_params',
            default_value=extpos_params),

        # Crazyswarm2 서버 (cflib backend)
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(cs2_dir, 'launch', 'launch.py')),
            launch_arguments={
                'crazyflies_yaml_file': LaunchConfiguration('crazyflies_yaml_file'),
                'backend': 'cflib',
            }.items(),
        ),

        # UWB → extpos 브릿지
        Node(
            package='q1_crazyflie',
            executable='uwb_extpos',
            name='uwb_extpos',
            parameters=[LaunchConfiguration('extpos_params')],
            output='screen',
        ),
    ])
