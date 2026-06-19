"""
4기 호버 → 전진 → 후진 군집 이동 자동 데모 런치 (UWB 미사용).

swarm_hover.launch.py(드라이버만)에 자동 시퀀스 노드를 더한 형태.
serial_listener / tag_extpos / swarm_controller는 띄우지 않으므로 UWB를
전혀 쓰지 않고, 각 드론은 Flow deck 단독으로 비행한다. 시퀀스 노드는
상대 이동(cmd_rel)을 전 드론에 동시 발행해 편대 모양을 유지한 채 함께
전진/후진한다.

구성:
  1. crazyflie_driver_node   — cf1~cf4 (crazyflie_params_swarm.yaml)
  2. swarm_hover_demo_node   — 이륙→호버→전진→후진(→착륙) 자동 시퀀스

사용:
  ros2 launch q1_crazyflie swarm_hover_demo.launch.py
  ros2 launch q1_crazyflie swarm_hover_demo.launch.py auto_land:=true cycles:=3
  ros2 launch q1_crazyflie swarm_hover_demo.launch.py move_distance:=0.5 takeoff_height:=1.2

⚠️ Flow deck 로컬 좌표 기반 상대 이동이라 절대 위치 정밀도는 없다.
   편대 절대 좌표 추종이 필요하면 swarm.launch.py(UWB 사용)를 쓸 것.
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
        DeclareLaunchArgument(
            'cf_params',
            default_value=os.path.join(cf_dir, 'config', 'crazyflie_params_swarm.yaml')),
        DeclareLaunchArgument('takeoff_height', default_value='0.5'),
        DeclareLaunchArgument('move_distance', default_value='0.3'),
        DeclareLaunchArgument('move_settle', default_value='2.5'),
        DeclareLaunchArgument('settle_time', default_value='4.0'),
        DeclareLaunchArgument('cycles', default_value='1'),
        DeclareLaunchArgument('auto_land', default_value='true'),

        # 1. crazyflie 드라이버 (cf1~cf4, Flow deck 단독)
        Node(
            package='q1_crazyflie',
            executable='crazyflie_driver',
            name='crazyflie_driver',
            parameters=[LaunchConfiguration('cf_params')],
            output='screen',
        ),
        # 2. 자동 시퀀스 데모
        Node(
            package='q1_crazyflie',
            executable='swarm_hover_demo',
            name='swarm_hover_demo',
            parameters=[{
                'cf_names': ['cf1', 'cf2', 'cf3', 'cf4'],
                'takeoff_height': LaunchConfiguration('takeoff_height'),
                'move_distance': LaunchConfiguration('move_distance'),
                'move_settle': LaunchConfiguration('move_settle'),
                'settle_time': LaunchConfiguration('settle_time'),
                'cycles': LaunchConfiguration('cycles'),
                'auto_land': LaunchConfiguration('auto_land'),
            }],
            output='screen',
        ),
    ])
