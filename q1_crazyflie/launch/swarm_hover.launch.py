"""
4기 동시 호버링 전용 런치 (UWB 미사용).

swarm.launch.py에서 UWB 관련 노드(serial_listener, tag_extpos)와
편대 제어(swarm_controller)를 전부 뺀 형태. crazyflie_driver만 4대 설정으로
실행하므로, 각 드론은 펌웨어 EKF + Flow deck만으로 제자리 호버링합니다.

구성:
  1. crazyflie_driver_node  — cf1~cf4 (crazyflie_params_swarm.yaml의 uris/cf_names)

UWB 안 씀:
  crazyflie_params_swarm.yaml에 enable_extpos가 없어 기본값 False.
  → /cfN/external_position을 받아도 EKF에 주입하지 않음 (애초에 발행도 안 함).
  → 위치 추정은 Flow deck(옵티컬 플로우 + ToF)만으로, 발산 없이 안정적.
  ⚠️ 따라서 cmd_pos 좌표는 UWB 월드 절대좌표가 아니라 각 드론 이륙점 기준 로컬.

사용 (별도 터미널):
  ros2 launch q1_crazyflie swarm_hover.launch.py

  # 4대 동시 이륙 (1m). 각 토픽이 개별이므로 4번 발행:
  for n in 1 2 3 4; do \
    ros2 topic pub --once /cf$n/takeoff std_msgs/Float32 "data: 1.0"; done

  # 4대 동시 착륙:
  for n in 1 2 3 4; do \
    ros2 topic pub --once /cf$n/land std_msgs/Empty {}; done

  # 비상 정지 (전체):
  ros2 topic pub --once /emergency_stop std_msgs/Empty {}

편대 비행/UWB 절대좌표 추종은 swarm.launch.py를 사용.
단일 드론 호버는 hover.launch.py.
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

        # crazyflie 드라이버 (cf1~cf4, Flow deck 단독 호버)
        Node(
            package='q1_crazyflie',
            executable='crazyflie_driver',
            name='crazyflie_driver',
            parameters=[LaunchConfiguration('cf_params')],
            output='screen',
        ),
    ])
