"""
드론 호버 테스트 (EKF + IQR + PID 튜닝).

아키텍처 (실제 Crazyflie와 동일):
  UWB(±10cm) → IQR필터 → EKF (IMU+바로미터 융합) → 위치 제어

사용법:
  ros2 launch q1_uwb_sim drone_hover_test.launch.py
  ros2 launch q1_uwb_sim drone_hover_test.launch.py auto_tune:=true
  ros2 launch q1_uwb_sim drone_hover_test.launch.py takeoff_height:=1.0
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_dir = get_package_share_directory('q1_uwb_sim')
    config = os.path.join(pkg_dir, 'config', 'hover_test_params.yaml')
    rviz_config = os.path.join(pkg_dir, 'rviz', 'drone_sim.rviz')

    return LaunchDescription([
        DeclareLaunchArgument('takeoff_height', default_value='0.5'),
        DeclareLaunchArgument('auto_tune', default_value='false'),
        DeclareLaunchArgument('tune_ekf', default_value='false'),
        DeclareLaunchArgument('hover_duration', default_value='15.0'),

        # 1. 드론 시뮬레이터 (IMU 발행 포함)
        Node(
            package='q1_uwb_sim', executable='crazyflie_sim',
            name='crazyflie_sim', parameters=[config], output='screen'),

        # 2. UWB 시뮬레이터 (±10cm 노이즈)
        Node(
            package='q1_uwb_sim', executable='uwb_drone_sim',
            name='uwb_drone_sim', parameters=[config], output='screen'),

        # 3. EKF Estimator (IQR + IMU + 바로미터 융합)
        Node(
            package='q1_uwb_sim', executable='ekf_estimator',
            name='ekf_estimator', parameters=[config], output='screen'),

        # 4. 호버 테스트 (EKF 출력 기반 PID 제어)
        Node(
            package='q1_uwb_sim', executable='drone_hover_test',
            name='drone_hover_test',
            parameters=[config, {
                'takeoff_height': LaunchConfiguration('takeoff_height'),
                'auto_tune': LaunchConfiguration('auto_tune'),
                'tune_ekf': LaunchConfiguration('tune_ekf'),
                'hover_duration': LaunchConfiguration('hover_duration'),
            }],
            output='screen'),

        # 5. RViz
        Node(
            package='rviz2', executable='rviz2', name='rviz2',
            arguments=['-d', rviz_config], output='log'),
    ])
