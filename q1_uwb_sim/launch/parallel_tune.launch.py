"""
5대 병렬 PID/EKF 튜닝.

사용법:
  ros2 launch q1_uwb_sim parallel_tune.launch.py mode:=pid
  ros2 launch q1_uwb_sim parallel_tune.launch.py mode:=ekf
  ros2 launch q1_uwb_sim parallel_tune.launch.py mode:=pid hover_duration:=15.0
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('q1_uwb_sim')
    config = os.path.join(pkg, 'config', 'parallel_tune_params.yaml')
    rviz = os.path.join(pkg, 'rviz', 'drone_sim.rviz')

    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='pid'),
        DeclareLaunchArgument('hover_duration', default_value='10.0'),

        Node(package='q1_uwb_sim', executable='crazyflie_sim',
             name='crazyflie_sim', parameters=[config], output='screen'),

        Node(package='q1_uwb_sim', executable='uwb_drone_sim',
             name='uwb_drone_sim', parameters=[config], output='screen'),

        Node(package='q1_uwb_sim', executable='parallel_tune',
             name='parallel_tune',
             parameters=[config, {
                 'mode': LaunchConfiguration('mode'),
                 'hover_duration': LaunchConfiguration('hover_duration'),
             }],
             output='screen'),

        Node(package='rviz2', executable='rviz2', name='rviz2',
             arguments=['-d', rviz], output='log'),
    ])
