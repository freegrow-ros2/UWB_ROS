"""
실제 드론 Follow Me.

사용법:
  ros2 launch q1_uwb_sim real_follow_me.launch.py sim:=true
  ros2 launch q1_uwb_sim real_follow_me.launch.py sim:=false
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('q1_uwb_sim')
    fm_config = os.path.join(pkg, 'config', 'drone_follow_me_params.yaml')
    hover_config = os.path.join(pkg, 'config', 'scenario_1drone_params.yaml')
    rviz = os.path.join(pkg, 'rviz', 'drone_sim.rviz')

    sim = LaunchConfiguration('sim')

    return LaunchDescription([
        DeclareLaunchArgument('sim', default_value='true'),

        # 시뮬
        Node(package='q1_uwb_sim', executable='crazyflie_sim',
             name='crazyflie_sim', parameters=[hover_config],
             output='screen', condition=IfCondition(sim)),
        Node(package='q1_uwb_sim', executable='uwb_drone_sim',
             name='uwb_drone_sim', parameters=[hover_config],
             output='screen', condition=IfCondition(sim)),
        Node(package='q1_uwb_sim', executable='target_tag_sim',
             name='target_tag_sim',
             output='screen', condition=IfCondition(sim)),

        # 실제
        Node(package='q1_uwb_sim', executable='crazyflie_bridge',
             name='crazyflie_bridge',
             parameters=[{'sim_mode': False, 'num_drones': 1}],
             output='screen', condition=UnlessCondition(sim)),

        # 공통
        Node(package='q1_uwb_sim', executable='drone_follow_me',
             name='drone_follow_me', parameters=[fm_config],
             output='screen'),

        Node(package='rviz2', executable='rviz2', name='rviz2',
             arguments=['-d', rviz], output='log'),
    ])
