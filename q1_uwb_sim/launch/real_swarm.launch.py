"""
4대 군집비행 Swarm Show.

사용법:
  ros2 launch q1_uwb_sim real_swarm.launch.py sim:=true
  ros2 launch q1_uwb_sim real_swarm.launch.py sim:=false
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
    swarm_config = os.path.join(pkg, 'config', 'swarm_show.yaml')
    sim_config = os.path.join(pkg, 'config', 'swarm_sim_params.yaml')
    rviz = os.path.join(pkg, 'rviz', 'drone_sim.rviz')

    sim = LaunchConfiguration('sim')

    return LaunchDescription([
        DeclareLaunchArgument('sim', default_value='true'),

        # 시뮬 (4대)
        Node(package='q1_uwb_sim', executable='crazyflie_sim',
             name='crazyflie_sim', parameters=[sim_config],
             output='screen', condition=IfCondition(sim)),
        Node(package='q1_uwb_sim', executable='uwb_drone_sim',
             name='uwb_drone_sim', parameters=[sim_config],
             output='screen', condition=IfCondition(sim)),

        # 실제
        Node(package='q1_uwb_sim', executable='crazyflie_bridge',
             name='crazyflie_bridge',
             parameters=[{'sim_mode': False, 'num_drones': 3}],
             output='screen', condition=UnlessCondition(sim)),

        # 공통
        Node(package='q1_uwb_sim', executable='swarm_show',
             name='swarm_show', parameters=[swarm_config],
             output='screen'),

        Node(package='rviz2', executable='rviz2', name='rviz2',
             arguments=['-d', rviz], output='log'),
    ])
