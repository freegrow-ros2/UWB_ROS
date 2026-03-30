"""
Launch Example 1: Odom vs UWB comparison visualisation.

Requires q1_uwb_world.launch.py to be running already (Gazebo + UWB sim).
Starts the compare node + RViz2 with a pre-configured layout.
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('q1_uwb_sim')
    rviz_cfg = os.path.join(pkg, 'rviz', 'odom_uwb_compare.rviz')
    use_sim_time = LaunchConfiguration('use_sim_time', default='true')

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),

        Node(
            package='q1_uwb_sim',
            executable='odom_uwb_compare',
            name='odom_uwb_compare',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time}],
        ),

        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            output='screen',
            arguments=['-d', rviz_cfg],
            parameters=[{'use_sim_time': use_sim_time}],
        ),
    ])
