"""
Launch Example 2: Follow Me.

Requires q1_uwb_world.launch.py to be running already (Gazebo + UWB sim).
Starts:
  - target_tag_sim  : virtual person walking in a circle
  - follow_me       : P-controller that drives the robot to follow the target
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('q1_uwb_sim')
    params = os.path.join(pkg, 'config', 'follow_me_params.yaml')
    use_sim_time = LaunchConfiguration('use_sim_time', default='true')

    rviz_cfg = os.path.join(pkg, 'rviz', 'follow_me.rviz')

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),

        # Virtual target tag (person carrying a tag)
        Node(
            package='q1_uwb_sim',
            executable='target_tag_sim',
            name='target_tag_sim',
            output='screen',
            parameters=[params, {'use_sim_time': use_sim_time}],
        ),

        # Follow-Me controller
        Node(
            package='q1_uwb_sim',
            executable='follow_me',
            name='follow_me',
            output='screen',
            parameters=[params, {'use_sim_time': use_sim_time}],
        ),

        # RViz2 visualisation
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            output='screen',
            arguments=['-d', rviz_cfg],
            parameters=[{'use_sim_time': use_sim_time}],
        ),
    ])
