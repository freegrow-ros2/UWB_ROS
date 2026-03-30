"""
Launch Example 2: Dynamic Follow Me (Drone).

Requires drone_uwb_world.launch.py to be running already.
Starts:
  - target_tag_sim   : virtual person walking in a circle
  - drone_follow_me  : P-controller that commands a drone to follow the person
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('q1_uwb_sim')
    params = os.path.join(pkg, 'config', 'drone_follow_me_params.yaml')
    use_sim_time = LaunchConfiguration('use_sim_time', default='false')

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),

        # Virtual human tag (person walking in a circle)
        Node(
            package='q1_uwb_sim',
            executable='target_tag_sim',
            name='target_tag_sim',
            output='screen',
            parameters=[params, {'use_sim_time': use_sim_time}],
        ),

        # Drone follow-me controller
        Node(
            package='q1_uwb_sim',
            executable='drone_follow_me',
            name='drone_follow_me',
            output='screen',
            parameters=[params, {'use_sim_time': use_sim_time}],
        ),
    ])
