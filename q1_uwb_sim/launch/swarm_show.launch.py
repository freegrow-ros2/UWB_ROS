"""
Launch Example 3: 5-Unit Swarm Show.

Requires drone_uwb_world.launch.py to be running already.
Starts:
  - swarm_show : synchronized formation controller with collision avoidance
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('q1_uwb_sim')
    params = os.path.join(pkg, 'config', 'swarm_show.yaml')
    use_sim_time = LaunchConfiguration('use_sim_time', default='false')

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),

        Node(
            package='q1_uwb_sim',
            executable='swarm_show',
            name='swarm_show',
            output='screen',
            parameters=[params, {'use_sim_time': use_sim_time}],
        ),
    ])
