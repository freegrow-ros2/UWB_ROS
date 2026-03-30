"""
Launch Example 3: Geofencing.

Requires q1_uwb_world.launch.py to be running already (Gazebo + UWB sim).
Starts the geofence node that monitors robot position against defined zones.
Use teleop_twist_keyboard to drive into zones and observe stop / alert behaviour.
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('q1_uwb_sim')
    params = os.path.join(pkg, 'config', 'geofence_zones.yaml')
    use_sim_time = LaunchConfiguration('use_sim_time', default='true')

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),

        Node(
            package='q1_uwb_sim',
            executable='geofence',
            name='geofence_node',
            output='screen',
            parameters=[params, {'use_sim_time': use_sim_time}],
        ),
    ])
