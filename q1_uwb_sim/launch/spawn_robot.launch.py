"""Spawn q1_uwb_robot SDF into a running gz Harmonic instance.

Used by q1_uwb_world.launch.py and any external scenario that needs
the robot model (예: 통합 시나리오).
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    sdf_path = os.path.join(
        get_package_share_directory('q1_uwb_sim'),
        'models', 'q1_uwb_robot', 'q1_uwb_robot.sdf')

    x_pose = LaunchConfiguration('x_pose', default='0.0')
    y_pose = LaunchConfiguration('y_pose', default='0.0')
    world = LaunchConfiguration('world', default='q1_uwb_room')
    name = LaunchConfiguration('name', default='q1_uwb_robot')

    return LaunchDescription([
        DeclareLaunchArgument('x_pose', default_value='0.0'),
        DeclareLaunchArgument('y_pose', default_value='0.0'),
        DeclareLaunchArgument('world', default_value='q1_uwb_room'),
        DeclareLaunchArgument('name', default_value='q1_uwb_robot'),

        Node(
            package='ros_gz_sim',
            executable='create',
            name='spawn_robot',
            arguments=[
                '-world', world,
                '-file', sdf_path,
                '-name', name,
                '-x', x_pose,
                '-y', y_pose,
                '-z', '0.05',
            ],
            output='screen',
        ),
    ])
