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

    return LaunchDescription([
        DeclareLaunchArgument('x_pose', default_value='0.0',
                              description='Robot initial X position'),
        DeclareLaunchArgument('y_pose', default_value='0.0',
                              description='Robot initial Y position'),

        Node(
            package='gazebo_ros',
            executable='spawn_entity.py',
            arguments=[
                '-entity', 'q1_uwb_robot',
                '-file', sdf_path,
                '-x', x_pose,
                '-y', y_pose,
                '-z', '0.0',
            ],
            output='screen',
        ),
    ])
