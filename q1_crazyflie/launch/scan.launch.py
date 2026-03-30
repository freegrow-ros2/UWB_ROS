from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='q1_crazyflie',
            executable='crazyflie_scan',
            name='crazyflie_scan',
            output='screen',
        ),
    ])
