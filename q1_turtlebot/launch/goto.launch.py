"""
UWB GoTo — 터틀봇 좌표 자동 이동.

사용:
  ros2 launch q1_turtlebot goto.launch.py
  ros2 launch q1_turtlebot goto.launch.py serial_port:=/dev/ttyUSB1

  # 목표 좌표 publish (UWB world)
  ros2 topic pub --once /goal_pos geometry_msgs/Point "{x: 3.0, y: 2.0}"

  # 상태 모니터링
  ros2 topic echo /goto/status
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('q1_turtlebot')
    config = os.path.join(pkg, 'config', 'goto.yaml')

    serial_port = LaunchConfiguration('serial_port', default='/dev/ttyUSB0')

    return LaunchDescription([
        DeclareLaunchArgument(
            'serial_port',
            default_value='/dev/ttyUSB0',
            description='UWB Listener USB serial port'),

        Node(package='q1_turtlebot', executable='goto',
             name='goto_node', output='screen',
             parameters=[config, {'serial_port': serial_port}]),
    ])
