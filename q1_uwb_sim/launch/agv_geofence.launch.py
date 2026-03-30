"""
Launch AGV Geofence demo.

Requires turtlebot3_uwb_world.launch.py to be running (Gazebo + UWB sim).
Starts geofence node + RViz2 visualization.

Drive the robot with:
  ros2 run teleop_twist_keyboard teleop_twist_keyboard \\
      --ros-args -r cmd_vel:=cmd_vel_input
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('q1_uwb_sim')
    params = os.path.join(pkg, 'config', 'agv_geofence_zones.yaml')
    rviz_cfg = os.path.join(pkg, 'rviz', 'agv_geofence.rviz')
    use_sim_time = LaunchConfiguration('use_sim_time', default='true')

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),

        # AGV Geofence node
        Node(
            package='q1_uwb_sim',
            executable='agv_geofence',
            name='geofence_node',
            output='screen',
            parameters=[params, {'use_sim_time': use_sim_time}],
        ),

        # RViz2
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            output='screen',
            arguments=['-d', rviz_cfg],
            parameters=[{'use_sim_time': use_sim_time}],
        ),
    ])
