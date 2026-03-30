"""
Launch: Crazyflie drone swarm + UWB simulation.

Starts:
  - crazyflie_sim   : 5-drone dynamics simulator (publishes odom + TF + markers)
  - uwb_drone_sim   : multi-drone UWB ranging simulator (publishes q1/tags)
  - rviz2           : 3D visualization

No Gazebo physics required — drone dynamics are simulated in ROS2 nodes.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('q1_uwb_sim')
    params = os.path.join(pkg, 'config', 'drone_sim_params.yaml')
    rviz_cfg = os.path.join(pkg, 'rviz', 'drone_sim.rviz')

    use_sim_time = LaunchConfiguration('use_sim_time', default='false')

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),

        # Crazyflie dynamics simulator
        Node(
            package='q1_uwb_sim',
            executable='crazyflie_sim',
            name='crazyflie_sim',
            output='screen',
            parameters=[params, {'use_sim_time': use_sim_time}],
        ),

        # UWB ranging simulator for drones
        Node(
            package='q1_uwb_sim',
            executable='uwb_drone_sim',
            name='uwb_drone_sim',
            output='screen',
            parameters=[params, {'use_sim_time': use_sim_time}],
        ),

        # RViz2
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', rviz_cfg],
            output='screen',
        ),
    ])
