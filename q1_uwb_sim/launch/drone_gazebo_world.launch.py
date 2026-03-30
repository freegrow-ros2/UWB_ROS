"""
Launch: Crazyflie drone swarm + UWB simulation with Gazebo 3D visualization.

Starts:
  - Gazebo server + client  (10m x 8m x 4m drone room with UWB anchors)
  - crazyflie_sim           (drone dynamics + auto-spawn models in Gazebo)
  - uwb_drone_sim           (multi-drone UWB ranging simulation)
  - rviz2                   (MarkerArray + TF visualization)

The drones are spawned inside Gazebo automatically and their positions
are synced via the SetEntityState service.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, SetEnvironmentVariable,
                            IncludeLaunchDescription, ExecuteProcess)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('q1_uwb_sim')
    pkg_gazebo_ros = get_package_share_directory('gazebo_ros')

    params = os.path.join(pkg, 'config', 'drone_sim_params.yaml')
    world_file = os.path.join(pkg, 'worlds', 'q1_uwb_drone_room.world')
    rviz_cfg = os.path.join(pkg, 'rviz', 'drone_sim.rviz')

    # Gazebo model path (includes crazyflie and q1_uwb_robot)
    gazebo_model_path = os.path.join(pkg, 'models')
    if 'GAZEBO_MODEL_PATH' in os.environ:
        gazebo_model_path += os.pathsep + os.environ['GAZEBO_MODEL_PATH']

    # Drone nodes use wall clock (own dynamics, not Gazebo physics).
    # Gazebo is used only for 3D room visualisation + drone model rendering.
    use_sim_time = LaunchConfiguration('use_sim_time', default='false')

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),

        SetEnvironmentVariable(
            name='GAZEBO_MODEL_PATH', value=gazebo_model_path),

        # Gazebo server
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg_gazebo_ros, 'launch', 'gzserver.launch.py')),
            launch_arguments={'world': world_file}.items()),

        # Gazebo client (GUI)
        ExecuteProcess(
            cmd=['gzclient', '--verbose'],
            output='screen'),

        # Crazyflie dynamics simulator (with Gazebo model spawning)
        Node(
            package='q1_uwb_sim',
            executable='crazyflie_sim',
            name='crazyflie_sim',
            output='screen',
            parameters=[params, {
                'use_sim_time': use_sim_time,
                'use_gazebo': True,
            }],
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
