"""5대 군집비행 + Gazebo Harmonic 시각화 — 통합 런치.

drone_gazebo_world.launch.py + swarm_show.launch.py 를 한 번에.
swarm_show는 crazyflie_sim 구독 준비를 위해 8초 지연 후 시작.

사용:
  ros2 launch q1_uwb_sim swarm_gazebo.launch.py
  ros2 launch q1_uwb_sim swarm_gazebo.launch.py headless:=true
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, IncludeLaunchDescription, TimerAction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    pkg = get_package_share_directory('q1_uwb_sim')

    return LaunchDescription([
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg, 'launch', 'drone_gazebo_world.launch.py')),
            launch_arguments=[
                ('headless', LaunchConfiguration('headless')),
                ('use_sim_time', LaunchConfiguration('use_sim_time')),
            ],
        ),

        # crazyflie_sim 구독 셋업이 끝난 다음에 swarm_show 시작.
        # drone_gazebo_world 안에서 crazyflie_sim은 t≈5s에 시작 → +3s 마진.
        TimerAction(period=8.0, actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(pkg, 'launch', 'swarm_show.launch.py')),
                launch_arguments=[
                    ('use_sim_time', LaunchConfiguration('use_sim_time')),
                ],
            ),
        ]),
    ])
