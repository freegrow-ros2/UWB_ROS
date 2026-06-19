"""[DEPRECATED in gz Harmonic] TurtleBot3 + UWB sim 시나리오.

Gazebo Classic용으로 작성된 원본은 turtlebot3_gazebo SDF에 의존.
gz Harmonic 으로 마이그레이션 후 TB3 공식 SDF가 없어, 일단 q1_uwb_world와
동일한 시나리오를 띄우는 alias로 동작합니다.

차후 작업: 별도 turtlebot3_burger SDF (gz Harmonic plugin 사용) 작성.

사용:
  ros2 launch q1_uwb_sim turtlebot3_uwb_world.launch.py
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, LogInfo
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    pkg = get_package_share_directory('q1_uwb_sim')
    return LaunchDescription([
        LogInfo(msg=(
            '\n[turtlebot3_uwb_world] gz Harmonic에서는 q1_uwb_world와 동일하게 '
            '동작합니다. TB3 정확한 모델이 필요하면 별도 SDF 작성 필요.\n')),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg, 'launch', 'q1_uwb_world.launch.py'))),
    ])
