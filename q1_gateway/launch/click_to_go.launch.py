"""RViz를 click_to_go 프리셋으로 띄웁니다.

브리지 노드는 stdin 입력이 필요해서 별도 터미널에서 실행해야 합니다:

  # 드론 (클릭 → 고도 입력 → /cf1/cmd_pos)
  ros2 run q1_gateway click_bridge \
    --ros-args -p target_topic:=/cf1/cmd_pos -p prompt_altitude:=true

  # TurtleBot goto (클릭 → 즉시 /goal_pos)
  ros2 run q1_gateway click_bridge \
    --ros-args -p target_topic:=/goal_pos -p prompt_altitude:=false

  # follow_me 사람 좌표 수동 주입
  ros2 run q1_gateway click_bridge \
    --ros-args -p target_topic:=/follow_me/manual_target -p prompt_altitude:=false
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('q1_gateway')
    default_rviz = os.path.join(pkg, 'config', 'click_to_go.rviz')

    rviz_arg = DeclareLaunchArgument(
        'rviz_config', default_value=default_rviz,
        description='RViz 설정 파일')

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2_click_to_go',
        arguments=['-d', LaunchConfiguration('rviz_config')],
        output='screen',
    )

    return LaunchDescription([rviz_arg, rviz])
