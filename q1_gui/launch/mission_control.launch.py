"""Mission Control GUI 실행.

구성:
  1. q1_gui mission_control   — PyQt 통합 운용 창 (환경/연결/모드/조종/설정/앵커)
        RViz(3D 뷰)는 GUI 가 직접 관리한다(환경별 자동 표시/숨김). 따라서 이
        런치는 RViz 를 띄우지 않는다 — 환경 탭의 "RViz 열기/닫기" 또는 환경
        시작 시 자동 동작으로 제어된다.
  2. (선택) static_transform_publisher world->odom (identity)
        드라이버 TF 는 odom 프레임, 마커/앵커는 world 프레임이라 단일 뷰 정렬용.
        실기에서 UWB 캘리브레이션이 이 변환을 대체하면 publish_world_odom_tf:=false.
  3. (선택) q1_gateway click_bridge — RViz 클릭-투-고 (별도 터미널 stdin 필요)

드라이버(crazyflie_driver)는 이 런치에 포함하지 않는다(환경 탭에서 실행).

사용:
  ros2 launch q1_gui mission_control.launch.py
  ros2 launch q1_gui mission_control.launch.py cf_names:="['cf1']"
  ros2 launch q1_gui mission_control.launch.py publish_world_odom_tf:=false
  ros2 launch q1_gui mission_control.launch.py click_bridge:=true
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    cf_names = LaunchConfiguration('cf_names')
    publish_tf = LaunchConfiguration('publish_world_odom_tf')
    click_bridge = LaunchConfiguration('click_bridge')

    return LaunchDescription([
        DeclareLaunchArgument('cf_names', default_value="['cf1', 'cf2', 'cf3', 'cf4']"),
        DeclareLaunchArgument('publish_world_odom_tf', default_value='true'),
        DeclareLaunchArgument('click_bridge', default_value='false'),
        DeclareLaunchArgument('cmd_pos_topic', default_value='/cf1/cmd_pos'),

        Node(
            package='q1_gui',
            executable='mission_control',
            name='mission_control_gui',
            parameters=[{'cf_names': cf_names}],
            output='screen',
        ),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='world_to_odom',
            arguments=['0', '0', '0', '0', '0', '0', 'world', 'odom'],
            condition=IfCondition(publish_tf),
        ),
        Node(
            package='q1_gateway',
            executable='click_bridge',
            name='click_bridge',
            parameters=[{
                'target_topic': LaunchConfiguration('cmd_pos_topic'),
                'prompt_altitude': True,
                'expected_frame': 'world',
            }],
            output='screen',
            condition=IfCondition(click_bridge),
        ),
    ])
