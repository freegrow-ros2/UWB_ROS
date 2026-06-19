"""Crazyflie 군집 + UWB 시뮬 + Gazebo Harmonic 3D 시각화.

ROS2 Humble + gz-sim 8 (Harmonic). Classic Gazebo 의존 제거.

흐름:
  1. gz sim 으로 q1_uwb_drone_room.world 띄움 (앵커 + 룸)
  2. crazyflie SDF 인스턴스 5개 (cf0..cf4) 스폰 — 시각용, 정적
  3. crazyflie_sim 노드 — 자체 12-state 동역학으로 /cfN/odom 발행
  4. gz_pose_sync 노드 — /cfN/odom → gz /world/q1_uwb_drone_room/set_pose
     (Gazebo에서 드론들이 실제로 날아다니는 게 보임)
  5. uwb_drone_sim — 드론 위치 → q1/tags
  6. rviz2 — MarkerArray + TF
  7. (옵션) ros_gz_bridge — /clock 만 (드론은 wall clock 사용해도 OK)

사용:
  ros2 launch q1_uwb_sim drone_gazebo_world.launch.py
  ros2 launch q1_uwb_sim drone_gazebo_world.launch.py headless:=true
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable,
    GroupAction, ExecuteProcess, TimerAction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


# 드론 시작 위치 — center-origin 박스 (x∈[-3.22,+3.22], y∈[-3.145,+3.145]) 안.
# drone_sim_params.yaml의 start_x/start_y와 일치해야 함.
DRONE_START = [
    ('cf0', -2.0, -2.0),
    ('cf1', -1.0, -2.0),
    ('cf2',  0.0, -2.0),
    ('cf3',  1.0, -2.0),
    ('cf4',  2.0, -2.0),
]


def generate_launch_description():
    pkg = get_package_share_directory('q1_uwb_sim')
    pkg_ros_gz = get_package_share_directory('ros_gz_sim')

    world_file = os.path.join(pkg, 'worlds', 'q1_uwb_drone_room.world')
    cf_sdf = os.path.join(pkg, 'models', 'crazyflie', 'crazyflie.sdf')
    params = os.path.join(pkg, 'config', 'drone_sim_params.yaml')
    bridge_yaml = os.path.join(pkg, 'config', 'drone_bridge.yaml')
    rviz_cfg = os.path.join(pkg, 'rviz', 'drone_sim.rviz')

    # 드론은 자체 동역학 사용 → ROS time 그대로(=wall clock)가 자연스러움
    use_sim_time = LaunchConfiguration('use_sim_time', default='false')
    headless = LaunchConfiguration('headless', default='false')

    set_resource_path = SetEnvironmentVariable(
        name='GZ_SIM_RESOURCE_PATH',
        value=os.path.join(pkg, 'models')
              + ':' + os.environ.get('GZ_SIM_RESOURCE_PATH', ''))

    gz_args = PythonExpression([
        "'-s -r -v 3 ' if '", headless, "' == 'true' else '-r -v 3 '"
    ])
    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_ros_gz, 'launch', 'gz_sim.launch.py')),
        launch_arguments=[('gz_args', [gz_args, world_file])])

    # /clock 브리지 (옵션)
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='gz_bridge',
        output='screen',
        parameters=[{'config_file': bridge_yaml,
                     'use_sim_time': use_sim_time}],
    )

    # 드론 5대 spawn + 위치 동기화 — Python gz transport 사용 (ros_gz_sim create 우회).
    drone_specs = ';'.join(
        f'{n}:{x},{y}:0.05' for (n, x, y) in DRONE_START)
    gz_spawner = Node(
        package='q1_uwb_sim',
        executable='gz_spawner',
        name='gz_spawner',
        output='screen',
        parameters=[{
            'world_name': 'q1_uwb_drone_room',
            'sdf_path': cf_sdf,
            'drone_specs': drone_specs,
            'spawn_delay_s': 3.0,
            'set_pose_after_spawn': True,
            'rate_limit_hz': 50.0,
        }],
    )

    crazyflie_sim = Node(
        package='q1_uwb_sim',
        executable='crazyflie_sim',
        name='crazyflie_sim',
        output='screen',
        parameters=[params, {'use_sim_time': use_sim_time}],
    )

    uwb_drone_sim = Node(
        package='q1_uwb_sim',
        executable='uwb_drone_sim',
        name='uwb_drone_sim',
        output='screen',
        parameters=[params, {'use_sim_time': use_sim_time}],
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_cfg],
        output='screen',
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('headless', default_value='false'),
        set_resource_path,
        gz_sim,
        bridge,
        gz_spawner,  # 자체적으로 3초 대기 후 spawn하고, 끝나면 odom 구독으로 sync
        # 시뮬 노드들은 5초 후 시작 (spawn 완료 보장)
        TimerAction(period=5.0, actions=[crazyflie_sim, uwb_drone_sim]),
        rviz,
    ])
