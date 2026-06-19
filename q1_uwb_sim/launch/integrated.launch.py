"""통합 시나리오 — TurtleBot + 드론 5대 같은 월드.

월드 q1_uwb_drone_room (4m 천장) 안에:
  - q1_uwb_robot 1대 (지면, diff_drive)
  - cf0..cf4 (드론, 자체 Python 동역학 + gz 위치 동기화)

ROS 구성:
  - ros_gz_bridge        : /clock /cmd_vel /odom /tf /joint_states
  - robot_state_publisher: 로봇 URDF
  - q1_uwb_sim (uwb_sim) : 지면 로봇용 → q1/tag/{pose,point,full}
  - crazyflie_sim        : 5대 드론 동역학 → /cfN/odom + /cfN/imu
  - gz_spawner           : 드론 5대 스폰 + /cfN/odom→gz set_pose 동기화
  - uwb_drone_sim        : 드론 UWB 측정 → q1/tags (TagArray) + q1/drone/*

사용:
  ros2 launch q1_uwb_sim integrated.launch.py
  ros2 launch q1_uwb_sim integrated.launch.py headless:=true
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable,
    ExecuteProcess, TimerAction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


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
    robot_sdf = os.path.join(pkg, 'models', 'q1_uwb_robot', 'q1_uwb_robot.sdf')
    bridge_yaml = os.path.join(pkg, 'config', 'integrated_bridge.yaml')
    drone_params = os.path.join(pkg, 'config', 'drone_sim_params.yaml')
    uwb_params = os.path.join(pkg, 'config', 'uwb_sim_params.yaml')
    urdf_file = os.path.join(pkg, 'urdf', 'q1_uwb_robot.urdf')
    rviz_cfg = os.path.join(pkg, 'rviz', 'drone_sim.rviz')

    use_sim_time = LaunchConfiguration('use_sim_time', default='false')
    headless = LaunchConfiguration('headless', default='false')

    set_resource_path = SetEnvironmentVariable(
        name='GZ_SIM_RESOURCE_PATH',
        value=os.path.join(pkg, 'models')
              + ':' + os.environ.get('GZ_SIM_RESOURCE_PATH', ''))

    with open(urdf_file, 'r') as f:
        robot_desc = f.read()

    gz_args = PythonExpression([
        "'-s -r -v 3 ' if '", headless, "' == 'true' else '-r -v 3 '"
    ])
    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_ros_gz, 'launch', 'gz_sim.launch.py')),
        launch_arguments=[('gz_args', [gz_args, world_file])])

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='gz_bridge',
        output='screen',
        parameters=[{'config_file': bridge_yaml,
                     'use_sim_time': use_sim_time}],
    )

    # 지면 로봇 spawn — 박스 안 (0, +1.5)에 배치 (드론 라인 y=-2.0 과 분리)
    robot_spawn_req = (
        f'sdf_filename: "{robot_sdf}", '
        f'name: "q1_uwb_robot", '
        f'pose: {{ position: {{ x: 0.0, y: 1.5, z: 0.05 }} }}'
    )
    robot_spawn = ExecuteProcess(
        cmd=['gz', 'service',
             '-s', '/world/q1_uwb_drone_room/create',
             '--reqtype', 'gz.msgs.EntityFactory',
             '--reptype', 'gz.msgs.Boolean',
             '--timeout', '5000',
             '--req', robot_spawn_req],
        output='screen',
    )

    # 드론 5대 spawn + 위치 sync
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
            'spawn_delay_s': 3.5,  # robot spawn 후
            'set_pose_after_spawn': True,
            'rate_limit_hz': 50.0,
        }],
    )

    rsp = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time,
                     'robot_description': robot_desc}],
    )

    uwb_robot_sim = Node(
        package='q1_uwb_sim',
        executable='uwb_sim',
        name='q1_uwb_sim',
        output='screen',
        parameters=[uwb_params, {'use_sim_time': use_sim_time}],
    )

    crazyflie_sim = Node(
        package='q1_uwb_sim',
        executable='crazyflie_sim',
        name='crazyflie_sim',
        output='screen',
        parameters=[drone_params, {'use_sim_time': use_sim_time}],
    )

    uwb_drone_sim = Node(
        package='q1_uwb_sim',
        executable='uwb_drone_sim',
        name='uwb_drone_sim',
        output='screen',
        parameters=[drone_params, {'use_sim_time': use_sim_time}],
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_cfg],
        output='screen',
    )

    return LaunchDescription([
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),

        set_resource_path,
        gz_sim,
        bridge,
        # robot spawn은 3초 대기 후 (gz 부팅), 드론은 gz_spawner가 3.5초 대기
        TimerAction(period=3.0, actions=[robot_spawn]),
        gz_spawner,
        rsp,
        # 시뮬 노드들은 spawn 끝난 후
        TimerAction(period=6.0, actions=[
            uwb_robot_sim, crazyflie_sim, uwb_drone_sim,
        ]),
        rviz,
    ])
