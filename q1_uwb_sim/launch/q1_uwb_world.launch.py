"""Launch q1_uwb_robot in Gazebo Harmonic + UWB simulation.

ROS2 Humble + gz-sim 8 (Harmonic). Replaces the previous Gazebo Classic
gazebo_ros launch with ros_gz_sim + ros_gz_bridge.

Brings up:
  - gz sim server + GUI    (q1_uwb_room.world)
  - Robot model spawn      (custom q1_uwb_robot SDF)
  - ros_gz_bridge          (cmd_vel, odom, tf, joint_states, /clock)
  - robot_state_publisher  (URDF → TF for visuals & RViz)
  - q1_uwb_sim node        (drop-in replacement for serial_tag_node)

사용:
  ros2 launch q1_uwb_sim q1_uwb_world.launch.py
  ros2 launch q1_uwb_sim q1_uwb_world.launch.py headless:=true x_pose:=1.0
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('q1_uwb_sim')
    pkg_ros_gz = get_package_share_directory('ros_gz_sim')

    world_file = os.path.join(pkg, 'worlds', 'q1_uwb_room.world')
    sdf_path = os.path.join(pkg, 'models', 'q1_uwb_robot', 'q1_uwb_robot.sdf')
    bridge_yaml = os.path.join(pkg, 'config', 'turtlebot_bridge.yaml')
    params_file = os.path.join(pkg, 'config', 'uwb_sim_params.yaml')
    urdf_file = os.path.join(pkg, 'urdf', 'q1_uwb_robot.urdf')

    use_sim_time = LaunchConfiguration('use_sim_time', default='true')
    # 기본 spawn = 박스 중앙 = (0, 0) (center-origin)
    x_pose = LaunchConfiguration('x_pose', default='0.0')
    y_pose = LaunchConfiguration('y_pose', default='0.0')
    headless = LaunchConfiguration('headless', default='false')

    # gz가 SDF의 <include><uri>...</uri></include> 같은 모델을 찾을 수 있도록
    set_resource_path = SetEnvironmentVariable(
        name='GZ_SIM_RESOURCE_PATH',
        value=os.path.join(pkg, 'models')
              + ':' + os.environ.get('GZ_SIM_RESOURCE_PATH', ''))

    # robot_state_publisher용 URDF
    with open(urdf_file, 'r') as f:
        robot_desc = f.read()

    # headless=true면 server-only (-s), 아니면 GUI 포함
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
        parameters=[{
            'config_file': bridge_yaml,
            'use_sim_time': use_sim_time,
        }],
    )

    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        name='spawn_q1_uwb_robot',
        output='screen',
        arguments=[
            '-world', 'q1_uwb_room',
            '-file', sdf_path,
            '-name', 'q1_uwb_robot',
            '-x', x_pose,
            '-y', y_pose,
            '-z', '0.05',
        ],
    )

    rsp = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'robot_description': robot_desc,
        }],
    )

    uwb_sim_node = Node(
        package='q1_uwb_sim',
        executable='uwb_sim',
        name='q1_uwb_sim',
        output='screen',
        parameters=[params_file, {'use_sim_time': use_sim_time}],
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('x_pose', default_value='0.0',
                              description='Robot initial X (m, 박스 중앙=원점)'),
        DeclareLaunchArgument('y_pose', default_value='0.0',
                              description='Robot initial Y (m, 박스 중앙=원점)'),
        DeclareLaunchArgument('headless', default_value='false',
                              description='gz server-only (no GUI) when true'),
        set_resource_path,
        gz_sim,
        bridge,
        spawn_robot,
        rsp,
        uwb_sim_node,
    ])
