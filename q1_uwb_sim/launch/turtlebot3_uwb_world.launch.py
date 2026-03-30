"""
Launch UWB simulation with TurtleBot3 Burger in the UWB room.

Replaces the custom q1_uwb_robot with TurtleBot3 Burger.
TurtleBot3 publishes the same /odom and /cmd_vel topics,
so all UWB sim nodes work without modification.

Usage:
  export TURTLEBOT3_MODEL=burger
  ros2 launch q1_uwb_sim turtlebot3_uwb_world.launch.py
"""

import os

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    SetEnvironmentVariable,
    ExecuteProcess,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _find_tb3_gazebo_path():
    """Locate turtlebot3_gazebo models: installed package or source tree."""
    try:
        return get_package_share_directory('turtlebot3_gazebo')
    except Exception:
        pass
    # Search source tree — prefer directories that contain turtlebot3_common
    ws_src = os.path.join(os.path.expanduser('~'), 'ros2_ws', 'src')
    candidates = []
    for root, dirs, _files in os.walk(ws_src, topdown=True):
        if 'turtlebot3_gazebo' in dirs:
            candidate = os.path.join(root, 'turtlebot3_gazebo')
            if os.path.isdir(os.path.join(candidate, 'models')):
                candidates.append(candidate)
        if root.count(os.sep) - ws_src.count(os.sep) > 4:
            dirs.clear()
    # Prefer the one with turtlebot3_common meshes
    for c in candidates:
        if os.path.isdir(os.path.join(c, 'models', 'turtlebot3_common')):
            return c
    if candidates:
        return candidates[0]
    raise FileNotFoundError(
        'turtlebot3_gazebo not found. Install it or place source in ~/ros2_ws/src/')


def generate_launch_description():
    pkg_share = get_package_share_directory('q1_uwb_sim')
    pkg_gazebo_ros = get_package_share_directory('gazebo_ros')
    pkg_tb3_desc = get_package_share_directory('turtlebot3_description')

    # TurtleBot3 model (default: burger)
    tb3_model = os.environ.get('TURTLEBOT3_MODEL', 'burger')

    use_sim_time = LaunchConfiguration('use_sim_time', default='true')
    x_pose = LaunchConfiguration('x_pose', default='0.0')
    y_pose = LaunchConfiguration('y_pose', default='0.0')

    world_file = os.path.join(pkg_share, 'worlds', 'q1_uwb_room.world')
    params_file = os.path.join(pkg_share, 'config', 'uwb_sim_params.yaml')

    # --- URDF for robot_state_publisher (process xacro) ---
    urdf_file = os.path.join(
        pkg_tb3_desc, 'urdf', f'turtlebot3_{tb3_model}.urdf')
    robot_desc = xacro.process_file(
        urdf_file, mappings={'namespace': ''}).toxml()

    # --- SDF for Gazebo spawn ---
    pkg_tb3_gazebo = _find_tb3_gazebo_path()
    sdf_path = os.path.join(
        pkg_tb3_gazebo, 'models', f'turtlebot3_{tb3_model}', 'model.sdf')

    # --- GAZEBO_MODEL_PATH: include TB3 models for meshes ---
    model_paths = [os.path.join(pkg_share, 'models')]
    tb3_models_dir = os.path.join(pkg_tb3_gazebo, 'models')
    if os.path.isdir(tb3_models_dir):
        model_paths.append(tb3_models_dir)
    if 'GAZEBO_MODEL_PATH' in os.environ:
        model_paths.append(os.environ['GAZEBO_MODEL_PATH'])
    gazebo_model_path = os.pathsep.join(model_paths)

    # --- UWB z offset for TB3 burger (top of robot ~0.192m, tag on top) ---
    uwb_z_offset = 0.20

    # ── Actions ──────────────────────────────────────────────

    set_gazebo_model_path = SetEnvironmentVariable(
        name='GAZEBO_MODEL_PATH',
        value=gazebo_model_path)

    gzserver = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_gazebo_ros, 'launch', 'gzserver.launch.py')),
        launch_arguments={'world': world_file}.items())

    gzclient = ExecuteProcess(
        cmd=['gzclient', '--verbose'],
        output='screen',
        additional_env={'GAZEBO_MODEL_PATH': gazebo_model_path})

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'robot_description': robot_desc,
        }],
    )

    spawn_tb3 = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=[
            '-entity', f'turtlebot3_{tb3_model}',
            '-file', sdf_path,
            '-x', x_pose,
            '-y', y_pose,
            '-z', '0.01',
        ],
        output='screen',
    )

    uwb_sim_node = Node(
        package='q1_uwb_sim',
        executable='uwb_sim',
        name='q1_uwb_sim',
        output='screen',
        parameters=[
            params_file,
            {
                'use_sim_time': use_sim_time,
                'uwb_z_offset': uwb_z_offset,
            },
        ],
    )

    # ── Launch Description ───────────────────────────────────

    ld = LaunchDescription()

    ld.add_action(DeclareLaunchArgument(
        'use_sim_time', default_value='true'))
    ld.add_action(DeclareLaunchArgument(
        'x_pose', default_value='0.0',
        description='Robot initial X position'))
    ld.add_action(DeclareLaunchArgument(
        'y_pose', default_value='0.0',
        description='Robot initial Y position'))

    ld.add_action(set_gazebo_model_path)
    ld.add_action(gzserver)
    ld.add_action(gzclient)
    ld.add_action(robot_state_publisher)
    ld.add_action(spawn_tb3)
    ld.add_action(uwb_sim_node)

    return ld
