import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, SetEnvironmentVariable, ExecuteProcess
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('q1_uwb_sim')
    launch_dir = os.path.join(pkg_share, 'launch')
    pkg_gazebo_ros = get_package_share_directory('gazebo_ros')

    # Gazebo model path
    gazebo_model_path = os.path.join(pkg_share, 'models')
    if 'GAZEBO_MODEL_PATH' in os.environ:
        gazebo_model_path += os.pathsep + os.environ['GAZEBO_MODEL_PATH']

    use_sim_time = LaunchConfiguration('use_sim_time', default='true')
    x_pose = LaunchConfiguration('x_pose', default='0.0')
    y_pose = LaunchConfiguration('y_pose', default='0.0')

    world_file = os.path.join(pkg_share, 'worlds', 'q1_uwb_room.world')
    params_file = os.path.join(pkg_share, 'config', 'uwb_sim_params.yaml')

    # --- Actions ---
    set_gazebo_model_path = SetEnvironmentVariable(
        name='GAZEBO_MODEL_PATH',
        value=gazebo_model_path)

    gzserver = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_gazebo_ros, 'launch', 'gzserver.launch.py')),
        launch_arguments={'world': world_file}.items())

    gzclient = ExecuteProcess(
        cmd=['gzclient', '--verbose'],
        output='screen')

    robot_state_publisher = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(launch_dir, 'robot_state_publisher.launch.py')),
        launch_arguments={'use_sim_time': use_sim_time}.items())

    spawn_robot = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(launch_dir, 'spawn_robot.launch.py')),
        launch_arguments={
            'x_pose': x_pose,
            'y_pose': y_pose}.items())

    uwb_sim_node = Node(
        package='q1_uwb_sim',
        executable='uwb_sim',
        name='q1_uwb_sim',
        output='screen',
        parameters=[params_file, {'use_sim_time': use_sim_time}],
    )

    ld = LaunchDescription()
    ld.add_action(set_gazebo_model_path)
    ld.add_action(gzserver)
    ld.add_action(gzclient)
    ld.add_action(robot_state_publisher)
    ld.add_action(spawn_robot)
    ld.add_action(uwb_sim_node)
    return ld
