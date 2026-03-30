import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_dir = get_package_share_directory('q1_crazyflie')
    default_params = os.path.join(pkg_dir, 'config', 'crazyflie_params.yaml')

    return LaunchDescription([
        DeclareLaunchArgument(
            'params_file',
            default_value=default_params,
            description='파라미터 YAML 파일 경로'),

        Node(
            package='q1_crazyflie',
            executable='crazyflie_driver',
            name='crazyflie_driver',
            parameters=[LaunchConfiguration('params_file')],
            output='screen',
        ),
    ])
