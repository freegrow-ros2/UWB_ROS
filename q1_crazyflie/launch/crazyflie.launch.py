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
        DeclareLaunchArgument(
            'auto_connect',
            default_value='true',
            description='true면 기동 시 자동 연결, false면 connect 서비스(GUI 연결 버튼) 대기'),

        Node(
            package='q1_crazyflie',
            executable='crazyflie_driver',
            name='crazyflie_driver',
            parameters=[
                LaunchConfiguration('params_file'),
                {'auto_connect': LaunchConfiguration('auto_connect')},
            ],
            output='screen',
        ),
    ])
