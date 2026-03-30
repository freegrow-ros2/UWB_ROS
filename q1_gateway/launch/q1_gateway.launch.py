import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_dir = get_package_share_directory('q1_gateway')
    default_params = os.path.join(pkg_dir, 'config', 'params.yaml')

    return LaunchDescription([
        DeclareLaunchArgument(
            'params_file',
            default_value=default_params,
            description='Path to the ROS2 parameters file',
        ),
        DeclareLaunchArgument(
            'mqtt_broker_ip',
            default_value='',
            description='Override MQTT broker IP address',
        ),
        Node(
            package='q1_gateway',
            executable='mqtt_bridge',
            name='q1_mqtt_bridge',
            output='screen',
            parameters=[LaunchConfiguration('params_file')],
        ),
    ])
