import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'q1_gateway'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools', 'pyserial'],
    zip_safe=True,
    maintainer='user',
    maintainer_email='user@todo.todo',
    description='ROS2 serial driver for GrowSpace UWB Creator Kit Q1 Developer Tag',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'serial_tag = q1_gateway.serial_tag_node:main',
            'serial_listener = q1_gateway.serial_listener_node:main',
            'mqtt_bridge = q1_gateway.mqtt_bridge_node:main',
            'click_bridge = q1_gateway.click_to_cmdpos_bridge_node:main',
        ],
    },
)
