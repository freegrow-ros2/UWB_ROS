from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'q1_crazyflie'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools', 'cflib'],
    zip_safe=True,
    maintainer='seongmin',
    maintainer_email='seongmin@todo.todo',
    description='Crazyflie 2.x hardware driver via Crazyradio PA for ROS2',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'crazyflie_driver = q1_crazyflie.crazyflie_driver_node:main',
            'crazyflie_scan = q1_crazyflie.scan_node:main',
            'uwb_extpos = q1_crazyflie.uwb_extpos_node:main',
            'tag_extpos = q1_crazyflie.tag_extpos_node:main',
            'drone_follow_me = q1_crazyflie.drone_follow_me_node:main',
            'swarm_controller = q1_crazyflie.swarm_controller_node:main',
            'swarm_hover_demo = q1_crazyflie.swarm_hover_demo_node:main',
            'pos_to_twist = q1_crazyflie.pos_to_twist_node:main',
        ],
    },
)
