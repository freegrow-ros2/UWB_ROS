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
        ],
    },
)
