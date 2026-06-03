import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'q1_isaac_sim'


def files(pattern):
    """glob, but only regular files — data_files cannot copy directories
    (e.g. a stray scripts/__pycache__)."""
    return [p for p in glob(pattern) if os.path.isfile(p)]

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'scripts'), files('scripts/*')),
        (os.path.join('share', package_name, 'launch'), files('launch/*.py')),
        (os.path.join('share', package_name, 'usd'), files('usd/*.usda')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='user',
    maintainer_email='roboticsmaster@naver.com',
    description='Isaac Sim 4.5 port target for the GrowSpace UWB Q1 stack.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            # ROS2 node (rclpy + onnxruntime; does NOT import Isaac Lab).
            'rl_inference = q1_isaac_sim.rl_inference_node:main',
        ],
    },
)
