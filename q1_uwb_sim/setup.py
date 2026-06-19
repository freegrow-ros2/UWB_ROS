import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'q1_uwb_sim'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'urdf'), glob('urdf/*.urdf')),
        (os.path.join('share', package_name, 'worlds'), glob('worlds/*.world')),
        (os.path.join('share', package_name, 'models', 'q1_uwb_robot'),
         ['models/q1_uwb_robot/model.config',
          'models/q1_uwb_robot/q1_uwb_robot.sdf']),
        (os.path.join('share', package_name, 'models', 'crazyflie'),
         ['models/crazyflie/model.config',
          'models/crazyflie/crazyflie.sdf']),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools', 'numpy'],
    zip_safe=True,
    maintainer='user',
    maintainer_email='roboticsmaster@naver.com',
    description='Gazebo simulation for GrowSpace UWB Creator Kit Q1',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'uwb_sim = q1_uwb_sim.uwb_sim_node:main',
            'odom_uwb_compare = q1_uwb_sim.odom_uwb_compare_node:main',
            'follow_me = q1_uwb_sim.follow_me_node:main',
            'target_tag_sim = q1_uwb_sim.target_tag_sim_node:main',
            'geofence = q1_uwb_sim.geofence_node:main',
            # Drone (Crazyflie) simulation
            'crazyflie_sim = q1_uwb_sim.crazyflie_sim_node:main',
            'uwb_drone_sim = q1_uwb_sim.uwb_drone_sim_node:main',
            'waypoint_mission = q1_uwb_sim.waypoint_mission_node:main',
            'drone_follow_me = q1_uwb_sim.drone_follow_me_node:main',
            'swarm_show = q1_uwb_sim.swarm_show_node:main',
            'ekf_estimator = q1_uwb_sim.ekf_estimator_node:main',
            'drone_hover_test = q1_uwb_sim.drone_hover_test_node:main',
            'parallel_tune = q1_uwb_sim.parallel_tune_node:main',
            # Real drone bridge
            'crazyflie_bridge = q1_uwb_sim.crazyflie_bridge_node:main',
            'agv_geofence = q1_uwb_sim.agv_geofence_node:main',
            # gz Harmonic pose sync (Python 시뮬 → Gazebo 모델 텔레포트)
            'gz_pose_sync = q1_uwb_sim.gz_pose_sync_node:main',
            # gz Harmonic spawn + pose sync 통합 (ros_gz_sim create 우회)
            'gz_spawner = q1_uwb_sim.gz_spawner_node:main',
        ],
    },
)
