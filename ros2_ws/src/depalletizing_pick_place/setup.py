
"""Setup configuration for the depalletizing_pick_place ROS 2 package."""

import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'depalletizing_pick_place'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (
            os.path.join('share', package_name, 'launch'),
            glob('launch/*.launch.py'),
        ),
        (
            os.path.join('share', package_name, 'config'),
            glob('config/*.yaml') + glob('config/*.rviz'),
        ),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='robotics',
    maintainer_email='robotics@todo.todo',
    description='Pick and place operations for the depalletizing robot',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'depalletizing_node = depalletizing_pick_place.main_node:main',
            'fake_ptp_action_server = '
            'depalletizing_pick_place.simulation.fake_ptp_action_server:main',
            'fake_gripper_service = '
            'depalletizing_pick_place.simulation.fake_gripper_service:main',
            'm2_lab_test = depalletizing_pick_place.tools.m2_lab_test:main',
            'm3_lab_test = depalletizing_pick_place.tools.m3_lab_test:main',
            'calibrate_homography = '
            'depalletizing_pick_place.tools.calibrate_homography:main',
            'simulated_camera = depalletizing_pick_place.camera.simulated_camera:main',
            'camera_visualization = depalletizing_pick_place.visualization.camera_visualization:main',
            'scene_visualization = depalletizing_pick_place.visualization.scene_visualization:main',
        ],
    },
)
