from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'auto_robot_navigation'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'behavior_trees'), glob('behavior_trees/*.xml')),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='well',
    maintainer_email='wmm2helmy@gmail.com',
    description='Map-free Nav2 navigation and lane mission for the MCT443 robot',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'lane_mission = auto_robot_navigation.lane_mission:main',
            'lane_follower = auto_robot_navigation.lane_follower:main',
            'scan_frame_relay = auto_robot_navigation.scan_frame_relay:main',
        ],
    },
)
