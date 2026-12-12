from glob import glob
import os
from setuptools import find_packages, setup

package_name = 'auto_robot_localization'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='auto_robot_team',
    maintainer_email='wmm2helmy@gmail.com',
    description='Wheel odometry, IMU conditioning, and EKF sensor fusion for auto_robot',
    license='MIT',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'wheel_odometry_node = auto_robot_localization.wheel_odometry_node:main',
            'imu_processor_node = auto_robot_localization.imu_processor_node:main',
            'ekf_localization_node = auto_robot_localization.ekf_localization_node:main',
            'distance_tracker_node = auto_robot_localization.distance_tracker_node:main',
            'localization_evaluator_node = auto_robot_localization.localization_evaluator_node:main',
        ],
    },
)
