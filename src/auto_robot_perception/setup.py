from setuptools import find_packages, setup

package_name = 'auto_robot_perception'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='well',
    maintainer_email='wmm2helmy@gmail.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'lane_detection = auto_robot_perception.lane_detection_node:main',
            'obstacle_detection = auto_robot_perception.obstacle_detection_node:main',
        ],
    },
)
