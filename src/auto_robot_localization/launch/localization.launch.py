#!/usr/bin/env python3
"""
Standalone Localization Launch File (Simulation or Real ESP32 Hardware).

Arguments:
  use_sim_time := true | false             (default: true)
  ekf_backend  := custom | robot_localization (default: custom)
  publish_tf   := true | false             (default: true)
  imu_topic    := /imu                     (raw IMU input topic)
"""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _setup_localization(context, *args, **kwargs):
    use_sim_time = LaunchConfiguration('use_sim_time').perform(context).lower() == 'true'
    ekf_backend = LaunchConfiguration('ekf_backend').perform(context).lower()
    publish_tf = LaunchConfiguration('publish_tf').perform(context).lower() == 'true'
    imu_in = LaunchConfiguration('imu_topic').perform(context)

    if ekf_backend not in ('custom', 'robot_localization'):
        raise ValueError("ekf_backend must be 'custom' or 'robot_localization'")

    pkg_share = Path(get_package_share_directory('auto_robot_localization'))
    ekf_yaml = pkg_share / 'config' / 'ekf.yaml'

    nodes = [
        Node(
            package='auto_robot_localization',
            executable='wheel_odometry_node',
            name='wheel_odometry',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time}],
        ),
        Node(
            package='auto_robot_localization',
            executable='imu_processor_node',
            name='imu_processor',
            output='screen',
            parameters=[
                {
                    'use_sim_time': use_sim_time,
                    'input_topic': imu_in,
                    'output_topic': '/imu/data',
                }
            ],
        ),
    ]

    if ekf_backend == 'custom':
        nodes.append(
            Node(
                package='auto_robot_localization',
                executable='ekf_localization_node',
                name='ekf_localization',
                output='screen',
                parameters=[
                    {
                        'use_sim_time': use_sim_time,
                        'publish_tf': publish_tf,
                    }
                ],
            )
        )
    else:
        nodes.append(
            Node(
                package='robot_localization',
                executable='ekf_node',
                name='ekf_filter_node',
                output='screen',
                parameters=[
                    str(ekf_yaml),
                    {
                        'use_sim_time': use_sim_time,
                        'publish_tf': publish_tf,
                    },
                ],
            )
        )
        nodes.append(
            Node(
                package='auto_robot_localization',
                executable='distance_tracker_node',
                name='distance_tracker',
                output='screen',
                parameters=[{'use_sim_time': use_sim_time}],
            )
        )

    return nodes


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'use_sim_time',
                default_value='true',
                description='Use Gazebo /clock simulation time',
            ),
            DeclareLaunchArgument(
                'ekf_backend',
                default_value='custom',
                description="Sensor fusion backend: 'custom' or 'robot_localization'",
            ),
            DeclareLaunchArgument(
                'publish_tf',
                default_value='true',
                description='Broadcast odom -> base_link transform on /tf',
            ),
            DeclareLaunchArgument(
                'imu_topic',
                default_value='/imu',
                description='Raw IMU input topic (/imu in Gazebo)',
            ),
            OpaqueFunction(function=_setup_localization),
        ]
    )
