"""Full map-free navigation stack in simulation.

Starts Gazebo + robot (auto_robot_modelling), the EKF (auto_robot_localization),
Nav2 and the lane mission (auto_robot_navigation).

    ros2 launch auto_robot_bringup sim_navigation.launch.py task:=2
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, GroupAction,
                            IncludeLaunchDescription, TimerAction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def include(package, launch_file, args):
    # GroupAction scopes launch arguments: without it, an argument declared in
    # one included file (e.g. a params file path) leaks into the next one.
    path = os.path.join(get_package_share_directory(package), 'launch', launch_file)
    return GroupAction([IncludeLaunchDescription(
        PythonLaunchDescriptionSource(path), launch_arguments=args.items())])


def generate_launch_description():
    task = LaunchConfiguration('task')
    sim_time = {'use_sim_time': 'true'}

    sim = include('auto_robot_modelling', 'simulation.launch.py', {'task': task})
    ekf = include('auto_robot_localization', 'ekf.launch.py', sim_time)
    nav = include('auto_robot_navigation', 'navigation.launch.py', sim_time)
    mission = include('auto_robot_navigation', 'lane_mission.launch.py',
                      {'task': task, **sim_time})

    return LaunchDescription([
        DeclareLaunchArgument('task', default_value='2',
                              description='1=lane following, 2=lane switching'),
        DeclareLaunchArgument('start_mission', default_value='true',
                              description='false = start Nav2 only and send goals from RViz'),
        sim,
        ekf,
        # The robot is spawned ~5 s after Gazebo starts; give it time to settle.
        TimerAction(period=8.0, actions=[nav]),
        TimerAction(period=12.0, actions=[mission],
                    condition=IfCondition(LaunchConfiguration('start_mission'))),
    ])
