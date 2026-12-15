"""Full map-free navigation stack in simulation.

Starts Gazebo + robot (auto_robot_modelling), localization (wheel odometry,
IMU processing and the EKF from auto_robot_localization), perception (lane and
obstacle detection) and the driving mode from auto_robot_navigation:

* mode:=camera (default): the camera lane follower steers from /lane/offset
  and /lane/heading_error and publishes /cmd_vel itself. No Nav2.
* mode:=nav2: Nav2 + the lane mission (odometry goals on the lane centre).

    ros2 launch auto_robot_bringup sim_navigation.launch.py task:=2
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, GroupAction,
                            IncludeLaunchDescription, TimerAction)
from launch.conditions import IfCondition, LaunchConfigurationEquals
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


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
    localization = include('auto_robot_localization', 'localization.launch.py',
                           {'ekf_backend': LaunchConfiguration('ekf_backend'),
                            **sim_time})
    # Obstacle trigger for the lane change: detect at 1.5 m, clear again
    # beyond 1.6 m (hysteresis 0.1 m), inside the ToF's 2 m range.
    perception = [
        Node(package='auto_robot_perception', executable='lane_detection',
             name='lane_detection', output='screen',
             parameters=[{'use_sim_time': True}]),
        Node(package='auto_robot_perception', executable='obstacle_detection',
             name='obstacle_detection', output='screen',
             parameters=[{'use_sim_time': True,
                          'trigger_distance': 1.5,
                          'hysteresis': 0.10}]),
    ]
    nav = include('auto_robot_navigation', 'navigation.launch.py', sim_time)
    rviz = include('auto_robot_navigation', 'rviz.launch.py', sim_time)
    mission = include('auto_robot_navigation', 'lane_mission.launch.py',
                      {'task': task, **sim_time})
    follower = include('auto_robot_navigation', 'lane_follower.launch.py',
                       {'task': task, **sim_time})
    camera_mode = LaunchConfigurationEquals('mode', 'camera')
    nav2_mode = LaunchConfigurationEquals('mode', 'nav2')
    nav2_mission = IfCondition(PythonExpression([
        "'", LaunchConfiguration('mode'), "' == 'nav2' and '",
        LaunchConfiguration('start_mission'), "' == 'true'"]))

    return LaunchDescription([
        DeclareLaunchArgument('task', default_value='2',
                              description='1=lane following, 2=lane switching'),
        DeclareLaunchArgument('mode', default_value='camera',
                              description="'camera' = camera lane follower, "
                                          "'nav2' = Nav2 + lane mission"),
        DeclareLaunchArgument('ekf_backend', default_value='custom',
                              description="'custom' or 'robot_localization'"),
        DeclareLaunchArgument('rviz', default_value='true',
                              description='Open RViz with costmaps and planned path'),
        DeclareLaunchArgument('start_mission', default_value='true',
                              description='mode:=nav2 only. false = Nav2 without the lane mission '
                                          '(send goals from RViz)'),
        sim,
        localization,
        *perception,
        # The robot is spawned ~5 s after Gazebo starts; give it time to settle.
        TimerAction(period=8.0, actions=[nav], condition=nav2_mode),
        TimerAction(period=8.0, actions=[rviz],
                    condition=IfCondition(LaunchConfiguration('rviz'))),
        TimerAction(period=12.0, actions=[mission], condition=nav2_mission),
        TimerAction(period=10.0, actions=[follower], condition=camera_mode),
    ])
