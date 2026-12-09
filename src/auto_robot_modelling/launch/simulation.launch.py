#!/usr/bin/env python3
"""Use task:=1 (single lane) or task:=2 (lane switching)."""
from pathlib import Path
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, TimerAction, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def setup_sim(context, *args, **kwargs):
    task = LaunchConfiguration('task').perform(context)
    if task not in ('1', '2'):
        raise ValueError('task must be 1 or 2')
    pkg = Path(get_package_share_directory('auto_robot_modelling'))
    world = pkg / 'worlds' / f'task{task}_lanes.sdf'
    robot = pkg / 'urdf' / 'auto_robot.urdf'
    bridge = pkg / 'config' / 'bridge.yaml'
    gz_pkg = get_package_share_directory('ros_gz_sim')
    world_name = f'lane_task_{task}'
    # Explicitly start one Gazebo Sim instance. No stale project worlds.
    gz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(Path(gz_pkg) / 'launch' / 'gz_sim.launch.py')),
        launch_arguments={'gz_args': f'-r -v 2 {world}', 'on_exit_shutdown': 'true'}.items()
    )
    desc = Node(package='robot_state_publisher', executable='robot_state_publisher',
                name='robot_state_publisher', output='screen',
                parameters=[{'robot_description': robot.read_text(), 'use_sim_time': True}])
    bridge_node = Node(package='ros_gz_bridge', executable='parameter_bridge',
                       name='parameter_bridge', output='screen',
                       parameters=[{'config_file': str(bridge), 'use_sim_time': True}])
    # ROS Gazebo's create tool waits for worlds; explicit -world avoids guessing wrong names.
    spawn = Node(package='ros_gz_sim', executable='create', output='screen',
                 name='spawn_auto_robot',
                 arguments=['-world', world_name, '-name', 'auto_robot',
                            '-file', str(robot), '-x', '0.30',
                            '-y', '0.0' if task == '1' else '-0.20',
                            '-z', '0.085'])
    # Brief delay, plus spawn create will query world names before request.
    env = SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH',
          str(pkg.parent) + ':' + str(pkg) + ':' + os.environ.get('GZ_SIM_RESOURCE_PATH', ''))
    return [env, gz, desc, bridge_node, TimerAction(period=5.0, actions=[spawn])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('task', default_value='1', description='1=single lane, 2=two lanes + obstacles'),
        OpaqueFunction(function=setup_sim),
    ])
