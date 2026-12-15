"""Start the camera lane follower (publishes /cmd_vel directly)."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('task', default_value='2',
                              description='1=lane following, 2=lane switching'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        Node(
            package='auto_robot_navigation',
            executable='lane_follower',
            name='lane_follower',
            output='screen',
            parameters=[{
                'task': ParameterValue(LaunchConfiguration('task'), value_type=int),
                'use_sim_time': LaunchConfiguration('use_sim_time'),
            }],
        ),
    ])
