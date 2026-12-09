"""Start the robot_localization EKF that publishes odom -> base_link."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('auto_robot_localization')
    use_sim_time = LaunchConfiguration('use_sim_time')
    params_file = LaunchConfiguration('ekf_params_file')

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument(
            'ekf_params_file',
            default_value=os.path.join(pkg, 'config', 'ekf.yaml')),
        Node(
            package='robot_localization',
            executable='ekf_node',
            name='ekf_filter_node',
            output='screen',
            parameters=[params_file, {'use_sim_time': use_sim_time}],
        ),
    ])
