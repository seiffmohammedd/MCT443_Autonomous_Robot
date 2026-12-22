"""Open RViz with the live robot, the lane it sees, the ToF and the camera.

Run it on the robot itself, or on a laptop on the same network as the
robot (same ROS_DOMAIN_ID); it only listens to topics:

    ros2 launch auto_robot_navigation rviz.launch.py use_sim_time:=false
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    config = os.path.join(get_package_share_directory('auto_robot_navigation'),
                          'rviz', 'lane_follower.rviz')
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false',
                              description='true in simulation, false on the real robot'),
        Node(package='rviz2', executable='rviz2', name='rviz2_lane_follower',
             output='screen', arguments=['-d', config],
             parameters=[{'use_sim_time': ParameterValue(
                 LaunchConfiguration('use_sim_time'), value_type=bool)}]),
    ])
