"""Start map-free Nav2 (no map_server, no AMCL) in the odom frame.

Only the servers this project needs are started: controller, planner,
behaviors and the BT navigator, managed by one lifecycle manager. The
odom -> base_link TF must come from the EKF (auto_robot_localization).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

NAV2_NODES = [
    ('nav2_controller', 'controller_server'),
    ('nav2_planner', 'planner_server'),
    ('nav2_behaviors', 'behavior_server'),
    ('nav2_bt_navigator', 'bt_navigator'),
]


def generate_launch_description():
    pkg = get_package_share_directory('auto_robot_navigation')
    use_sim_time = LaunchConfiguration('use_sim_time')
    params_file = LaunchConfiguration('nav2_params_file')
    params = [params_file, {'use_sim_time': use_sim_time}]

    # Our own copies of the behaviour trees (start: Nav2 Jazzy defaults).
    bt_dir = os.path.join(pkg, 'behavior_trees')
    bt_params = {
        'default_nav_to_pose_bt_xml': os.path.join(
            bt_dir, 'navigate_to_pose_w_replanning_and_recovery.xml'),
        'default_nav_through_poses_bt_xml': os.path.join(
            bt_dir, 'navigate_through_poses_w_replanning_and_recovery.xml'),
    }

    nodes = [
        Node(package=package, executable=name, name=name, output='screen',
             parameters=params + ([bt_params] if name == 'bt_navigator' else []))
        for package, name in NAV2_NODES
    ]
    lifecycle = Node(
        package='nav2_lifecycle_manager', executable='lifecycle_manager',
        name='lifecycle_manager_navigation', output='screen',
        parameters=[{'use_sim_time': use_sim_time,
                     'autostart': True,
                     'node_names': [name for _, name in NAV2_NODES]}])

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument(
            'nav2_params_file',
            default_value=os.path.join(pkg, 'config', 'nav2_params.yaml')),
        Node(package='auto_robot_navigation', executable='scan_frame_relay',
             name='scan_frame_relay', output='screen',
             parameters=[{'use_sim_time': use_sim_time}]),
        *nodes,
        lifecycle,
    ])
