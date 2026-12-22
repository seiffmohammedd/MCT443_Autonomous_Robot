"""Real robot (Raspberry Pi): localization, perception and the lane follower.

Same nodes as sim_navigation.launch.py, but on the wall clock
(use_sim_time false) and without Gazebo. The robot's own drivers must be
running too (see auto_robot_navigation/README.md, "Run on the real robot"):

    /cmd_vel       -> motors      (ESP32 / motor driver bridge)
    /joint_states  <- encoders    (ESP32 bridge, wheel joint names as in the URDF)
    /imu           <- IMU         (ESP32 bridge, or set imu_topic)
    /tof/scan      <- ToF sensor  (sensor_msgs/LaserScan)
    /camera/image_raw, /camera/camera_info <- camera
                   (camera:=v4l2 or camera:=libcamera starts a driver here)

It also starts robot_state_publisher (the URDF, so RViz can draw the robot
and its wheels turn with /joint_states) and RViz, which shows the robot
moving on odometry, the lane it believes it is in, the ToF scan and the
bird's-eye view. On a headless Pi use rviz:=false and open RViz on a laptop:
``ros2 launch auto_robot_navigation rviz.launch.py``.

    ros2 launch auto_robot_bringup hw_navigation.launch.py task:=2 camera:=v4l2
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, GroupAction,
                            IncludeLaunchDescription, TimerAction)
from launch.conditions import IfCondition, LaunchConfigurationEquals
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def include(package, launch_file, args):
    # GroupAction scopes launch arguments between included files.
    path = os.path.join(get_package_share_directory(package), 'launch', launch_file)
    return GroupAction([IncludeLaunchDescription(
        PythonLaunchDescriptionSource(path), launch_arguments=args.items())])


def num(name):
    return ParameterValue(LaunchConfiguration(name), value_type=float)


def generate_launch_description():
    wall_time = {'use_sim_time': 'false'}

    urdf = os.path.join(get_package_share_directory('auto_robot_modelling'),
                        'urdf', 'auto_robot.urdf')
    with open(urdf) as f:
        robot_description = f.read()
    robot_state = Node(package='robot_state_publisher', executable='robot_state_publisher',
                       name='robot_state_publisher', output='screen',
                       parameters=[{'robot_description': robot_description,
                                    'use_sim_time': False}])
    rviz = include('auto_robot_navigation', 'rviz.launch.py', wall_time)

    localization = include('auto_robot_localization', 'localization.launch.py',
                           {'ekf_backend': LaunchConfiguration('ekf_backend'),
                            'imu_topic': LaunchConfiguration('imu_topic'),
                            **wall_time})
    perception = [
        Node(package='auto_robot_perception', executable='lane_detection',
             name='lane_detection', output='screen',
             parameters=[{'use_sim_time': False,
                          # camera mounting on the REAL robot (measure these)
                          'hfov': num('hfov'),
                          'cam_x': num('cam_x'),
                          'cam_height': num('cam_height'),
                          'cam_pitch': num('cam_pitch')}]),
        Node(package='auto_robot_perception', executable='obstacle_detection',
             name='obstacle_detection', output='screen',
             parameters=[{'use_sim_time': False,
                          'trigger_distance': 1.5,
                          'hysteresis': 0.10}]),
    ]
    # Optional camera drivers. Both publish /camera/image_raw and
    # /camera/camera_info in the "camera" namespace.
    cameras = [
        Node(package='v4l2_camera', executable='v4l2_camera_node',
             name='camera', namespace='camera', output='screen',
             parameters=[{'video_device': LaunchConfiguration('video_device'),
                          'image_size': [640, 480]}],
             condition=LaunchConfigurationEquals('camera', 'v4l2')),
        Node(package='camera_ros', executable='camera_node',
             name='camera', namespace='camera', output='screen',
             parameters=[{'width': 640, 'height': 480}],
             remappings=[('~/image_raw', '/camera/image_raw'),
                         ('~/camera_info', '/camera/camera_info')],
             condition=LaunchConfigurationEquals('camera', 'libcamera')),
    ]
    follower = include('auto_robot_navigation', 'lane_follower.launch.py',
                       {'task': LaunchConfiguration('task'), **wall_time})

    return LaunchDescription([
        DeclareLaunchArgument('task', default_value='2',
                              description='1=lane following, 2=lane switching'),
        DeclareLaunchArgument('ekf_backend', default_value='custom',
                              description="'custom' or 'robot_localization'"),
        DeclareLaunchArgument('imu_topic', default_value='/imu',
                              description='Raw IMU topic from the ESP32 bridge'),
        DeclareLaunchArgument('rviz', default_value='true',
                              description='Open RViz here (false on a headless Pi; '
                                          'run rviz.launch.py on a laptop instead)'),
        DeclareLaunchArgument('camera', default_value='none',
                              description="'none' (driver started elsewhere), "
                                          "'v4l2' (USB camera) or 'libcamera' (Pi camera)"),
        DeclareLaunchArgument('video_device', default_value='/dev/video0',
                              description='camera:=v4l2 only'),
        DeclareLaunchArgument('hfov', default_value='1.745',
                              description='Camera horizontal field of view (rad), '
                                          'used if camera_info has no calibration'),
        DeclareLaunchArgument('cam_x', default_value='0.154',
                              description='Camera distance in front of base_link (m)'),
        DeclareLaunchArgument('cam_height', default_value='0.138',
                              description='Camera height above the floor (m)'),
        DeclareLaunchArgument('cam_pitch', default_value='0.489',
                              description='Camera tilt down from horizontal (rad)'),
        *cameras,
        robot_state,
        localization,
        *perception,
        # Give drivers and the EKF a moment before the robot starts driving.
        TimerAction(period=3.0, actions=[follower]),
        TimerAction(period=2.0, actions=[rviz],
                    condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
