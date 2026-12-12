#!/usr/bin/env python3
"""
VM-Friendly Gazebo Simulation + Localization Launcher.

Leaves auto_robot_modelling completely untouched while fixing two VM issues:
  1. Resolves package:// mesh URIs and sets os.environ['GZ_SIM_RESOURCE_PATH']
     before gz_sim.launch.py runs so all 8 STL meshes render visibly.
  2. Uses Gazebo's 'ogre' (Ogre 1) renderer by default instead of 'ogre2',
     eliminating the VMware SVGA3D GPU driver lag & shader exceptions, and
     aims the initial camera straight at auto_robot at the start line.

Usage examples:
  ros2 launch auto_robot_localization sim_localization.launch.py task:=1
  ros2 launch auto_robot_localization sim_localization.launch.py task:=2 ekf_backend:=robot_localization
  ros2 launch auto_robot_localization sim_localization.launch.py task:=1 headless:=true rviz:=true
"""
import os
import re
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    TimerAction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _prepare_vm_world(src_world: Path, render_engine: str, task: str) -> Path:
    """Create a temporary world SDF with VM-friendly renderer and camera pose."""
    sdf_text = src_world.read_text(encoding='utf-8')
    sdf_text = sdf_text.replace(
        '<render_engine>ogre2</render_engine>',
        f'<render_engine>{render_engine}</render_engine>',
    )

    cam_y = -0.85 if task == '1' else -1.05
    gui_camera_xml = f"""
    <gui fullscreen="0">
      <plugin filename="MinimalScene" name="3D View">
        <gz-gui>
          <title>3D View</title>
          <property type="bool" key="showTitleBar">false</property>
          <property type="string" key="state">docked</property>
        </gz-gui>
        <engine>{render_engine}</engine>
        <scene>scene</scene>
        <ambient_light>0.65 0.65 0.65</ambient_light>
        <background_color>0.84 0.89 0.92</background_color>
        <camera_pose>-0.55 {cam_y:.2f} 0.65 0 0.48 0.72</camera_pose>
      </plugin>
      <plugin filename="EntityContextMenuPlugin" name="Entity context menu">
        <gz-gui>
          <property key="state" type="string">floating</property>
          <property key="width" type="double">5</property>
          <property key="height" type="double">5</property>
          <property key="showTitleBar" type="bool">false</property>
        </gz-gui>
      </plugin>
      <plugin filename="GzSceneManager" name="Scene Manager">
        <gz-gui>
          <property key="resizable" type="bool">false</property>
          <property key="width" type="double">5</property>
          <property key="height" type="double">5</property>
          <property key="state" type="string">floating</property>
          <property key="showTitleBar" type="bool">false</property>
        </gz-gui>
      </plugin>
      <plugin filename="InteractiveViewControl" name="Interactive view control">
        <gz-gui>
          <property key="resizable" type="bool">false</property>
          <property key="width" type="double">5</property>
          <property key="height" type="double">5</property>
          <property key="state" type="string">floating</property>
          <property key="showTitleBar" type="bool">false</property>
        </gz-gui>
      </plugin>
      <plugin filename="CameraTracking" name="Camera Tracking">
        <gz-gui>
          <property key="resizable" type="bool">false</property>
          <property key="width" type="double">5</property>
          <property key="height" type="double">5</property>
          <property key="state" type="string">floating</property>
          <property key="showTitleBar" type="bool">false</property>
        </gz-gui>
      </plugin>
      <plugin filename="WorldControl" name="World control">
        <gz-gui>
          <title>World control</title>
          <property type="bool" key="showTitleBar">false</property>
          <property type="bool" key="resizable">false</property>
          <property type="double" key="height">72</property>
          <property type="double" key="z">1</property>
          <property type="string" key="state">floating</property>
          <anchors target="3D View">
            <line own="left" target="left"/>
            <line own="bottom" target="bottom"/>
          </anchors>
        </gz-gui>
        <play_pause>true</play_pause>
        <step>true</step>
        <start_paused>false</start_paused>
      </plugin>
      <plugin filename="WorldStats" name="World stats">
        <gz-gui>
          <title>World stats</title>
          <property type="bool" key="showTitleBar">false</property>
          <property type="bool" key="resizable">false</property>
          <property type="double" key="height">110</property>
          <property type="double" key="width">290</property>
          <property type="double" key="z">1</property>
          <property type="string" key="state">floating</property>
          <anchors target="3D View">
            <line own="right" target="right"/>
            <line own="bottom" target="bottom"/>
          </anchors>
        </gz-gui>
        <sim_time>true</sim_time>
        <real_time>true</real_time>
        <real_time_factor>true</real_time_factor>
        <iterations>true</iterations>
      </plugin>
      <plugin filename="EntityTree" name="Entity tree">
        <gz-gui>
          <title>Entity tree</title>
        </gz-gui>
      </plugin>
    </gui>
"""
    if '<gui' not in sdf_text:
        sdf_text = sdf_text.replace('  </world>', f'{gui_camera_xml}\n  </world>')

    out_world = Path('/tmp') / f'auto_robot_task{task}_{render_engine}.sdf'
    out_world.write_text(sdf_text, encoding='utf-8')
    return out_world


def _prepare_spawn_urdf(src_urdf: Path, model_pkg_share: Path) -> Path:
    """
    Resolve package://auto_robot_modelling/ URIs to absolute file:// paths and
    assign named high-contrast materials so the robot is clearly visible against
    the light-grey pavement in Gazebo Ogre1 / Ogre2.
    """
    urdf_text = src_urdf.read_text(encoding='utf-8')
    urdf_text = urdf_text.replace(
        'package://auto_robot_modelling/',
        f'file://{model_pkg_share.as_posix()}/',
    )
    # Give unnamed materials valid names and high-contrast colors on the grey road
    idx = 0

    def _name_mat(match):
        nonlocal idx
        idx += 1
        rgba = match.group(1)
        # Turn pure white chassis into high-contrast royal blue, wheels into dark charcoal
        if rgba.strip() == '1 1 1 1' and idx == 1:
            rgba = '0.12 0.38 0.78 1'
        elif rgba.strip().startswith('0.75294'):
            rgba = '0.22 0.24 0.26 1'
        return f'<material name="mat_{idx}">\n        <color rgba="{rgba}"/>\n      </material>'

    urdf_text = re.sub(
        r'<material name="">\s*<color rgba="([^"]+)"/>\s*</material>',
        _name_mat,
        urdf_text,
    )

    # Inject Gazebo ground-truth 3D pose publisher (/ground_truth/odom) for evaluation
    gt_plugin_xml = """  <gazebo>
    <plugin filename="gz-sim-odometry-publisher-system" name="gz::sim::systems::OdometryPublisher">
      <odom_frame>world</odom_frame>
      <robot_base_frame>auto_robot</robot_base_frame>
      <odom_publish_frequency>30</odom_publish_frequency>
      <odom_topic>/ground_truth/odom</odom_topic>
    </plugin>
  </gazebo>
</robot>"""
    urdf_text = urdf_text.replace('</robot>', gt_plugin_xml)

    out_urdf = Path('/tmp') / 'auto_robot_spawn_resolved.urdf'
    out_urdf.write_text(urdf_text, encoding='utf-8')
    return out_urdf


def _setup(context, *args, **kwargs):
    task = LaunchConfiguration('task').perform(context)
    if task not in ('1', '2'):
        raise ValueError("task must be '1' or '2'")

    render_engine = LaunchConfiguration('render_engine').perform(context)
    headless = LaunchConfiguration('headless').perform(context).lower() == 'true'
    use_rviz = LaunchConfiguration('rviz').perform(context).lower() == 'true'
    ekf_backend = LaunchConfiguration('ekf_backend').perform(context)

    model_pkg = Path(get_package_share_directory('auto_robot_modelling'))
    loc_pkg = Path(get_package_share_directory('auto_robot_localization'))
    gz_pkg = Path(get_package_share_directory('ros_gz_sim'))

    # Fix GZ_SIM_RESOURCE_PATH in os.environ BEFORE gz_sim.launch.py reads os.environ
    existing_res = os.environ.get('GZ_SIM_RESOURCE_PATH', '')
    os.environ['GZ_SIM_RESOURCE_PATH'] = os.pathsep.join(
        [p for p in (str(model_pkg.parent), str(model_pkg), existing_res) if p]
    )

    src_world = model_pkg / 'worlds' / f'task{task}_lanes.sdf'
    src_urdf = model_pkg / 'urdf' / 'auto_robot.urdf'
    bridge_cfg = model_pkg / 'config' / 'bridge.yaml'

    vm_world = _prepare_vm_world(src_world, render_engine, task)
    spawn_urdf = _prepare_spawn_urdf(src_urdf, model_pkg)
    vm_bridge_cfg = Path('/tmp') / 'auto_robot_vm_bridge.yaml'
    vm_bridge_cfg.write_text(
        bridge_cfg.read_text(encoding='utf-8').rstrip()
        + '\n- ros_topic_name: /ground_truth/odom\n'
        + '  gz_topic_name: /ground_truth/odom\n'
        + '  ros_type_name: nav_msgs/msg/Odometry\n'
        + '  gz_type_name: gz.msgs.Odometry\n'
        + '  direction: GZ_TO_ROS\n',
        encoding='utf-8',
    )
    world_name = f'lane_task_{task}'

    server_flag = '-s ' if headless else ''
    gz_args = f'{server_flag}-r -v 2 --render-engine {render_engine} {vm_world}'

    gz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(gz_pkg / 'launch' / 'gz_sim.launch.py')),
        launch_arguments={'gz_args': gz_args, 'on_exit_shutdown': 'true'}.items(),
    )

    robot_state_pub = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[
            {
                'robot_description': src_urdf.read_text(encoding='utf-8'),
                'use_sim_time': True,
            }
        ],
    )

    bridge_node = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='parameter_bridge',
        output='screen',
        parameters=[{'config_file': str(vm_bridge_cfg), 'use_sim_time': True}],
    )

    spawn = Node(
        package='ros_gz_sim',
        executable='create',
        name='spawn_auto_robot',
        output='screen',
        arguments=[
            '-world', world_name,
            '-name', 'auto_robot',
            '-file', str(spawn_urdf),
            '-x', '0.30',
            '-y', '0.0' if task == '1' else '-0.20',
            '-z', '0.085',
        ],
    )

    localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(loc_pkg / 'launch' / 'localization.launch.py')),
        launch_arguments={
            'use_sim_time': 'true',
            'ekf_backend': ekf_backend,
        }.items(),
    )

    actions = [
        gz,
        robot_state_pub,
        bridge_node,
        TimerAction(period=3.0, actions=[spawn]),
        localization,
    ]

    if use_rviz:
        rviz_cfg = loc_pkg / 'rviz' / 'localization.rviz'
        actions.append(
            Node(
                package='rviz2',
                executable='rviz2',
                name='rviz2',
                output='screen',
                arguments=['-d', str(rviz_cfg)],
                parameters=[{'use_sim_time': True}],
            )
        )

    return actions


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument('task', default_value='1', description='1 or 2'),
            DeclareLaunchArgument(
                'render_engine',
                default_value='ogre',
                description="Gazebo render engine ('ogre' recommended for VMware, or 'ogre2')",
            ),
            DeclareLaunchArgument(
                'headless',
                default_value='false',
                description='Run Gazebo physics server without 3D GUI window',
            ),
            DeclareLaunchArgument(
                'rviz',
                default_value='false',
                description='Open RViz2 with RobotModel, TF, and Odometry arrows',
            ),
            DeclareLaunchArgument(
                'ekf_backend',
                default_value='custom',
                description="'custom' (2D Python EKF) or 'robot_localization' (ekf_node)",
            ),
            OpaqueFunction(function=_setup),
        ]
    )
