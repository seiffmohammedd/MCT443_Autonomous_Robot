# auto_robot_navigation

Map-free Nav2 navigation and the lane mission for Task 1 and Task 2.

## Why there is no map

The project does not give us a map, so nothing here uses `map_server`, AMCL or
a `map` frame. Everything runs in the **odom** frame:

| Piece | What it does |
| --- | --- |
| `auto_robot_localization/config/ekf.yaml` | robot_localization EKF fuses wheel odometry (`/odom`, vx + yaw rate) and the IMU yaw rate (`/imu`). It publishes `odom -> base_link` and `/odometry/filtered`. |
| `config/nav2_params.yaml` | Nav2 with **rolling-window** local (3 x 3 m) and global (8 x 8 m) costmaps in `odom`, no static layer. The obstacle layer is filled live from the ToF sensor (`/tof/scan`). NavFn (A*) plans, Regulated Pure Pursuit follows the path. |
| `behavior_trees/*.xml` | The behaviour trees `bt_navigator` runs (copies of the Nav2 Jazzy defaults: replan at 1 Hz, recoveries = clear costmaps, spin, wait, back up). `navigation.launch.py` points `default_nav_to_pose_bt_xml` at them, so edits here take effect. |
| `lane_mission` node | Turns the track into goals. It keeps a `NavigateToPose` goal 2.5 m ahead on the current lane centre and, in Task 2, switches lanes when the ToF sees an obstacle closer than 1.0 m. |

Track in odom (origin = spawn pose, facing +x): right lane `y = 0`, left lane
`y = +0.40`, finish at `x = 9.7`.

## Run in simulation (ROS 2 Jazzy + Gazebo Harmonic)

```bash
sudo apt install ros-jazzy-navigation2 ros-jazzy-robot-localization
colcon build --symlink-install && source install/setup.bash

# Task 2: obstacles + lane switching
ros2 launch auto_robot_bringup sim_navigation.launch.py task:=2
# Task 1: lane following only
ros2 launch auto_robot_bringup sim_navigation.launch.py task:=1
# Nav2 only, send goals yourself from RViz (fixed frame: odom)
ros2 launch auto_robot_bringup sim_navigation.launch.py start_mission:=false
```

Pieces can be started on their own:
`ros2 launch auto_robot_localization ekf.launch.py`,
`ros2 launch auto_robot_navigation navigation.launch.py`,
`ros2 launch auto_robot_navigation lane_mission.launch.py task:=2`.

Useful topics: `/navigation/current_lane`, `/plan`, `/local_costmap/costmap`,
`/odometry/filtered`, `/cmd_vel`.

## Lane mission parameters

| Parameter | Default | Meaning |
| --- | --- | --- |
| `task` | 2 | 1 = no lane switching, 2 = switch on obstacles |
| `lane_width` | 0.40 | Distance between lane centres (m) |
| `start_lane` | right | Lane the robot is spawned in |
| `track_length` | 9.7 | Distance from spawn to the finish line (m) |
| `goal_lookahead` | 2.5 | How far ahead the rolling goal is placed (m) |
| `obstacle_trigger_distance` | 1.0 | ToF range that triggers a lane change (m) |
| `detection_count` | 3 | Consecutive scans needed (debounce) |
| `min_switch_spacing` | 1.5 | Distance to drive before another switch is allowed (m) |
| `lane_offset_topic` | /lane/lateral_offset | Optional camera correction, see below |

### Camera lane correction (perception hook)

Odometry alone drifts, and the spec needs camera-based lane keeping. If
perception publishes `std_msgs/Float32` on `/lane/lateral_offset` with the
robot's offset from the lane centre **in metres, positive = robot is left of
centre**, the mission shifts its goals towards the lane the camera sees (low
gain, clamped to +-0.15 m). The current `lane_debug.py` publishes pixels on
`/lane/offset_px`, so it needs a pixel-to-metre conversion before it can feed
this.

## Hardware notes

* The encoder driver must publish `nav_msgs/Odometry` on `/odom` (frame `odom`,
  child `base_link`) **without** broadcasting TF; the EKF owns that TF.
* The IMU driver publishes `/imu` in frame `imu_link`; the ToF driver publishes
  a `LaserScan` on `/tof/scan` in frame `tof_sensor_frame`.
* Launch the same EKF and navigation files with `use_sim_time:=false`.

## Tuning first

1. `obstacle_trigger_distance` vs. speed: the lane change needs about 1 m.
2. RPP `desired_linear_vel` / `lookahead_dist` for smooth lane changes.
3. `inflation_radius`: lanes are 0.40 m and the robot is 0.30 m wide, so keep
   it tight or the planner will refuse to pass the obstacle.
