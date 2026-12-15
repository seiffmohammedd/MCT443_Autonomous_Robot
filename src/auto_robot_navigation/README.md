# auto_robot_navigation

Lane following and lane switching for Task 1 and Task 2, with two driving
modes:

* **`mode:=camera` (default): camera lane follower.** The `lane_follower` node
  steers directly from what the camera sees (`/lane/offset`,
  `/lane/heading_error`) and publishes `/cmd_vel` itself. Nav2 is not started.
  See [Camera lane follower](#camera-lane-follower).
* **`mode:=nav2`: map-free Nav2.** The `lane_mission` node sends Nav2 goals on
  the lane centre (from odometry) and the camera only fine-tunes them. Described
  in the rest of this README.

In both modes the lane change is triggered by `/obstacle/detected` (front ToF
sensor, 1.5 m).

## Camera lane follower

`auto_robot_navigation/lane_follower.py`, 20 Hz.

**Why the camera does not steer the wheels directly.** The camera's numbers
arrive late (image processing, smoothing, 15 Hz camera, about 0.2-0.3 s in
total) and a little noisy. If the robot steers straight from late numbers it
keeps correcting a mistake it already fixed, overshoots, and drives in an
S-curve that never settles. So the work is split:

* **Camera = where is the lane?** Each frame gives the lane direction
  (`odom yaw - /lane/heading_error`) and the lane centre's sideways position
  (`robot sideways position - /lane/offset`). The frame is compared with where
  the robot was when the image was taken (`camera_delay` ago), not where it is
  now. On a straight lane both values are constants, so they are averaged
  (`centre_filter_time`, `heading_filter_time`). A frame that puts the lane
  more than `camera_gate` away from the current estimate is ignored (a wrong
  line, the box, the other lane), unless it stays like that for `relock_time`.
* **Odometry = where is the robot on that lane?** `e` (sideways error) and
  `psi` (heading error) are computed every tick from `/odometry/filtered`
  (wheels + IMU), which is fast and smooth.

Steps:

1. **Follow:** keep `e = 0` on the lane centre found by the camera.
2. **Steering (Stanley law):**
   `w = -k_heading * (psi + atan2(k_lateral * e, v + v_soft))`, limited to
   +-`max_angular_vel`. Speed is `cruise_speed`, reduced (down to `min_speed`)
   while turning hard.
3. **Lane change (Task 2):** when `/obstacle/detected` goes false -> true, the
   target moves one lane width (0.40 m) sideways, to the next lane's centre.
   No path and no timing are planned: the same steering law turns the robot
   towards the new target, so how it gets there depends only on where it is.
   The camera keeps running the whole time. Frames that still show the old
   lane, or half of each lane while crossing the middle tape, are more than
   `camera_gate` away from the new target and are ignored; the first frame
   that shows the new lane confirms it and refines its centre. The change ends
   when the camera sees the new lane and the robot is within
   `change_done_error` of its centre. Because the target never jumps when the
   camera takes over, the robot does not swing after the switch.
4. **Lane lost:** if `/lane/detected` is false, the robot keeps following the
   last known lane on odometry at `lost_lane_speed`, and stops only after
   `lost_lane_timeout` seconds without a lane.
5. **Finish:** it stops when odometry x reaches `track_length` (9.7 m).

| Parameter | Default | Meaning |
| --- | --- | --- |
| `task` | 2 | 1 = no lane switching, 2 = switch on obstacles |
| `cruise_speed` | 0.30 | Normal speed (m/s); Gazebo caps at 0.35 |
| `min_speed` | 0.12 | Lowest speed while turning hard (m/s) |
| `max_angular_vel` | 1.0 | Turn-rate limit (rad/s) |
| `k_heading` | 2.0 | Turn rate per radian of steering error. Higher = sharper, can wobble |
| `k_lateral` | 1.0 | How strongly sideways error turns into steering. Higher = re-centres faster, can overshoot and weave |
| `v_soft` | 0.1 | Keeps steering gentle at low speed (m/s) |
| `camera_delay` | 0.25 | How old a camera frame is when it arrives (s) |
| `centre_filter_time` | 0.5 | Averaging time for the lane centre from the camera (s) |
| `heading_filter_time` | 2.0 | Averaging time for the lane direction from the camera (s) |
| `camera_gate` | 0.12 | Ignore a camera frame that moves the lane more than this (m) |
| `relock_time` | 1.0 | ...unless it keeps saying so for this long (s) |
| `change_done_error` | 0.03 | Lane change ends when the camera sees the new lane and the robot is this close to its centre (m) |
| `lane_width` | 0.40 | Distance between lane centres (m) |
| `start_lane` | 0 | 0 = right, 1 = left |
| `track_length` | 9.7 | Stop when odometry x reaches this (m) |
| `lost_lane_speed` / `lost_lane_timeout` | 0.15 / 3.0 | Speed while the lane is lost (driving on odometry), and how long before stopping (s) |
| `perception_timeout` | 0.5 | Seconds before `/lane/*` counts as stale |

Debug topics: `/lane_follower/lateral_error` and `/lane_follower/heading_error`
(the errors it is steering on), `/lane_follower/phase` (follow / change / lost /
stopped), `/navigation/current_lane`. Plot them with
`ros2 run rqt_plot rqt_plot /lane_follower/lateral_error/data`.

## Nav2 mode: why there is no map

The project does not give us a map, so nothing here uses `map_server`, AMCL or
a `map` frame. Everything runs in the **odom** frame:

| Piece | What it does |
| --- | --- |
| `auto_robot_localization` (`localization.launch.py`) | The localization team's wheel odometry (`/odom_raw`), IMU processor (`/imu/data`) and EKF (custom by default, or `ekf_backend:=robot_localization`). It publishes `odom -> base_link` and `/odometry/filtered`, which is all Nav2 needs. |
| `config/nav2_params.yaml` | Nav2 with **rolling-window** local (3 x 3 m) and global (8 x 8 m) costmaps in `odom`, no static layer. The obstacle layer is filled live from the ToF sensor (`/tof/scan_nav`, see `scan_frame_relay` below). NavFn (A*) plans, Regulated Pure Pursuit follows the path. |
| `behavior_trees/*.xml` | The behaviour trees `bt_navigator` runs (copies of the Nav2 Jazzy defaults: replan at 1 Hz, recoveries = clear costmaps, spin, wait, back up). `navigation.launch.py` points `default_nav_to_pose_bt_xml` at them, so edits here take effect. |
| `scan_frame_relay` node | Gazebo stamps `/tof/scan` with its own sensor frame name, which is not in TF, so the costmaps would drop it. This node republishes it on `/tof/scan_nav` with `frame_id: tof_sensor_frame`. |
| `lane_mission` node | Turns the track into goals. It keeps a `NavigateToPose` goal 1.85 m ahead on the current lane centre (re-sent every 1 s) and, in Task 2, switches lanes when perception reports `/obstacle/detected`. |

Track in odom (origin = spawn pose, facing +x): right lane `y = 0`, left lane
`y = +0.40`, finish at `x = 9.7`.

## Run in simulation (ROS 2 Jazzy + Gazebo Harmonic)

```bash
sudo apt install ros-jazzy-navigation2 ros-jazzy-robot-localization
colcon build --symlink-install && source install/setup.bash

# Camera lane follower (default)
ros2 launch auto_robot_bringup sim_navigation.launch.py task:=2
ros2 launch auto_robot_bringup sim_navigation.launch.py task:=1
# Nav2 mode
ros2 launch auto_robot_bringup sim_navigation.launch.py task:=2 mode:=nav2
# Nav2 only, send goals yourself from RViz (fixed frame: odom)
ros2 launch auto_robot_bringup sim_navigation.launch.py mode:=nav2 start_mission:=false
```

Pieces can be started on their own:
`ros2 launch auto_robot_localization localization.launch.py`,
`ros2 launch auto_robot_navigation navigation.launch.py`,
`ros2 launch auto_robot_navigation lane_mission.launch.py task:=2`.

RViz opens with the sim (`rviz:=false` to skip), or on its own with
`ros2 launch auto_robot_navigation rviz.launch.py`. The config
(`rviz/navigation.rviz`, fixed frame `odom`, top-down view following the robot)
shows the global costmap, local costmap, planned path (`/plan`, green), the
path RPP is following (`/received_global_plan`, orange), the RPP lookahead
point, the robot footprint, the ToF scan, EKF odometry and the robot model. Use
the *2D Goal Pose* tool with `start_mission:=false` to send goals by hand.

Useful topics: `/navigation/current_lane`, `/plan`, `/local_costmap/costmap`,
`/odometry/filtered`, `/cmd_vel`.

To check lane centering, run `ros2 topic echo /lane/offset` (0 means the robot
is on the lane centre). You can also use
`ros2 run rqt_plot rqt_plot /lane/offset/data` to see it as a graph during the
lane switches.

## Perception topics used by the lane mission

| Topic | Type expected | How it is used |
| --- | --- | --- |
| `/obstacle/detected` | `std_msgs/Bool` | **Lane-change trigger** (Task 2). Published by perception's `obstacle_detection` node from the front ToF sensor. Each false-to-true change (a new obstacle within 1.5 m) flips the target lane once and sends a new goal at once. |
| `/obstacle/distance` | `std_msgs/Float32` (m, inf = none) | Logged with each switch. A switch also needs a finite distance as a sanity check. |
| `/lane/offset` | `std_msgs/Float32` (**m**, + = robot left of centre) | Shifts the lane-centre estimate in odom, so goals follow the real tape instead of drifting odometry. |
| `/lane/heading_error` | `std_msgs/Float32` (rad, robot yaw - lane yaw) | Corrects the lane direction in odom, so goals stay on the tape if odometry yaw drifts. |
| `/lane/detected` | `std_msgs/Bool` | Offset and heading are used only while this is true. |
| `/lane/index` | `std_msgs/Int8` (0 = right, 1 = left) | Offset and heading are used only when perception sees the robot in the lane it is driving to, which shows the lane change has finished. It also logs a warning if the robot ends up in the wrong lane. |
| `/lane/debug_image` | - | Not used (viewing only). |

If `/obstacle/detected` is silent for 1 s, the node falls back to the raw
ToF scan (`/tof/scan`) with the same 1.5 m trigger.

If perception uses a different unit or sign, change the parameters instead of
the code: `lane_offset_scale` (metres per unit, e.g. metres per pixel),
`lane_offset_sign` and `heading_error_sign` (set to -1.0 to flip).

## Lane mission parameters

Defaults as set in `lane_mission.py` (tuned in sim).

| Parameter | Default | Meaning |
| --- | --- | --- |
| `task` | 2 | 1 = no lane switching, 2 = switch on obstacles |
| `frame_id` | odom | Frame the goals are sent in |
| `lane_width` | 0.40 | Distance between lane centres (m) |
| `start_lane` | right | Lane the robot is spawned in |
| `track_length` | 9.7 | Distance from spawn to the finish line (m) |
| `goal_lookahead` | 1.85 | How far ahead the rolling goal is placed (m). Shorter = re-centres faster after a lane change, but too short makes steering twitchy |
| `goal_period` | 1 | How often the rolling goal is re-sent (s) |
| `camera_delay` | 0.25 | How old a camera frame is when it arrives (s) |
| `centre_filter_time` | 0.5 | Averaging time for the lane centre from the camera (s) |
| `heading_filter_time` | 2.0 | Averaging time for the lane direction from the camera (s) |
| `camera_gate` | 0.12 | Ignore a camera frame that moves the lane more than this (m) |
| `relock_time` | 1.0 | ...unless it keeps saying so for this long (s) |
| `lane_change_distance` | 1.2 | During a lane change the goal is pinned this far ahead of where the switch started (m), giving a short, steep diagonal |
| `perception_timeout` | 1.0 | Seconds before a perception topic counts as stale |
| `obstacle_trigger_distance` | 1.5 | Raw ToF fallback trigger (m) |
| `detection_count` | 3 | Raw ToF fallback: consecutive close scans needed |
| `lane_offset_scale` / `lane_offset_sign` | 1.0 / 1.0 | Convert `/lane/offset` to metres, + = left |
| `heading_error_sign` | 1.0 | Flip if perception uses lane yaw - robot yaw |
| `lane_offset_gain` / `heading_gain` | 0.05 / 0.05 | How fast camera corrections are applied |
| `lane_offset_max_correction` / `heading_max_correction` | 0.15 m / 0.10 rad | Limits on the corrections |
| `*_topic` | see table above | Topic names |

## Hardware notes

* Localization (see `auto_robot_localization/README.md`) must provide
  `odom -> base_link` and `/odometry/filtered`.
* The ToF driver publishes a `LaserScan` on `/tof/scan`. `scan_frame_relay`
  re-stamps it as `tof_sensor_frame` for the costmaps.
* Launch localization and navigation with `use_sim_time:=false`.

## Tuning first

1. `obstacle_trigger_distance` vs. speed: the lane change needs about 1 m.
2. RPP `desired_linear_vel` / `lookahead_dist` for smooth lane changes.
3. `inflation_radius`: lanes are 0.40 m and the robot is 0.30 m wide, so keep
   it tight or the planner will refuse to pass the obstacle.
