# auto_robot_navigation

Lane following (Task 1) and lane switching (Task 2) with a camera lane
follower. The `lane_follower` node steers from what the camera sees
(`/lane/offset`, `/lane/heading_error`) and publishes `/cmd_vel` itself. In
Task 2 a lane change is triggered by `/obstacle/detected` (front ToF sensor,
1.5 m).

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
   +-`max_angular_vel`. Speed is `cruise_speed`, reduced slightly while turning
   (by up to 10 % at the turn-rate limit, never below `min_speed`).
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
| `k_lateral` | 0.6 | How strongly sideways error turns into steering. Higher = re-centres faster, can overshoot and weave |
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
stopped), `/navigation/current_lane`, and for RViz `/lane_follower/markers` and
`/lane_follower/path` (see [RViz](#rviz-watch-what-the-robot-does)). Plot them with
`ros2 run rqt_plot rqt_plot /lane_follower/lateral_error/data`.

## Run in simulation (ROS 2 Jazzy + Gazebo Harmonic)

```bash
colcon build --symlink-install && source install/setup.bash

ros2 launch auto_robot_bringup sim_navigation.launch.py task:=2
ros2 launch auto_robot_bringup sim_navigation.launch.py task:=1
```

This starts Gazebo, localization, perception (lane and obstacle detection) and
the lane follower. The follower can also be started on its own with
`ros2 launch auto_robot_navigation lane_follower.launch.py task:=2`.

To check lane centering, run `ros2 topic echo /lane/offset` (0 means the robot
is on the lane centre). You can also use
`ros2 run rqt_plot rqt_plot /lane/offset/data` to see it as a graph during the
lane switches.

## Topics used

| Topic | Type | How it is used |
| --- | --- | --- |
| `/lane/offset` | `std_msgs/Float32` (m, + = robot left of centre) | Locates the lane centre (filtered, delay-compensated) |
| `/lane/heading_error` | `std_msgs/Float32` (rad, + = robot turned left) | Locates the lane direction (filtered) |
| `/lane/detected` | `std_msgs/Bool` | Camera frames are used only while this is true; false for longer than `lost_lane_timeout` stops the robot |
| `/obstacle/detected` | `std_msgs/Bool` | **Lane-change trigger** (Task 2): each false-to-true change starts one lane change |
| `/obstacle/distance` | `std_msgs/Float32` (m) | Logged with each lane change |
| `/odometry/filtered` | `nav_msgs/Odometry` | Robot position and heading on the lane, distance to the finish |
| `/cmd_vel` | `geometry_msgs/Twist` | Output |

## Run on the real robot (Raspberry Pi)

`auto_robot_bringup/launch/hw_navigation.launch.py` starts localization,
perception and the lane follower on the wall clock (`use_sim_time` false),
without Gazebo.

**1. Drivers that must be running** (this repo does not contain them):

| Topic | Direction | From |
| --- | --- | --- |
| `/cmd_vel` (`geometry_msgs/Twist`) | lane follower -> motors | ESP32 / motor driver bridge |
| `/joint_states` (`sensor_msgs/JointState`) | encoders -> wheel odometry | ESP32 bridge; joint names `front_left_wheel_joint`, `rear_left_wheel_joint`, `front_right_wheel_joint`, `rear_right_wheel_joint` |
| `/imu` (`sensor_msgs/Imu`) | IMU -> localization | ESP32 bridge (other name: `imu_topic:=...`) |
| `/tof/scan` (`sensor_msgs/LaserScan`) | ToF -> obstacle detection | ToF driver |
| `/camera/image_raw`, `/camera/camera_info` | camera -> lane detection | `camera:=v4l2` (USB camera) or `camera:=libcamera` (Pi camera) starts a driver for you |

If the ESP32 uses micro-ROS, start its agent first, for example
`ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/ttyUSB0`.

**2. Build on the Pi** (ROS 2 Jazzy):

```bash
sudo apt install ros-jazzy-cv-bridge python3-opencv ros-jazzy-v4l2-camera  # or ros-jazzy-camera-ros
cd ~/MCT443_Autonomous_Robot
colcon build --symlink-install && source install/setup.bash
```

**3. Check the inputs** before letting it drive (robot lifted or held):

```bash
ros2 topic hz /joint_states /imu /tof/scan /camera/image_raw
ros2 topic echo /lane/offset          # about 0 when on the lane centre
ros2 topic echo /obstacle/distance    # put a hand in front of the ToF
```

**4. Run.** Put the robot on the start line in the right lane (odometry starts
at 0 there, and it stops 9.7 m later), then:

```bash
ros2 launch auto_robot_bringup hw_navigation.launch.py task:=2 camera:=v4l2
```

The camera mounting must match the real robot, or the offset will be wrong:
`cam_x` (m in front of base_link), `cam_height` (m above the floor),
`cam_pitch` (rad tilted down) and `hfov` (rad, used when the camera is not
calibrated). The defaults are the simulation values. Check the result with
`ros2 run rqt_image_view rqt_image_view /lane/debug_image` (bird's-eye view):
the tape should show as straight, parallel lines about 0.40 m apart.

## RViz: watch what the robot does

Both `sim_navigation.launch.py` and `hw_navigation.launch.py` open RViz
(`rviz:=false` to skip) with `rviz/lane_follower.rviz`. It follows the robot
from behind, in the `odom` frame, and shows:

| Display | Topic | What you see |
| --- | --- | --- |
| Robot | `/robot_description` + TF | The 3D robot moving as the real one does (EKF `odom -> base_link`); wheels turn from `/joint_states` |
| Lane (what the robot believes) | `/lane_follower/markers` | Black lines = the tapes, green = the lane centre it is steering to, orange box = obstacle the ToF sees (solid once it triggers a lane change), text = phase and lane |
| Driven path | `/lane_follower/path` | Blue line of where the robot has been |
| ToF scan | `/tof/scan` | Red dots (the driver's `frame_id` must be `tof_sensor_frame`) |
| Bird's-eye view | `/lane/debug_image` | The camera's top-down view with the detected lines |
| Camera (off by default) | `/camera/image_raw` | Raw camera image |

On the real robot `hw_navigation.launch.py` also starts `robot_state_publisher`
with the URDF, so the model and its sensor frames exist in TF.

**RViz on a laptop** (a headless Pi has no screen for RViz):

1. Build this repo on the laptop too (RViz needs `auto_robot_modelling` for
   the robot meshes): `colcon build && source install/setup.bash`.
2. Pi and laptop on the same Wi-Fi, same `ROS_DOMAIN_ID` on both
   (e.g. `export ROS_DOMAIN_ID=7` in both terminals), and
   `export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET` if it was set to localhost.
3. Keep the clocks in sync (e.g. `sudo apt install chrony` on the Pi), or
   RViz drops the robot with TF "extrapolation" warnings.
4. On the Pi: `ros2 launch auto_robot_bringup hw_navigation.launch.py task:=2 camera:=v4l2 rviz:=false`
5. On the laptop: `ros2 launch auto_robot_navigation rviz.launch.py`

To stop the robot at any time: `Ctrl+C` (the follower sends a zero `/cmd_vel`
on exit), or
`ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{}"`.
