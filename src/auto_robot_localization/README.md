# `auto_robot_localization`

State estimation and sensor-fusion package for the **MCT443s Autonomous Mobile Robot**, fusing 4-wheel differential-drive odometry with MPU6050 IMU measurements to provide drift-compensated 2D pose, velocity, cumulative distance, and `odom` → `base_link` TF transforms at 30 Hz.

---

## 1. Architecture & Dual EKF Backends

On a 4-wheel skid-steer chassis (`r = 0.034 m`, `L = 0.2697 m`), lateral tire slip during lane switches causes wheel-only odometry to overestimate heading change. This package separates wheel kinematics, IMU conditioning, and Kalman filtering into modular ROS 2 nodes:

1. **`wheel_odometry_node`** — Integrates the 4 wheel joint positions/velocities from `/joint_states` via 2nd-order Runge-Kutta midpoint kinematics and publishes `/odom_raw` (`nav_msgs/msg/Odometry`) with populated $6 \times 6$ covariance matrices.
2. **`imu_processor_node`** — Subscribes to `/imu`, normalizes the TF frame to `imu_link`, zeroes initial startup yaw ($\psi_0 = 0$) to align with `odom`, populates physical MPU6050 covariances, and publishes `/imu/data` (`sensor_msgs/msg/Imu`).
3. **Sensor Fusion Backend (selectable via `ekf_backend` launch argument):**
   - **`custom` *(default)*** — `ekf_localization_node`: 5-state planar Extended Kalman Filter ($\mathbf{x} = [x, y, \theta, v, \omega]^T$) with analytical Jacobian $F_k$ and Joseph-form covariance updates.
   - **`robot_localization`** — ROS 2 `ekf_node` configured via `config/ekf.yaml` (`two_d_mode: true`) + `distance_tracker_node`.
4. **`localization_evaluator_node`** — Synchronizes ground truth, raw wheel odometry, and EKF trajectories to export `localization_log.csv` and RMSE comparison plots.

---

## 2. ROS 2 Interface Contract

### Subscribed Topics
| Topic | Message Type | Source |
| :--- | :--- | :--- |
| `/joint_states` | `sensor_msgs/msg/JointState` | Gazebo `JointStatePublisher` / hardware encoder bridge |
| `/imu` | `sensor_msgs/msg/Imu` | Gazebo `mpu6050_imu` / ESP32 IMU bridge (`imu_topic` arg) |

### Published Topics & TF
| Output | Type | Description |
| :--- | :--- | :--- |
| `/odom_raw` | `nav_msgs/msg/Odometry` | Raw 4WD wheel-encoder dead-reckoning odometry |
| `/imu/data` | `sensor_msgs/msg/Imu` | Conditioned IMU (`frame_id: imu_link`, calibrated covariances) |
| **`/odometry/filtered`** | `nav_msgs/msg/Odometry` | **Fused 2D pose $(x, y, \theta)$ and twist $(v_x, \omega_z)$ for Navigation** |
| **`/localization/distance_traveled`** | `std_msgs/msg/Float32` | **Cumulative path distance [m] (4 m / 8 m / 10 m milestones)** |
| **`/tf` (`odom` → `base_link`)** | `geometry_msgs/msg/TransformStamped` | Continuous 30 Hz coordinate transform broadcast |

---

## 3. Build, Launch & Test

```bash
# Build & source from workspace root
cd ~/autonomous_lane_follower
colcon build --symlink-install --packages-select auto_robot_localization
source install/setup.bash

# Run unit tests (kinematics & 2D EKF math)
pytest -v src/auto_robot_localization/test/test_localization_math.py
```

### A. Standalone Localization (For `auto_robot_bringup` or Real Hardware)
```bash
# Simulation (with /clock):
ros2 launch auto_robot_localization localization.launch.py use_sim_time:=true

# Physical ESP32 Vehicle (wall clock):
ros2 launch auto_robot_localization localization.launch.py use_sim_time:=false

# Switch to ROS 2 robot_localization backend:
ros2 launch auto_robot_localization localization.launch.py ekf_backend:=robot_localization
```

### B. All-in-One Simulation + Localization + RViz2 (VM-Friendly)
```bash
# Task 1 (10 m single lane) or Task 2 (two-lane obstacle track):
ros2 launch auto_robot_localization sim_localization.launch.py task:=1 rviz:=true
ros2 launch auto_robot_localization sim_localization.launch.py task:=2 rviz:=true

# Headless Gazebo physics (zero 3D Gazebo GPU load) + RViz2:
ros2 launch auto_robot_localization sim_localization.launch.py task:=2 headless:=true rviz:=true
```

---

## 4. Task 2 Double Lane-Switch Benchmark (`8.80 m` S-Curve Around 4 m & 8 m Obstacles)

Evaluated in Gazebo Harmonic against exact 3D physics ground truth (`/ground_truth/odom`):

| Metric | Raw 4WD Wheel Odometry (`/odom_raw`) | Custom Python 2D EKF (`custom`) | ROS 2 `robot_localization` |
| :--- | :---: | :---: | :---: |
| **2D Position RMSE** | `7.97 cm` | **`2.01 cm`** | `2.52 cm` |
| **Max 2D Position Error** | `13.05 cm` | **`4.68 cm`** | `5.03 cm` |
| **Final Position Error (at 8.8 m)** | `8.55 cm` | **`0.59 cm`** | `0.65 cm` |
| **Heading ($\theta$) RMSE** | `2.62°` | `0.15°` | **`0.09°`** |

![Side-by-Side EKF Comparison](figures/task2_both_ekf_backends_comparison.png)

Additional figures in [`figures/`](figures/):
- [`task2_custom_ekf_vs_wheel_odom.png`](figures/task2_custom_ekf_vs_wheel_odom.png) — Custom Python 2D EKF vs. Raw 4WD Wheel Odometry
- [`task2_robot_localization_vs_wheel_odom.png`](figures/task2_robot_localization_vs_wheel_odom.png) — ROS 2 `robot_localization` EKF vs. Raw 4WD Wheel Odometry
