"""Unit tests for pure wheel odometry and 2D EKF math (no ROS runtime needed)."""
import math
import numpy as np

from auto_robot_localization.kinematics import (
    WheelOdometryModel,
    quaternion_to_yaw,
    wrap_to_pi,
    yaw_to_quaternion,
)
from auto_robot_localization.ekf_core import ExtendedKalmanFilter2D


def test_angle_and_quaternion_roundtrip():
    for deg in (-179.0, -90.0, -45.0, 0.0, 30.0, 90.0, 179.5):
        rad = math.radians(deg)
        qx, qy, qz, qw = yaw_to_quaternion(rad)
        recovered = quaternion_to_yaw(qx, qy, qz, qw)
        assert abs(wrap_to_pi(recovered - rad)) < 1e-9

    assert abs(wrap_to_pi(3.0 * math.pi) - math.pi) < 1e-9


def test_wheel_odometry_straight_and_turn():
    model = WheelOdometryModel(wheel_radius=0.034, wheel_separation=0.2697)
    # Drive straight 1.0 m: dphi = 1.0 / 0.034 over 100 steps
    total_phi = 1.0 / 0.034
    step_phi = total_phi / 100.0
    for _ in range(100):
        model.update_from_wheel_increments(step_phi, step_phi, dt=0.02)

    assert abs(model.x - 1.0) < 1e-6
    assert abs(model.y) < 1e-9
    assert abs(model.yaw) < 1e-9
    assert abs(model.distance_traveled - 1.0) < 1e-6

    # In-place 90-deg CCW rotation: ds_R = +(pi/2)*(L/2), ds_L = -(pi/2)*(L/2)
    dphi_turn = ((math.pi / 2.0) * (0.2697 / 2.0)) / 0.034
    for _ in range(50):
        model.update_from_wheel_increments(-dphi_turn / 50.0, dphi_turn / 50.0, dt=0.02)

    assert abs(model.yaw - (math.pi / 2.0)) < 1e-5


def test_ekf_corrects_skid_steer_wheel_slip_with_imu():
    """
    Simulate a lane-change turn where 4WD skid-steer wheels overestimate yaw rate
    by 35% due to lateral slip, while the IMU measures true yaw & yaw rate.
    Verify EKF tracks true heading accurately and keeps covariance SPD.
    """
    ekf = ExtendedKalmanFilter2D()
    dt = 0.02
    true_v = 0.25
    true_w = 0.40
    true_x, true_y, true_yaw = 0.0, 0.0, 0.0

    for _ in range(100):  # 2.0 seconds
        mid = true_yaw + 0.5 * true_w * dt
        true_x += true_v * dt * math.cos(mid)
        true_y += true_v * dt * math.sin(mid)
        true_yaw = wrap_to_pi(true_yaw + true_w * dt)

        ekf.predict(dt)
        # Slipping wheels report exaggerated angular rate (1.35 * true_w)
        ekf.update_wheel_twist(v_meas=true_v, omega_meas=1.35 * true_w, var_v=0.0025, var_omega=0.09)
        # Accurate IMU reports true gyro & orientation
        ekf.update_imu(omega_z=true_w, var_omega=0.0004, yaw_meas=true_yaw, var_yaw=0.0025)

    assert abs(ekf.x[0] - true_x) < 0.02
    assert abs(ekf.x[1] - true_y) < 0.02
    assert abs(wrap_to_pi(ekf.x[2] - true_yaw)) < 0.02

    # Covariance P must remain symmetric positive-definite
    assert np.allclose(ekf.P, ekf.P.T, atol=1e-9)
    eigvals = np.linalg.eigvalsh(ekf.P)
    assert np.all(eigvals > 0.0)
