"""
Pure-Python / NumPy 2D Extended Kalman Filter (EKF) for Planar Mobile Robot.

State vector (5x1):
  x = [px, py, theta, v, omega]^T
    px, py : 2D position in odom frame [m]
    theta  : heading (yaw) in odom frame [rad], wrapped to (-pi, pi]
    v      : forward linear velocity in base_link frame [m/s]
    omega  : yaw angular velocity [rad/s]

Sensors fused:
  1. Wheel Odometry (/odom_raw): accurate forward speed v, noisy yaw rate omega
     (due to 4-wheel skid-steer lateral slip during lane changes).
  2. Conditioned IMU (/imu/data): accurate yaw rate omega_z and heading theta.
"""
import math
from typing import Optional
import numpy as np

from auto_robot_localization.kinematics import wrap_to_pi


class ExtendedKalmanFilter2D:
    """5-state planar Extended Kalman Filter with Joseph-form covariance updates."""

    def __init__(
        self,
        initial_x: float = 0.0,
        initial_y: float = 0.0,
        initial_yaw: float = 0.0,
        sigma_accel_linear: float = 0.8,
        sigma_accel_angular: float = 2.0,
    ):
        self.x = np.array(
            [float(initial_x), float(initial_y), wrap_to_pi(float(initial_yaw)), 0.0, 0.0],
            dtype=np.float64,
        )
        self.P = np.diag([1e-3, 1e-3, 1e-3, 0.05, 0.05]).astype(np.float64)
        self.sigma_a = float(sigma_accel_linear)
        self.sigma_alpha = float(sigma_accel_angular)
        self.distance_traveled = 0.0

    def predict(self, dt: float) -> None:
        """
        EKF Time Update (Prediction) over interval dt [s].

        Nonlinear midpoint motion model:
          alpha = theta + 0.5 * omega * dt
          px'   = px + v * dt * cos(alpha)
          py'   = py + v * dt * sin(alpha)
          theta'= wrap_to_pi(theta + omega * dt)
          v'    = v
          omega'= omega
        """
        if dt <= 0.0:
            return

        px, py, theta, v, omega = self.x
        alpha = theta + 0.5 * omega * dt
        cos_a = math.cos(alpha)
        sin_a = math.sin(alpha)

        dx = v * dt * cos_a
        dy = v * dt * sin_a

        # State prediction x_{k|k-1} = f(x_{k-1}, dt)
        self.x[0] = px + dx
        self.x[1] = py + dy
        self.x[2] = wrap_to_pi(theta + omega * dt)
        self.distance_traveled += math.hypot(dx, dy)

        # Analytical Jacobian F_k = df / dx
        F = np.eye(5, dtype=np.float64)
        F[0, 2] = -v * dt * sin_a
        F[0, 3] = dt * cos_a
        F[0, 4] = -0.5 * v * (dt * dt) * sin_a
        F[1, 2] = v * dt * cos_a
        F[1, 3] = dt * sin_a
        F[1, 4] = 0.5 * v * (dt * dt) * cos_a
        F[2, 4] = dt

        # Process noise covariance Q(dt)
        pos_var = (0.5 * self.sigma_a * dt * dt) ** 2 + 1e-7
        yaw_var = (0.5 * self.sigma_alpha * dt * dt) ** 2 + 1e-7
        vel_var = (self.sigma_a * dt) ** 2 + 1e-5
        omg_var = (self.sigma_alpha * dt) ** 2 + 1e-5
        Q = np.diag([pos_var, pos_var, yaw_var, vel_var, omg_var])

        # Covariance prediction P_{k|k-1} = F P F^T + Q
        self.P = F @ self.P @ F.T + Q

    def _joseph_update(self, H: np.ndarray, innovation: np.ndarray, R: np.ndarray) -> None:
        """Standard Kalman gain + Joseph-form covariance update for numerical stability."""
        S = H @ self.P @ H.T + R
        K = self.P @ H.T @ np.linalg.inv(S)

        self.x = self.x + K @ innovation
        self.x[2] = wrap_to_pi(float(self.x[2]))

        I_KH = np.eye(5, dtype=np.float64) - K @ H
        self.P = I_KH @ self.P @ I_KH.T + K @ R @ K.T

    def update_wheel_twist(
        self,
        v_meas: float,
        omega_meas: float,
        var_v: float = 0.0025,
        var_omega: float = 0.09,
    ) -> None:
        """
        EKF Measurement Update from Wheel Odometry (/odom_raw):
          z = [v_wheel, omega_wheel]^T,  H = [[0,0,0,1,0], [0,0,0,0,1]]
        """
        H = np.array(
            [
                [0.0, 0.0, 0.0, 1.0, 0.0],
                [0.0, 0.0, 0.0, 0.0, 1.0],
            ],
            dtype=np.float64,
        )
        z = np.array([float(v_meas), float(omega_meas)], dtype=np.float64)
        innovation = z - (H @ self.x)
        R = np.diag([max(float(var_v), 1e-6), max(float(var_omega), 1e-6)])
        self._joseph_update(H, innovation, R)

    def update_imu(
        self,
        omega_z: float,
        var_omega: float = 0.0004,
        yaw_meas: Optional[float] = None,
        var_yaw: float = 0.0025,
    ) -> None:
        """
        EKF Measurement Update from IMU (/imu/data).
        Fuses both [yaw, omega_z] when orientation is valid, or [omega_z] alone
        if running in gyro-only mode.
        """
        if yaw_meas is not None and math.isfinite(yaw_meas):
            H = np.array(
                [
                    [0.0, 0.0, 1.0, 0.0, 0.0],
                    [0.0, 0.0, 0.0, 0.0, 1.0],
                ],
                dtype=np.float64,
            )
            inn_yaw = wrap_to_pi(float(yaw_meas) - float(self.x[2]))
            inn_wz = float(omega_z) - float(self.x[4])
            innovation = np.array([inn_yaw, inn_wz], dtype=np.float64)
            R = np.diag([max(float(var_yaw), 1e-6), max(float(var_omega), 1e-6)])
            self._joseph_update(H, innovation, R)
        else:
            H = np.array([[0.0, 0.0, 0.0, 0.0, 1.0]], dtype=np.float64)
            innovation = np.array([float(omega_z) - float(self.x[4])], dtype=np.float64)
            R = np.array([[max(float(var_omega), 1e-6)]], dtype=np.float64)
            self._joseph_update(H, innovation, R)
