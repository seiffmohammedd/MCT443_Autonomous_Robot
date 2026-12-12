"""
Pure kinematic models and 2D angle/quaternion helpers (no ROS dependencies).

Kept separate from ROS nodes so the mathematical models can be unit-tested
directly with pytest and explained clearly during code review.
"""
import math
from typing import Tuple


def wrap_to_pi(angle: float) -> float:
    """Wrap an angle in radians to the interval (-pi, pi]."""
    wrapped = (angle + math.pi) % (2.0 * math.pi) - math.pi
    return math.pi if wrapped == -math.pi else wrapped


def yaw_to_quaternion(yaw: float) -> Tuple[float, float, float, float]:
    """Convert planar yaw angle [rad] to quaternion (x, y, z, w)."""
    half = 0.5 * yaw
    return (0.0, 0.0, math.sin(half), math.cos(half))


def quaternion_to_yaw(x: float, y: float, z: float, w: float) -> float:
    """Extract planar yaw angle [rad] (ZYX Euler) from quaternion (x, y, z, w)."""
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


class WheelOdometryModel:
    """
    2D Differential-Drive / 4WD Skid-Steer Wheel Odometry Model.

    Parameters match auto_robot.urdf:
      - wheel_radius     r = 0.034 m
      - wheel_separation L = 0.2697 m

    Equations (Runge-Kutta 2nd-order midpoint integration):
      ds_L = r * dphi_L,   ds_R = r * dphi_R
      ds   = (ds_R + ds_L) / 2
      dtheta = (ds_R - ds_L) / L
      x_{k} = x_{k-1} + ds * cos(theta_{k-1} + dtheta / 2)
      y_{k} = y_{k-1} + ds * sin(theta_{k-1} + dtheta / 2)
      theta_{k} = wrap_to_pi(theta_{k-1} + dtheta)
    """

    def __init__(
        self,
        wheel_radius: float = 0.034,
        wheel_separation: float = 0.2697,
        initial_x: float = 0.0,
        initial_y: float = 0.0,
        initial_yaw: float = 0.0,
    ):
        self.r = float(wheel_radius)
        self.L = float(wheel_separation)
        self.x = float(initial_x)
        self.y = float(initial_y)
        self.yaw = wrap_to_pi(float(initial_yaw))
        self.vx = 0.0
        self.wz = 0.0
        self.distance_traveled = 0.0

    def reset(self, x: float = 0.0, y: float = 0.0, yaw: float = 0.0) -> None:
        """Reset integrated pose and cumulative distance."""
        self.x = float(x)
        self.y = float(y)
        self.yaw = wrap_to_pi(float(yaw))
        self.vx = 0.0
        self.wz = 0.0
        self.distance_traveled = 0.0

    def update_from_wheel_increments(
        self,
        dphi_left: float,
        dphi_right: float,
        dt: float,
        omega_left: float = None,
        omega_right: float = None,
    ) -> Tuple[float, float, float, float, float]:
        """
        Integrate wheel angular increments [rad] over time step dt [s].

        If instantaneous wheel angular velocities (omega_left, omega_right) [rad/s]
        are provided, they are used for smoother twist (vx, wz); otherwise finite
        differences (ds / dt, dtheta / dt) are used.
        """
        if dt <= 0.0:
            return (self.x, self.y, self.yaw, self.vx, self.wz)

        ds_left = self.r * dphi_left
        ds_right = self.r * dphi_right

        ds = 0.5 * (ds_right + ds_left)
        dyaw = (ds_right - ds_left) / self.L

        mid_yaw = self.yaw + 0.5 * dyaw
        self.x += ds * math.cos(mid_yaw)
        self.y += ds * math.sin(mid_yaw)
        self.yaw = wrap_to_pi(self.yaw + dyaw)
        self.distance_traveled += abs(ds)

        if omega_left is not None and omega_right is not None:
            v_left = self.r * omega_left
            v_right = self.r * omega_right
            self.vx = 0.5 * (v_right + v_left)
            self.wz = (v_right - v_left) / self.L
        else:
            self.vx = ds / dt
            self.wz = dyaw / dt

        return (self.x, self.y, self.yaw, self.vx, self.wz)
