"""
ROS 2 Node: IMU Preprocessor & Frame/Covariance Conditioner (/imu -> /imu/data).

Subscribes:
  /imu       sensor_msgs/msg/Imu  (from Gazebo bridge or ESP32 bridge)

Publishes:
  /imu/data  sensor_msgs/msg/Imu  (normalized frame_id='imu_link', valid
                                   non-zero covariances, optional initial yaw
                                   alignment with odom frame)

Why this node is needed:
  1. Gazebo Harmonic stamps /imu with a scoped sensor name
     ('auto_robot/base_link/mpu6050_imu') instead of the URDF link 'imu_link',
     which would otherwise break TF2 lookups in robot_localization.
  2. Gazebo's default IMU plugin leaves all covariance matrices at 0.0, which
     causes numerical instability in Kalman filters unless populated.
  3. On physical MPU6050 hardware, power-on yaw has an arbitrary offset;
     zeroing the initial yaw aligns theta(t=0) = 0 with the odom frame.
"""
import math
from typing import Optional

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu

from auto_robot_localization.kinematics import quaternion_to_yaw, wrap_to_pi, yaw_to_quaternion


class ImuProcessorNode(Node):

    def __init__(self):
        super().__init__('imu_processor')

        p = self.declare_parameter
        p('input_topic', '/imu')
        p('output_topic', '/imu/data')
        p('frame_id', 'imu_link')
        p('zero_initial_yaw', True)
        p('gyro_bias_z', 0.0)
        p('orientation_yaw_variance', 0.0025)       # (0.05 rad)^2 ~ (2.9 deg)^2
        p('angular_velocity_z_variance', 0.0004)    # (0.02 rad/s)^2
        p('linear_acceleration_variance', 0.04)     # (0.20 m/s^2)^2

        g = lambda name: self.get_parameter(name).value
        self.frame_id = str(g('frame_id'))
        self.zero_initial_yaw = bool(g('zero_initial_yaw'))
        self.gyro_bias_z = float(g('gyro_bias_z'))
        self.var_yaw = float(g('orientation_yaw_variance'))
        self.var_wz = float(g('angular_velocity_z_variance'))
        self.var_acc = float(g('linear_acceleration_variance'))

        self._initial_yaw: Optional[float] = None

        in_topic = str(g('input_topic'))
        out_topic = str(g('output_topic'))
        self.create_subscription(Imu, in_topic, self.on_imu, qos_profile_sensor_data)
        self.pub_imu = self.create_publisher(Imu, out_topic, 20)

        self.get_logger().info(
            f'IMU processor started ({in_topic} -> {out_topic}, frame_id={self.frame_id})'
        )

    def on_imu(self, msg: Imu) -> None:
        q = msg.orientation
        norm_sq = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w
        has_valid_quat = norm_sq > 1e-6 and msg.orientation_covariance[0] != -1.0

        out = Imu()
        out.header.stamp = (
            msg.header.stamp
            if (msg.header.stamp.sec or msg.header.stamp.nanosec)
            else self.get_clock().now().to_msg()
        )
        out.header.frame_id = self.frame_id

        if has_valid_quat:
            raw_yaw = quaternion_to_yaw(q.x, q.y, q.z, q.w)
            if self.zero_initial_yaw:
                if self._initial_yaw is None:
                    self._initial_yaw = raw_yaw
                yaw = wrap_to_pi(raw_yaw - self._initial_yaw)
            else:
                yaw = raw_yaw
            qx, qy, qz, qw = yaw_to_quaternion(yaw)
            out.orientation.x = qx
            out.orientation.y = qy
            out.orientation.z = qz
            out.orientation.w = qw
            if msg.orientation_covariance[8] > 0.0:
                out.orientation_covariance = msg.orientation_covariance
            else:
                out.orientation_covariance = [
                    0.01, 0.0, 0.0,
                    0.0, 0.01, 0.0,
                    0.0, 0.0, self.var_yaw,
                ]
        else:
            # Gyro-only mode if hardware IMU does not provide orientation quaternion
            out.orientation.w = 1.0
            out.orientation_covariance = [-1.0] + [0.0] * 8

        out.angular_velocity.x = msg.angular_velocity.x
        out.angular_velocity.y = msg.angular_velocity.y
        wz = msg.angular_velocity.z - self.gyro_bias_z
        out.angular_velocity.z = wz if math.isfinite(wz) else 0.0

        if msg.angular_velocity_covariance[8] > 0.0:
            out.angular_velocity_covariance = msg.angular_velocity_covariance
        else:
            out.angular_velocity_covariance = [
                0.001, 0.0, 0.0,
                0.0, 0.001, 0.0,
                0.0, 0.0, self.var_wz,
            ]

        out.linear_acceleration = msg.linear_acceleration
        if msg.linear_acceleration_covariance[0] > 0.0:
            out.linear_acceleration_covariance = msg.linear_acceleration_covariance
        else:
            out.linear_acceleration_covariance = [
                self.var_acc, 0.0, 0.0,
                0.0, self.var_acc, 0.0,
                0.0, 0.0, self.var_acc,
            ]

        self.pub_imu.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = ImuProcessorNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
