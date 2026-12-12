"""
ROS 2 Node: Wheel Joint States -> Raw Differential-Drive Odometry (/odom_raw).

Subscribes:
  /joint_states  sensor_msgs/msg/JointState  (Gazebo or encoder bridge)

Publishes:
  /odom_raw      nav_msgs/msg/Odometry       (with populated 6x6 covariances)

Matches the robot geometry in auto_robot.urdf (4-wheel differential drive:
wheel_radius = 0.034 m, wheel_separation = 0.2697 m) and the topic naming in
Plan.pdf (/odom_raw).
"""
import math
from typing import Dict, List, Optional

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState

from auto_robot_localization.kinematics import WheelOdometryModel, yaw_to_quaternion


class WheelOdometryNode(Node):

    def __init__(self):
        super().__init__('wheel_odometry')

        p = self.declare_parameter
        p('joint_states_topic', '/joint_states')
        p('odom_raw_topic', '/odom_raw')
        p('odom_frame', 'odom')
        p('base_frame', 'base_link')
        p('wheel_radius', 0.034)
        p('wheel_separation', 0.2697)
        p('left_wheel_joints', ['front_left_wheel_joint', 'rear_left_wheel_joint'])
        p('right_wheel_joints', ['front_right_wheel_joint', 'rear_right_wheel_joint'])
        p('initial_x', 0.0)
        p('initial_y', 0.0)
        p('initial_yaw', 0.0)
        # Covariances: 4WD skid-steer has tight forward velocity, higher yaw slip
        p('pose_cov_xy', 0.02)
        p('pose_cov_yaw', 0.12)
        p('twist_cov_vx', 0.0025)
        p('twist_cov_vy', 0.0025)
        p('twist_cov_wz', 0.09)

        g = lambda name: self.get_parameter(name).value
        self.odom_frame = str(g('odom_frame'))
        self.base_frame = str(g('base_frame'))
        self.left_joints: List[str] = list(g('left_wheel_joints'))
        self.right_joints: List[str] = list(g('right_wheel_joints'))

        self.model = WheelOdometryModel(
            wheel_radius=float(g('wheel_radius')),
            wheel_separation=float(g('wheel_separation')),
            initial_x=float(g('initial_x')),
            initial_y=float(g('initial_y')),
            initial_yaw=float(g('initial_yaw')),
        )

        self.pose_cov = [0.0] * 36
        self.pose_cov[0] = float(g('pose_cov_xy'))
        self.pose_cov[7] = float(g('pose_cov_xy'))
        self.pose_cov[14] = 1e6
        self.pose_cov[21] = 1e6
        self.pose_cov[28] = 1e6
        self.pose_cov[35] = float(g('pose_cov_yaw'))

        self.twist_cov = [0.0] * 36
        self.twist_cov[0] = float(g('twist_cov_vx'))
        self.twist_cov[7] = float(g('twist_cov_vy'))
        self.twist_cov[14] = 1e6
        self.twist_cov[21] = 1e6
        self.twist_cov[28] = 1e6
        self.twist_cov[35] = float(g('twist_cov_wz'))

        self._prev_pos: Optional[Dict[str, float]] = None
        self._prev_time_sec: Optional[float] = None

        in_topic = str(g('joint_states_topic'))
        out_topic = str(g('odom_raw_topic'))
        self.create_subscription(JointState, in_topic, self.on_joint_states, 20)
        self.pub_odom = self.create_publisher(Odometry, out_topic, 20)

        self.get_logger().info(
            f'Wheel odometry started ({in_topic} -> {out_topic}, '
            f'r={self.model.r:.3f} m, L={self.model.L:.4f} m)'
        )

    def _stamp_to_sec(self, stamp) -> float:
        t = float(stamp.sec) + 1e-9 * float(stamp.nanosec)
        if t <= 0.0:
            t = self.get_clock().now().nanoseconds * 1e-9
        return t

    def on_joint_states(self, msg: JointState) -> None:
        if not msg.name or len(msg.position) < len(msg.name):
            return

        pos_map = {name: msg.position[i] for i, name in enumerate(msg.name)}
        vel_map = (
            {name: msg.velocity[i] for i, name in enumerate(msg.name)}
            if len(msg.velocity) >= len(msg.name)
            else {}
        )

        left_present = [j for j in self.left_joints if j in pos_map]
        right_present = [j for j in self.right_joints if j in pos_map]
        if not left_present or not right_present:
            return

        now_sec = self._stamp_to_sec(msg.header.stamp)

        if self._prev_pos is None or self._prev_time_sec is None:
            self._prev_pos = pos_map
            self._prev_time_sec = now_sec
            return

        dt = now_sec - self._prev_time_sec
        if dt <= 1e-5:
            return
        if dt > 1.0:
            # Simulation reset or large pause: re-synchronize without jump
            self._prev_pos = pos_map
            self._prev_time_sec = now_sec
            return

        dphi_left = sum(pos_map[j] - self._prev_pos.get(j, pos_map[j]) for j in left_present) / len(left_present)
        dphi_right = sum(pos_map[j] - self._prev_pos.get(j, pos_map[j]) for j in right_present) / len(right_present)

        omega_left = None
        omega_right = None
        if vel_map:
            wl = [vel_map[j] for j in left_present if j in vel_map and math.isfinite(vel_map[j])]
            wr = [vel_map[j] for j in right_present if j in vel_map and math.isfinite(vel_map[j])]
            if wl and wr:
                omega_left = sum(wl) / len(wl)
                omega_right = sum(wr) / len(wr)

        self._prev_pos = pos_map
        self._prev_time_sec = now_sec

        x, y, yaw, vx, wz = self.model.update_from_wheel_increments(
            dphi_left, dphi_right, dt, omega_left=omega_left, omega_right=omega_right
        )

        odom = Odometry()
        odom.header.stamp = msg.header.stamp if (msg.header.stamp.sec or msg.header.stamp.nanosec) else self.get_clock().now().to_msg()
        odom.header.frame_id = self.odom_frame
        odom.child_frame_id = self.base_frame

        odom.pose.pose.position.x = x
        odom.pose.pose.position.y = y
        odom.pose.pose.position.z = 0.0
        qx, qy, qz, qw = yaw_to_quaternion(yaw)
        odom.pose.pose.orientation.x = qx
        odom.pose.pose.orientation.y = qy
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw
        odom.pose.covariance = self.pose_cov

        odom.twist.twist.linear.x = vx
        odom.twist.twist.linear.y = 0.0
        odom.twist.twist.angular.z = wz
        odom.twist.covariance = self.twist_cov

        self.pub_odom.publish(odom)


def main(args=None):
    rclpy.init(args=args)
    node = WheelOdometryNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
