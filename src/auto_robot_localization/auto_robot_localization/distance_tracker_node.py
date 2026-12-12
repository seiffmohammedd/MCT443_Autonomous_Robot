"""
Helper node used when ekf_backend:=robot_localization so that
/localization/distance_traveled is published consistently in both EKF modes.
"""
import math
from typing import Optional, Tuple

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from std_msgs.msg import Float32


class DistanceTrackerNode(Node):

    def __init__(self):
        super().__init__('distance_tracker')
        self.declare_parameter('odom_topic', '/odometry/filtered')
        self.declare_parameter('distance_topic', '/localization/distance_traveled')

        odom_topic = str(self.get_parameter('odom_topic').value)
        dist_topic = str(self.get_parameter('distance_topic').value)

        self._prev_xy: Optional[Tuple[float, float]] = None
        self._distance = 0.0

        self.pub_dist = self.create_publisher(Float32, dist_topic, 10)
        self.create_subscription(Odometry, odom_topic, self.on_odom, 20)

    def on_odom(self, msg: Odometry) -> None:
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        if self._prev_xy is not None:
            step = math.hypot(x - self._prev_xy[0], y - self._prev_xy[1])
            if step < 1.0:
                self._distance += step
        self._prev_xy = (x, y)
        self.pub_dist.publish(Float32(data=float(self._distance)))


def main(args=None):
    rclpy.init(args=args)
    node = DistanceTrackerNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
