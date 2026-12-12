"""
ROS2 node: ultrasonic (LaserScan stand-in) -> obstacle detection.

Subscribes:  /tof/scan  sensor_msgs/LaserScan
             /lane/index       std_msgs/Int8   (which lane the robot is in)
Publishes:   /obstacle/distance std_msgs/Float32  [m] filtered, inf = nothing in range
             /obstacle/detected std_msgs/Bool     true = obstacle closer than trigger_distance
             /obstacle/lane     std_msgs/Int8     lane of the obstacle (0 right, 1 left, -1 none)

The sensor looks straight ahead, so a detected obstacle is in the robot's current lane.
"""
import math
from collections import deque
import statistics

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32, Bool, Int8


class ObstacleFilter:
    """Pure logic (no ROS) so it can be unit-tested."""

    def __init__(self, trigger=0.8, hysteresis=0.10, window=5, confirm=3):
        self.trigger = trigger          # detect when closer than this
        self.hysteresis = hysteresis    # clear only when farther than trigger + this
        self.buf = deque(maxlen=window) # median filter window
        self.confirm = confirm          # consecutive readings needed to switch state
        self.detected = False
        self._count = 0

    @staticmethod
    def raw_distance(ranges, rmin, rmax):
        """Ultrasonic behaviour: nearest valid echo in the cone, inf if none."""
        valid = [r for r in ranges if math.isfinite(r) and rmin <= r <= rmax]
        return min(valid) if valid else math.inf

    def update(self, d):
        self.buf.append(d)
        dist = statistics.median(self.buf)

        want = dist < self.trigger if not self.detected else dist < self.trigger + self.hysteresis
        if want != self.detected:
            self._count += 1
            if self._count >= self.confirm:
                self.detected, self._count = want, 0
        else:
            self._count = 0
        return dist, self.detected


class ObstacleDetectionNode(Node):

    def __init__(self):
        super().__init__('obstacle_detection')
        self.declare_parameter('trigger_distance', 0.8)   # m
        self.declare_parameter('hysteresis', 0.10)        # m
        self.declare_parameter('median_window', 5)
        self.declare_parameter('confirm_count', 3)
        g = lambda n: self.get_parameter(n).value
        self.filt = ObstacleFilter(g('trigger_distance'), g('hysteresis'),
                                   g('median_window'), g('confirm_count'))
        self.lane = 0

        self.create_subscription(LaserScan, '/tof/scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Int8, '/lane/index', self.on_lane, 10)
        self.pub_dist = self.create_publisher(Float32, '/obstacle/distance', 10)
        self.pub_det = self.create_publisher(Bool, '/obstacle/detected', 10)
        self.pub_lane = self.create_publisher(Int8, '/obstacle/lane', 10)
        self.get_logger().info(f'Obstacle detection started (trigger {g("trigger_distance")} m)')

    def on_lane(self, m):
        self.lane = m.data

    def on_scan(self, msg):
        raw = ObstacleFilter.raw_distance(msg.ranges, msg.range_min, msg.range_max)
        was = self.filt.detected
        dist, det = self.filt.update(raw)

        self.pub_dist.publish(Float32(data=float(dist)))
        self.pub_det.publish(Bool(data=det))
        self.pub_lane.publish(Int8(data=self.lane if det else -1))
        if det != was:
            self.get_logger().info(
                f'Obstacle {"DETECTED" if det else "cleared"} at {dist:.2f} m (lane {self.lane})')


def main():
    rclpy.init()
    node = ObstacleDetectionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
