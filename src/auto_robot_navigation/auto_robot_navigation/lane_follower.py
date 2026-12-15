"""Camera lane follower: steer from the lane the camera sees.

This node drives the robot directly from perception. It publishes
``/cmd_vel`` itself; Nav2 is not used in this mode.

Steering (every ``control_rate`` tick)::

    e   = lateral error to the reference line (m, + = robot left of it)
    psi = heading error to the reference line (rad, + = robot turned left)
    w   = -k_heading * (psi + atan2(k_lateral * e, v + v_soft))   # Stanley
    v   = cruise_speed, reduced while turning hard

* ``e`` and ``psi`` come from ``/lane/offset`` and ``/lane/heading_error``.
  While following a lane, the reference line is the lane centre, so
  ``e = offset`` and ``psi = heading_error``.
* Lane change (Task 2): when ``/obstacle/detected`` goes false -> true, the
  reference line shifts smoothly by one lane width over
  ``lane_change_distance`` metres of driving (a cosine S-curve). The camera
  still measures the robot against the lane it is in (``/lane/index``), so
  the error is ``offset + (lane_index - start_index) * lane_width - shift``.
  The S-curve's slope is fed forward into ``psi`` so the robot starts
  turning as soon as the shift starts.
* Distance driven comes from ``/odometry/filtered`` (only used to time the
  S-curve and to stop at the finish line).
* If the camera loses the lane, the robot slows down and drives straight;
  after ``lost_lane_timeout`` seconds it stops.

Published for debugging: ``/navigation/current_lane`` (String),
``/lane_follower/lateral_error`` and ``/lane_follower/heading_error``
(Float32).
"""
import math

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, Float32, Int8, String

RIGHT, LEFT = 0, 1
LANE_NAME = {RIGHT: 'right', LEFT: 'left'}


class LaneFollower(Node):
    """Stanley-style lane follower with obstacle-triggered lane changes."""

    def __init__(self):
        super().__init__('lane_follower')
        p = self.declare_parameter
        self.task = p('task', 2).value
        self.lane_width = p('lane_width', 0.40).value
        self.start_lane = p('start_lane', RIGHT).value      # 0 right, 1 left
        self.track_length = p('track_length', 9.7).value    # m from spawn
        self.rate = p('control_rate', 20.0).value            # Hz
        # speed
        self.cruise_speed = p('cruise_speed', 0.30).value    # m/s
        self.min_speed = p('min_speed', 0.12).value          # m/s when turning hard
        self.max_angular = p('max_angular_vel', 1.0).value   # rad/s
        # steering gains
        self.k_heading = p('k_heading', 2.0).value           # rad/s per rad
        self.k_lateral = p('k_lateral', 2.5).value           # Stanley gain
        self.v_soft = p('v_soft', 0.1).value                 # m/s, keeps atan soft
        # lane change
        self.lane_change_distance = p('lane_change_distance', 1.2).value
        # lost lane
        self.lost_lane_speed = p('lost_lane_speed', 0.10).value
        self.lost_lane_timeout = p('lost_lane_timeout', 1.5).value
        self.perception_timeout = p('perception_timeout', 0.5).value

        # perception state
        self.offset = None
        self.heading_error = 0.0
        self.lane_detected = False
        self.lane_stamp = None
        self.lane_index = self.start_lane
        self.last_seen = None
        self.obstacle_active = False
        self.obstacle_distance = math.inf

        # odometry state
        self.x = None
        self.dist = 0.0
        self.last_xy = None

        # lane-change state
        self.target_lane = self.start_lane
        self.change_from = self.start_lane   # lane the current shift started in
        self.change_start_dist = None        # distance when the shift started
        self.shift_total = 0.0               # +W = towards left lane
        self.done = False

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.lane_pub = self.create_publisher(String, '/navigation/current_lane', 10)
        self.e_pub = self.create_publisher(Float32, '/lane_follower/lateral_error', 10)
        self.h_pub = self.create_publisher(Float32, '/lane_follower/heading_error', 10)
        sub = self.create_subscription
        sub(Float32, '/lane/offset', self.on_offset, 10)
        sub(Float32, '/lane/heading_error', self.on_heading, 10)
        sub(Bool, '/lane/detected', self.on_detected, 10)
        sub(Int8, '/lane/index', self.on_index, 10)
        sub(Bool, '/obstacle/detected', self.on_obstacle, 10)
        sub(Float32, '/obstacle/distance', self.on_obstacle_distance, 10)
        sub(Odometry, '/odometry/filtered', self.on_odom, 10)
        self.create_timer(1.0 / self.rate, self.control)

        self.get_logger().info(
            f'Lane follower: task {self.task}, start in {LANE_NAME[self.start_lane]} '
            f'lane, cruise {self.cruise_speed:.2f} m/s')

    # ------------------------------------------------------------ helpers
    def now(self):
        """Return ROS time in seconds."""
        return self.get_clock().now().nanoseconds * 1e-9

    def shift_progress(self):
        """Return (shift, slope) of the reference line at the current distance.

        The shift follows a cosine S-curve from 0 to ``shift_total`` over
        ``lane_change_distance``; slope is d(shift)/d(distance).
        """
        if self.change_start_dist is None:
            return self.shift_total, 0.0
        s = (self.dist - self.change_start_dist) / self.lane_change_distance
        if s >= 1.0:
            return self.shift_total, 0.0
        s = max(s, 0.0)
        shift = self.shift_total * 0.5 * (1.0 - math.cos(math.pi * s))
        slope = (self.shift_total * 0.5 * math.pi / self.lane_change_distance
                 * math.sin(math.pi * s))
        return shift, slope

    # ------------------------------------------------------------ inputs
    def on_offset(self, msg):
        """Store the camera's lateral offset (m, + = robot left of centre)."""
        self.offset = float(msg.data)

    def on_heading(self, msg):
        """Store the camera's heading error (rad, + = robot turned left)."""
        self.heading_error = float(msg.data)

    def on_detected(self, msg):
        """Store whether the camera sees the lane this frame."""
        self.lane_detected = bool(msg.data)
        self.lane_stamp = self.now()
        if self.lane_detected:
            self.last_seen = self.lane_stamp

    def on_index(self, msg):
        """Store which lane perception thinks the robot is in."""
        if int(msg.data) in LANE_NAME:
            self.lane_index = int(msg.data)

    def on_obstacle_distance(self, msg):
        """Store the filtered ToF distance."""
        self.obstacle_distance = float(msg.data)

    def on_obstacle(self, msg):
        """Start one lane change per new obstacle (false -> true)."""
        rising = bool(msg.data) and not self.obstacle_active
        self.obstacle_active = bool(msg.data)
        if not rising or self.task != 2 or self.done:
            return
        new_lane = LEFT if self.target_lane == RIGHT else RIGHT
        # Start the new S-curve from where the reference line is now.
        self.change_from = self.target_lane
        self.target_lane = new_lane
        self.shift_total = (new_lane - self.change_from) * self.lane_width
        self.change_start_dist = self.dist
        self.get_logger().info(
            f'Obstacle {self.obstacle_distance:.2f} m ahead: changing to the '
            f'{LANE_NAME[new_lane]} lane over {self.lane_change_distance:.2f} m')

    def on_odom(self, msg):
        """Accumulate distance driven (for the S-curve and the finish line)."""
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        if self.last_xy is not None:
            self.dist += math.hypot(x - self.last_xy[0], y - self.last_xy[1])
        self.last_xy = (x, y)
        self.x = x

    # ------------------------------------------------------------ control
    def publish_cmd(self, v, w):
        """Publish a velocity command."""
        cmd = Twist()
        cmd.linear.x = float(v)
        cmd.angular.z = float(w)
        self.cmd_pub.publish(cmd)

    def control(self):
        """Compute and publish /cmd_vel from the camera."""
        self.lane_pub.publish(String(data=LANE_NAME[self.target_lane]))
        if self.done:
            self.publish_cmd(0.0, 0.0)
            return
        if self.x is not None and self.x >= self.track_length:
            self.done = True
            self.publish_cmd(0.0, 0.0)
            self.get_logger().info('Finish line reached, stopping')
            return

        now = self.now()
        fresh = (self.lane_stamp is not None
                 and now - self.lane_stamp < self.perception_timeout)
        if not (fresh and self.lane_detected and self.offset is not None):
            # Lane lost: drive slowly and straight, then stop.
            if self.last_seen is not None and now - self.last_seen < self.lost_lane_timeout:
                self.publish_cmd(self.lost_lane_speed, 0.0)
            else:
                self.publish_cmd(0.0, 0.0)
                self.get_logger().warn('No lane in view, waiting',
                                       throttle_duration_sec=2.0)
            return

        # Error to the reference line, measured in the frame of the lane the
        # current shift started in.
        shift, slope = self.shift_progress()
        e = (self.offset + (self.lane_index - self.change_from) * self.lane_width
             - shift)
        psi = self.heading_error - math.atan(slope)
        if self.change_start_dist is not None and slope == 0.0 and \
                self.lane_index == self.target_lane:
            # Shift finished and the camera sees us in the new lane.
            self.change_from = self.target_lane
            self.shift_total = 0.0
            self.change_start_dist = None
            e = self.offset

        v = self.cruise_speed
        w = -self.k_heading * (psi + math.atan2(self.k_lateral * e, v + self.v_soft))
        w = max(-self.max_angular, min(self.max_angular, w))
        # Slow down when turning hard.
        v = max(self.min_speed, self.cruise_speed * (1.0 - 0.6 * abs(w) / self.max_angular))

        self.publish_cmd(v, w)
        self.e_pub.publish(Float32(data=float(e)))
        self.h_pub.publish(Float32(data=float(psi)))


def main(args=None):
    """Run the lane follower."""
    rclpy.init(args=args)
    node = LaneFollower()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.publish_cmd(0.0, 0.0)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
