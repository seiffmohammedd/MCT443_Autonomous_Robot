"""Camera lane follower: steer from the lane the camera sees.

This node drives the robot directly from perception. It publishes
``/cmd_vel`` itself; Nav2 is not used in this mode.

Steering law (Stanley), every ``control_rate`` tick::

    w = -k_heading * (psi + atan2(k_lateral * e, v + v_soft))
    v = cruise_speed, reduced while turning hard

where ``e`` is the sideways error (m, + = robot left of where it should be)
and ``psi`` the heading error (rad, + = robot turned left). Where ``e`` and
``psi`` come from depends on the phase:

1. **Following a lane (camera):** ``e = /lane/offset`` and
   ``psi = /lane/heading_error``. Whatever lane the camera sees is the lane
   we follow.
2. **Changing lanes (odometry), Task 2:** when ``/obstacle/detected`` goes
   false -> true, the robot drives a smooth S-curve one lane width sideways
   over ``lane_change_distance`` metres, measured in a "lane frame" fixed at
   the moment of the switch (start point and lane direction taken from the
   camera). ``e`` and ``psi`` come from ``/odometry/filtered`` against that
   curve. The camera is ignored here, because while the robot crosses the
   middle tape it sees the old lane, the new lane or half of each.
   When the curve is done the robot is on the new lane's centre and goes
   back to phase 1.
3. **Lane lost:** if ``/lane/detected`` is false, the robot holds the last
   known lane direction (odometry yaw) at ``lost_lane_speed``, and stops
   only after ``lost_lane_timeout`` seconds without a lane.

Distance driven and the finish line also come from odometry.

Published for debugging: ``/navigation/current_lane`` (String),
``/lane_follower/lateral_error``, ``/lane_follower/heading_error`` (Float32)
and ``/lane_follower/phase`` (String: follow / change / lost / stopped).
"""
import math

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, Float32, String

RIGHT, LEFT = 0, 1
LANE_NAME = {RIGHT: 'right', LEFT: 'left'}


def wrap(angle):
    """Wrap an angle to [-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))


def yaw_from_quaternion(q):
    """Return the yaw of a geometry_msgs Quaternion."""
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class LaneFollower(Node):
    """Stanley lane follower with obstacle-triggered lane changes."""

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
        self.lost_lane_speed = p('lost_lane_speed', 0.15).value
        self.lost_lane_timeout = p('lost_lane_timeout', 3.0).value
        self.perception_timeout = p('perception_timeout', 0.5).value

        # perception state
        self.offset = None
        self.heading_error = 0.0
        self.lane_detected = False
        self.lane_stamp = None
        self.last_seen = None
        self.obstacle_active = False
        self.obstacle_distance = math.inf

        # odometry state
        self.x = None
        self.y = 0.0
        self.yaw = 0.0
        self.dist = 0.0
        self.last_xy = None
        self.lane_yaw = None   # lane direction in odom, learned from the camera

        # lane-change state (lane frame fixed at the switch)
        self.lane = self.start_lane
        self.change = None     # dict while a lane change is running
        self.done = False

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.lane_pub = self.create_publisher(String, '/navigation/current_lane', 10)
        self.phase_pub = self.create_publisher(String, '/lane_follower/phase', 10)
        self.e_pub = self.create_publisher(Float32, '/lane_follower/lateral_error', 10)
        self.h_pub = self.create_publisher(Float32, '/lane_follower/heading_error', 10)
        sub = self.create_subscription
        sub(Float32, '/lane/offset', self.on_offset, 10)
        sub(Float32, '/lane/heading_error', self.on_heading, 10)
        sub(Bool, '/lane/detected', self.on_detected, 10)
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

    def camera_ok(self):
        """Return True if a fresh lane measurement is available."""
        return (self.lane_stamp is not None and self.lane_detected
                and self.offset is not None
                and self.now() - self.lane_stamp < self.perception_timeout)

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
            if self.change is None:
                # Lane direction in odom = robot yaw - heading error.
                self.lane_yaw = wrap(self.yaw - self.heading_error)

    def on_obstacle_distance(self, msg):
        """Store the filtered ToF distance."""
        self.obstacle_distance = float(msg.data)

    def on_obstacle(self, msg):
        """Start one lane change per new obstacle (false -> true)."""
        rising = bool(msg.data) and not self.obstacle_active
        self.obstacle_active = bool(msg.data)
        if not rising or self.task != 2 or self.done or self.x is None:
            return
        if self.change is not None:
            return   # already changing lanes
        new_lane = LEFT if self.lane == RIGHT else RIGHT
        yaw0 = self.lane_yaw if self.lane_yaw is not None else self.yaw
        # Lateral position of the robot in the lane frame at the switch:
        # the camera offset if we have it (0 = on the lane centre).
        l0 = self.offset if self.camera_ok() else 0.0
        self.change = {
            'x0': self.x, 'y0': self.y, 'yaw0': yaw0,
            'l_start': l0,                                       # where we are
            'shift': (new_lane - self.lane) * self.lane_width,   # + = left
        }
        self.get_logger().info(
            f'Obstacle {self.obstacle_distance:.2f} m ahead: changing to the '
            f'{LANE_NAME[new_lane]} lane over {self.lane_change_distance:.2f} m '
            f'(odometry S-curve)')
        self.lane = new_lane

    def on_odom(self, msg):
        """Store pose and accumulate distance driven."""
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        if self.last_xy is not None:
            self.dist += math.hypot(x - self.last_xy[0], y - self.last_xy[1])
        self.last_xy = (x, y)
        self.x, self.y = x, y
        self.yaw = yaw_from_quaternion(msg.pose.pose.orientation)

    # ------------------------------------------------------------ control
    def publish_cmd(self, v, w, phase):
        """Publish a velocity command and the current phase."""
        cmd = Twist()
        cmd.linear.x = float(v)
        cmd.angular.z = float(w)
        self.cmd_pub.publish(cmd)
        self.phase_pub.publish(String(data=phase))

    def steer(self, e, psi, phase):
        """Apply the Stanley law and publish."""
        v = self.cruise_speed
        w = -self.k_heading * (psi + math.atan2(self.k_lateral * e, v + self.v_soft))
        w = max(-self.max_angular, min(self.max_angular, w))
        v = max(self.min_speed,
                self.cruise_speed * (1.0 - 0.6 * abs(w) / self.max_angular))
        self.publish_cmd(v, w, phase)
        self.e_pub.publish(Float32(data=float(e)))
        self.h_pub.publish(Float32(data=float(psi)))

    def lane_change_errors(self):
        """Return (e, psi, finished) against the odometry S-curve."""
        c = self.change
        cy, sy = math.cos(c['yaw0']), math.sin(c['yaw0'])
        dx, dy = self.x - c['x0'], self.y - c['y0']
        s_along = dx * cy + dy * sy                 # metres along the lane
        lateral = c['l_start'] - dx * sy + dy * cy  # metres left of old centre
        s = s_along / self.lane_change_distance
        if s >= 1.0:
            return 0.0, 0.0, True
        s = max(s, 0.0)
        ref = c['shift'] * 0.5 * (1.0 - math.cos(math.pi * s))
        slope = (c['shift'] * 0.5 * math.pi / self.lane_change_distance
                 * math.sin(math.pi * s))
        e = lateral - ref
        psi = wrap(self.yaw - c['yaw0']) - math.atan(slope)
        return e, psi, False

    def control(self):
        """Compute and publish /cmd_vel."""
        self.lane_pub.publish(String(data=LANE_NAME[self.lane]))
        if self.done:
            self.publish_cmd(0.0, 0.0, 'stopped')
            return
        if self.x is not None and self.x >= self.track_length:
            self.done = True
            self.publish_cmd(0.0, 0.0, 'stopped')
            self.get_logger().info('Finish line reached, stopping')
            return

        # Phase 2: lane change on odometry.
        if self.change is not None and self.x is not None:
            e, psi, finished = self.lane_change_errors()
            if not finished:
                self.steer(e, psi, 'change')
                return
            self.change = None
            self.get_logger().info(
                f'Lane change done, following the {LANE_NAME[self.lane]} lane '
                'with the camera')

        # Phase 1: follow the lane the camera sees.
        if self.camera_ok():
            self.steer(self.offset, self.heading_error, 'follow')
            return

        # Phase 3: lane lost - hold the lane direction, then stop.
        now = self.now()
        if (self.last_seen is not None and self.lane_yaw is not None
                and now - self.last_seen < self.lost_lane_timeout):
            w = -self.k_heading * wrap(self.yaw - self.lane_yaw)
            w = max(-self.max_angular, min(self.max_angular, w))
            self.publish_cmd(self.lost_lane_speed, w, 'lost')
            self.get_logger().warn('Lane not in view, holding heading',
                                   throttle_duration_sec=1.0)
        else:
            self.publish_cmd(0.0, 0.0, 'stopped')
            self.get_logger().warn('No lane in view, waiting',
                                   throttle_duration_sec=2.0)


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
            node.publish_cmd(0.0, 0.0, 'stopped')
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
