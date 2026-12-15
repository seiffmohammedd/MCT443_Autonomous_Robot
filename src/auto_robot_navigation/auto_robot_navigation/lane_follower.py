"""Camera lane follower: steer from the lane the camera sees.

This node drives the robot directly from perception. It publishes
``/cmd_vel`` itself; Nav2 is not used in this mode.

Steering law (Stanley), every ``control_rate`` tick::

    w = -k_heading * (psi + atan2(k_lateral * e, v + v_soft))
    v = cruise_speed, reduced while turning hard

where ``e`` is the sideways error (m, + = robot left of where it should be)
and ``psi`` the heading error (rad, + = robot turned left).

Why camera + odometry together
------------------------------
The camera tells us where the lane is, but its numbers arrive late (image
processing, smoothing, 15 Hz) and a little noisy. Steering straight from
late numbers makes the robot over-correct and weave (S-curves). So:

* The camera is used to *locate the lane* in the odometry frame: the lane
  direction (``yaw - heading_error``) and the lane centre's sideways
  position (``robot lateral - offset``). On a straight lane both are
  constants, so they are low-pass filtered; a late camera frame barely
  changes them. A camera reading far from the filtered lane (more than
  ``camera_gate``) is ignored, unless it persists for ``relock_time``.
* The robot's own position and heading relative to that lane come from
  ``/odometry/filtered`` (wheels + IMU), which is fast and smooth. ``e``
  and ``psi`` are computed from it every tick.

Phases:

1. **follow:** keep ``e`` = 0 on the lane centre the camera found.
2. **change (Task 2):** when ``/obstacle/detected`` goes false -> true, the
   target slides one lane width sideways along a smooth S-curve over
   ``lane_change_distance`` metres. Camera updates are paused (it sees half
   of each lane while crossing the middle tape). At the end the target
   simply stays on the new lane's centre and the camera takes over again;
   there is no jump at the handover.
3. **lost:** no lane seen: keep following the last known lane on odometry
   at ``lost_lane_speed``; stop after ``lost_lane_timeout`` seconds.

Distance driven and the finish line also come from odometry.

Published for debugging: ``/navigation/current_lane`` (String),
``/lane_follower/lateral_error``, ``/lane_follower/heading_error`` (Float32)
and ``/lane_follower/phase`` (String: follow / change / lost / stopped).
"""
from collections import deque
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
        """Declare parameters, publishers and subscriptions."""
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
        self.k_lateral = p('k_lateral', 1.0).value           # Stanley gain
        self.v_soft = p('v_soft', 0.1).value                 # m/s, keeps atan soft
        # camera filtering
        self.centre_filter_time = p('centre_filter_time', 0.5).value    # s
        self.heading_filter_time = p('heading_filter_time', 2.0).value  # s
        self.camera_gate = p('camera_gate', 0.12).value      # m
        self.relock_time = p('relock_time', 1.0).value       # s
        self.camera_delay = p('camera_delay', 0.25).value    # s, image -> topic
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
        self.history = deque(maxlen=100)   # (t, x, y, yaw), for camera delay

        # lane estimate in odom (from the camera, filtered)
        self.lane_yaw = None    # lane direction
        self.centre = None      # lane centre, metres left of the odom origin
        self.reject_since = None

        # lane-change state
        self.lane = self.start_lane
        self.change = None      # dict while a lane change is running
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

    def lateral(self, x=None, y=None):
        """Return the sideways position across the lane (m, + = left)."""
        x = self.x if x is None else x
        y = self.y if y is None else y
        return -x * math.sin(self.lane_yaw) + y * math.cos(self.lane_yaw)

    def pose_at(self, t):
        """Return the odometry (x, y, yaw) closest to time t."""
        best = None
        for sample in self.history:
            if best is None or abs(sample[0] - t) < abs(best[0] - t):
                best = sample
        if best is None:
            return self.x, self.y, self.yaw
        return best[1], best[2], best[3]

    def along(self):
        """Return the robot's position along the lane (m)."""
        return self.x * math.cos(self.lane_yaw) + self.y * math.sin(self.lane_yaw)

    # ------------------------------------------------------------ inputs
    def on_offset(self, msg):
        """Store the camera's lateral offset (m, + = robot left of centre)."""
        self.offset = float(msg.data)

    def on_heading(self, msg):
        """Store the camera's heading error (rad, + = robot turned left)."""
        self.heading_error = float(msg.data)

    def on_detected(self, msg):
        """Store whether the camera sees the lane; update the lane estimate."""
        now = self.now()
        dt = 0.0 if self.lane_stamp is None else min(now - self.lane_stamp, 0.5)
        self.lane_detected = bool(msg.data)
        self.lane_stamp = now
        if not self.lane_detected or self.offset is None or self.x is None:
            return
        self.last_seen = now
        if self.change is not None:
            return   # crossing the middle tape: the camera is not trusted
        self.update_lane_estimate(dt)

    def update_lane_estimate(self, dt):
        """Blend one camera frame into the filtered lane direction and centre.

        The frame shows the lane as it was ``camera_delay`` seconds ago, so
        it is compared with where the robot was then, not where it is now.
        """
        x, y, yaw = self.pose_at(self.now() - self.camera_delay)
        yaw_meas = wrap(yaw - self.heading_error)
        if self.lane_yaw is None:
            self.lane_yaw = yaw_meas
        else:
            a = 1.0 - math.exp(-dt / max(self.heading_filter_time, 1e-3))
            # Turn the lane line about the point beside the robot (not about
            # the odom origin, metres behind), so the robot's sideways error
            # does not jump when the direction is refined.
            if self.centre is not None:
                s_along = self.along()
                px = s_along * math.cos(self.lane_yaw) - self.centre * math.sin(self.lane_yaw)
                py = s_along * math.sin(self.lane_yaw) + self.centre * math.cos(self.lane_yaw)
            self.lane_yaw = wrap(self.lane_yaw + a * wrap(yaw_meas - self.lane_yaw))
            if self.centre is not None:
                self.centre = self.lateral(px, py)

        centre_meas = self.lateral(x, y) - self.offset
        if self.centre is None:
            self.centre = centre_meas
            return
        if abs(centre_meas - self.centre) > self.camera_gate:
            # Far from where the lane should be: probably a wrong line.
            # Accept it only if it persists (the lane estimate was wrong).
            now = self.now()
            if self.reject_since is None:
                self.reject_since = now
            if now - self.reject_since < self.relock_time:
                return
            self.get_logger().warn(
                f'Camera lane centre moved {centre_meas - self.centre:+.2f} m, '
                're-locking on it')
            self.centre = centre_meas
            self.reject_since = None
            return
        self.reject_since = None
        a = 1.0 - math.exp(-dt / max(self.centre_filter_time, 1e-3))
        self.centre += a * (centre_meas - self.centre)

    def on_obstacle_distance(self, msg):
        """Store the filtered ToF distance."""
        self.obstacle_distance = float(msg.data)

    def on_obstacle(self, msg):
        """Start one lane change per new obstacle (false -> true)."""
        rising = bool(msg.data) and not self.obstacle_active
        self.obstacle_active = bool(msg.data)
        if not rising or self.task != 2 or self.done or self.centre is None:
            return
        if self.change is not None:
            return   # already changing lanes
        new_lane = LEFT if self.lane == RIGHT else RIGHT
        self.change = {
            's0': self.along(),
            'from': self.centre,
            'shift': (new_lane - self.lane) * self.lane_width,   # + = left
        }
        self.get_logger().info(
            f'Obstacle {self.obstacle_distance:.2f} m ahead: changing to the '
            f'{LANE_NAME[new_lane]} lane over {self.lane_change_distance:.2f} m')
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
        self.history.append((self.now(), x, y, self.yaw))

    # ------------------------------------------------------------ control
    def publish_cmd(self, v, w, phase):
        """Publish a velocity command and the current phase."""
        cmd = Twist()
        cmd.linear.x = float(v)
        cmd.angular.z = float(w)
        self.cmd_pub.publish(cmd)
        self.phase_pub.publish(String(data=phase))

    def steer(self, e, psi, phase, speed=None):
        """Apply the Stanley law and publish."""
        cruise = self.cruise_speed if speed is None else speed
        w = -self.k_heading * (psi + math.atan2(self.k_lateral * e, cruise + self.v_soft))
        w = max(-self.max_angular, min(self.max_angular, w))
        v = max(min(self.min_speed, cruise),
                cruise * (1.0 - 0.6 * abs(w) / self.max_angular))
        self.publish_cmd(v, w, phase)
        self.e_pub.publish(Float32(data=float(e)))
        self.h_pub.publish(Float32(data=float(psi)))

    def target(self):
        """Return (target lateral, target slope) and finish a lane change."""
        c = self.change
        if c is None:
            return self.centre, 0.0
        s = (self.along() - c['s0']) / self.lane_change_distance
        if s >= 1.0:
            # Done: the new lane's centre is the target from now on and the
            # camera refines it again. No jump, so no swing at the handover.
            self.centre = c['from'] + c['shift']
            self.change = None
            self.reject_since = None
            self.get_logger().info(
                f'Lane change done, following the {LANE_NAME[self.lane]} lane')
            return self.centre, 0.0
        s = max(s, 0.0)
        ref = c['from'] + c['shift'] * 0.5 * (1.0 - math.cos(math.pi * s))
        slope = (c['shift'] * 0.5 * math.pi / self.lane_change_distance
                 * math.sin(math.pi * s))
        return ref, slope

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
        if self.x is None or self.centre is None:
            self.publish_cmd(0.0, 0.0, 'stopped')
            self.get_logger().warn('Waiting for odometry and a first lane view',
                                   throttle_duration_sec=2.0)
            return

        ref, slope = self.target()
        e = self.lateral() - ref
        psi = wrap(self.yaw - self.lane_yaw) - math.atan(slope)
        if self.change is not None:
            self.steer(e, psi, 'change')
            return
        if self.camera_ok():
            self.steer(e, psi, 'follow')
            return

        # Lane not in view: keep going on odometry slowly, then stop.
        if self.last_seen is not None and self.now() - self.last_seen < self.lost_lane_timeout:
            self.steer(e, psi, 'lost', speed=self.lost_lane_speed)
            self.get_logger().warn('Lane not in view, following the last known lane',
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
