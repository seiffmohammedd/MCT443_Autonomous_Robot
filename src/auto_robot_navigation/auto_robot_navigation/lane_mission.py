"""Lane mission: drive the track with Nav2 and switch lanes on obstacles.

The project has no map, so this node turns the task into goals in the odom
frame (origin = spawn pose, robot facing +x). Nav2 (NavFn + Regulated Pure
Pursuit) drives to the goals; this node decides *where* the goals are.

How the perception topics are used (std_msgs types, names are parameters):

* ``/obstacle/detected`` (Bool, from perception's obstacle_detection node,
  which filters the front ToF sensor): the lane-change trigger (Task 2). The
  lane flips once each time it goes from false to true, i.e. when a new
  obstacle comes within the trigger distance (1.5 m). Staying true while the
  same obstacle is still in view does not switch again.
* ``/obstacle/distance`` (Float32, m, inf = nothing): logged with each switch,
  and a switch needs a finite distance as a sanity check.
* ``/lane/offset`` (Float32): the robot's distance from the lane centre. It
  corrects the lane-centre estimate in odom, which removes odometry drift.
* ``/lane/heading_error`` (Float32, rad): the angle between the robot and the
  lane. It corrects the lane direction in odom, so goals follow the real tape
  even if odometry yaw drifts.
* ``/lane/detected`` (Bool): camera corrections are used only while it is true.
* ``/lane/index`` (Int8, 0 = right, 1 = left): camera corrections are used
  only when perception sees the robot in the lane we are driving to. This is
  how the node knows a lane change has finished. If it never arrives, the node
  falls back to ignoring the camera for 1 m after a switch.
* ``/lane/debug_image``: not used (viewing only).

If ``/obstacle/detected`` goes quiet for ``perception_timeout`` seconds, the
node falls back to the raw ToF scan (``/tof/scan``) with the same 1.5 m
trigger, so it still works without the perception node.

Published for debugging: ``/navigation/current_lane`` (std_msgs/String).
"""
import math

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, Float32, Int8, String

RIGHT = 'right'
LEFT = 'left'
LANE_INDEX = {0: RIGHT, 1: LEFT}


def other_lane(lane):
    """Return the lane that is not ``lane``."""
    return LEFT if lane == RIGHT else RIGHT


def clamp(value, limit):
    """Clamp ``value`` to [-limit, limit]."""
    return max(-limit, min(limit, value))


def yaw_from_quaternion(q):
    """Return the yaw angle of a geometry_msgs Quaternion."""
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class LaneMission(Node):
    """Send lane-centre goals to Nav2 and switch lanes on obstacles."""

    def __init__(self):
        super().__init__('lane_mission')
        p = self.declare_parameter
        self.task = p('task', 2).value
        self.frame = p('frame_id', 'odom').value
        self.lane_width = p('lane_width', 0.40).value
        self.start_lane = p('start_lane', RIGHT).value
        self.track_length = p('track_length', 9.7).value
        # Rolling goal distance. The robot moves onto the lane centre along
        # a straight line to this goal, so any sideways error shrinks only
        # over roughly this distance: 1.2 m centres the robot about twice as
        # fast as the old 2.5 m, which left it off-centre after a switch.
        self.goal_lookahead = p('goal_lookahead', 1.2).value
        # During a lane change the goal is pinned this far ahead of where the
        # switch started, so the planner draws a short, steep diagonal that
        # clears the obstacle instead of a shallow, sliding one.
        self.lane_change_distance = p('lane_change_distance', 1.0).value
        self.goal_period = p('goal_period', 0.5).value
        self.perception_timeout = p('perception_timeout', 1.0).value

        # Raw ToF fallback (used only when /obstacle/detected is silent).
        self.trigger_dist = p('obstacle_trigger_distance', 1.5).value
        self.detection_count = p('detection_count', 3).value

        # Camera corrections. Sign/scale let us match perception's
        # convention without code changes: the node expects offset in metres,
        # positive = robot left of the lane centre, and heading_error =
        # robot yaw - lane yaw (positive = robot turned left of the lane).
        self.offset_scale = p('lane_offset_scale', 1.0).value
        self.offset_sign = p('lane_offset_sign', 1.0).value
        self.heading_sign = p('heading_error_sign', 1.0).value
        self.offset_gain = p('lane_offset_gain', 0.05).value
        self.offset_max_corr = p('lane_offset_max_correction', 0.15).value
        self.heading_gain = p('heading_gain', 0.05).value
        self.heading_max_corr = p('heading_max_correction', 0.10).value

        topic = {
            'offset': p('lane_offset_topic', '/lane/offset').value,
            'heading': p('lane_heading_topic', '/lane/heading_error').value,
            'lane_detected': p('lane_detected_topic', '/lane/detected').value,
            'index': p('lane_index_topic', '/lane/index').value,
            'obs_distance': p('obstacle_distance_topic',
                              '/obstacle/distance').value,
            'obs_detected': p('obstacle_detected_topic',
                              '/obstacle/detected').value,
        }

        if self.start_lane not in (RIGHT, LEFT):
            raise ValueError('start_lane must be "right" or "left"')

        # Lane centre lines in odom: the robot starts on its own lane centre.
        sign = 1.0 if self.start_lane == RIGHT else -1.0
        self.lane_y = {
            self.start_lane: 0.0,
            other_lane(self.start_lane): sign * self.lane_width,
        }
        self.lane = self.start_lane
        self.lane_correction = 0.0      # lateral shift of the lanes (m)
        self.yaw_correction = 0.0       # direction of the lanes in odom (rad)

        self.x = None
        self.y = None
        self.yaw = 0.0
        self.last_switch_x = -math.inf
        self.lane_change_goal_x = None   # pinned goal x while changing lanes
        self.switches = 0
        self.final_goal_sent = False
        self.done = False

        # Perception state: value + time it was received (seconds).
        self.obstacle_distance = math.inf
        self.obstacle_stamp = None
        self.lane_detected = False
        self.lane_detected_stamp = None
        self.lane_index = None
        self.lane_index_stamp = None
        self.scan_hits = 0
        self.obstacle_active = False    # last /obstacle/detected value
        self.scan_active = False        # raw ToF fallback latch

        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.lane_pub = self.create_publisher(
            String, '/navigation/current_lane', 10)
        sub = self.create_subscription
        sub(Odometry, '/odometry/filtered', self.on_odom, 10)
        sub(Bool, topic['obs_detected'], self.on_obstacle_detected, 10)
        sub(Float32, topic['obs_distance'], self.on_obstacle_distance, 10)
        sub(Bool, topic['lane_detected'], self.on_lane_detected, 10)
        sub(Int8, topic['index'], self.on_lane_index, 10)
        sub(Float32, topic['offset'], self.on_offset, 10)
        sub(Float32, topic['heading'], self.on_heading_error, 10)
        sub(LaserScan, '/tof/scan', self.on_scan, qos_profile_sensor_data)
        self.timer = self.create_timer(self.goal_period, self.tick)

        self.get_logger().info(
            f'Task {self.task}: start in {self.lane} lane, '
            f'track {self.track_length:.1f} m, '
            f'lane switching {"on" if self.task == 2 else "off"}')

    # ------------------------------------------------------------ helpers
    def now(self):
        """Return the current ROS time in seconds."""
        return self.get_clock().now().nanoseconds * 1e-9

    def fresh(self, stamp):
        """Return True if a message stamped ``stamp`` is recent enough."""
        return stamp is not None and self.now() - stamp < self.perception_timeout

    def camera_trusted(self):
        """Return True if lane offset/heading can be fused right now."""
        if self.x is None:
            return False
        if not (self.fresh(self.lane_detected_stamp) and self.lane_detected):
            return False
        if self.fresh(self.lane_index_stamp):
            # Perception must see us in the lane we are driving to; during a
            # lane change it still reports the old lane, so we wait.
            return LANE_INDEX.get(self.lane_index) == self.lane
        # No /lane/index: ignore the camera for 1 m after a switch.
        return self.x - self.last_switch_x >= 1.0

    def lane_centre_y(self, x):
        """Return the estimated centre of the current lane at odom ``x``."""
        return (self.lane_y[self.lane] + self.lane_correction
                + math.tan(self.yaw_correction) * (x - self.x))

    # ------------------------------------------------------------ inputs
    def on_odom(self, msg):
        """Store the fused robot pose in odom."""
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y
        self.yaw = yaw_from_quaternion(msg.pose.pose.orientation)

    def on_obstacle_distance(self, msg):
        """Store the filtered ToF distance from perception."""
        self.obstacle_distance = float(msg.data)

    def on_obstacle_detected(self, msg):
        """Switch lanes when perception reports an obstacle (Task 2)."""
        self.obstacle_stamp = self.now()
        rising = bool(msg.data) and not self.obstacle_active
        self.obstacle_active = bool(msg.data)
        if not rising or self.task != 2:
            return
        if not math.isfinite(self.obstacle_distance):
            self.get_logger().warn(
                '/obstacle/detected is true but /obstacle/distance is inf; '
                'ignoring', throttle_duration_sec=2.0)
            return
        self.try_switch_lane(self.obstacle_distance, 'perception')

    def on_scan(self, msg):
        """Fallback trigger from the raw ToF scan if perception is silent."""
        if self.fresh(self.obstacle_stamp):
            self.scan_hits = 0
            self.scan_active = False
            return
        valid = [r for r in msg.ranges
                 if math.isfinite(r) and msg.range_min <= r <= msg.range_max]
        if valid and min(valid) < self.trigger_dist:
            self.scan_hits += 1
        else:
            self.scan_hits = 0
            self.scan_active = False
        # Switch once per obstacle: latch until the scan is clear again.
        if self.scan_hits >= self.detection_count and not self.scan_active:
            self.scan_active = True
            if self.task == 2:
                self.try_switch_lane(min(valid), 'raw ToF fallback')

    def on_lane_detected(self, msg):
        """Store whether the camera currently sees the lane."""
        self.lane_detected = bool(msg.data)
        self.lane_detected_stamp = self.now()

    def on_lane_index(self, msg):
        """Store which lane perception thinks the robot is in."""
        index = int(msg.data)
        if index not in LANE_INDEX:
            return
        if self.lane_index is not None and index != self.lane_index:
            self.get_logger().info(
                f'Perception: robot now in {LANE_INDEX[index]} lane')
        self.lane_index = index
        self.lane_index_stamp = self.now()

    def on_offset(self, msg):
        """Fuse the camera lane offset into the lane-centre estimate."""
        if not self.camera_trusted():
            return
        offset = self.offset_sign * self.offset_scale * float(msg.data)
        if not math.isfinite(offset) or abs(offset) > self.lane_width / 2:
            return
        seen_centre = self.y - offset
        error = seen_centre - self.lane_centre_y(self.x)
        self.lane_correction = clamp(
            self.lane_correction + self.offset_gain * error,
            self.offset_max_corr)

    def on_heading_error(self, msg):
        """Fuse the camera heading error into the lane-direction estimate."""
        if not self.camera_trusted():
            return
        heading_error = self.heading_sign * float(msg.data)
        if not math.isfinite(heading_error) or abs(heading_error) > 0.6:
            return
        seen_lane_yaw = self.yaw - heading_error
        error = math.atan2(math.sin(seen_lane_yaw - self.yaw_correction),
                           math.cos(seen_lane_yaw - self.yaw_correction))
        self.yaw_correction = clamp(
            self.yaw_correction + self.heading_gain * error,
            self.heading_max_corr)

    # ------------------------------------------------------------ logic
    def try_switch_lane(self, distance, source):
        """Switch to the other lane (called once per detected obstacle)."""
        if self.x is None or self.done:
            return
        new_lane = other_lane(self.lane)
        self.get_logger().info(
            f'Obstacle {distance:.2f} m ahead at x={self.x:.2f} ({source}): '
            f'switching {self.lane} -> {new_lane} lane')
        self.lane = new_lane
        self.last_switch_x = self.x
        self.lane_change_goal_x = min(self.x + self.lane_change_distance,
                                      self.track_length)
        self.switches += 1
        self.final_goal_sent = False
        self.send_goal()

    def tick(self):
        """Periodically move the goal forward along the current lane."""
        msg = String()
        msg.data = self.lane
        self.lane_pub.publish(msg)
        if (self.x is not None and self.fresh(self.lane_index_stamp)
                and self.x - self.last_switch_x > 2.0
                and LANE_INDEX.get(self.lane_index) != self.lane):
            self.get_logger().warn(
                f'Driving to the {self.lane} lane but perception says '
                f'{LANE_INDEX.get(self.lane_index)}', throttle_duration_sec=2.0)
        if self.x is None or self.done or self.final_goal_sent:
            return
        self.send_goal()

    def send_goal(self):
        """Send a goal on the current lane centre, ahead of the robot."""
        if not self.nav.server_is_ready():
            self.get_logger().info(
                'Waiting for Nav2 navigate_to_pose...', throttle_duration_sec=5.0)
            return
        goal_x = min(self.x + self.goal_lookahead, self.track_length)
        if self.lane_change_goal_x is not None:
            if self.x < self.lane_change_goal_x - 0.3:
                goal_x = self.lane_change_goal_x
            else:
                self.lane_change_goal_x = None   # lane change done
        goal_y = self.lane_centre_y(goal_x)
        is_final = goal_x >= self.track_length

        pose = PoseStamped()
        pose.header.frame_id = self.frame
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = goal_x
        pose.pose.position.y = goal_y
        # Face along the (camera-corrected) lane direction.
        pose.pose.orientation.z = math.sin(self.yaw_correction / 2.0)
        pose.pose.orientation.w = math.cos(self.yaw_correction / 2.0)

        goal = NavigateToPose.Goal()
        goal.pose = pose
        future = self.nav.send_goal_async(goal)
        future.add_done_callback(
            lambda f: self.on_goal_accepted(f, is_final))
        if is_final:
            self.final_goal_sent = True
            self.get_logger().info(
                f'Final goal sent: ({goal_x:.2f}, {goal_y:.2f}) '
                f'in {self.lane} lane')

    def on_goal_accepted(self, future, is_final):
        """Track the newest goal; only the final goal's result matters."""
        handle = future.result()
        if not handle.accepted:
            self.get_logger().warn('Nav2 rejected the goal')
            if is_final:
                self.final_goal_sent = False
            return
        if is_final:
            handle.get_result_async().add_done_callback(self.on_final_result)

    def on_final_result(self, future):
        """Finish the mission when the last goal succeeds."""
        status = future.result().status
        if status == GoalStatus.STATUS_SUCCEEDED:
            self.done = True
            self.get_logger().info(
                f'Track finished with {self.switches} lane switch(es)')
        elif status == GoalStatus.STATUS_ABORTED:
            # Nav2 aborts the old goal when a lane switch preempts it.
            self.get_logger().warn('Final goal aborted or replaced, resending')
            self.final_goal_sent = False


def main(args=None):
    """Run the lane mission node."""
    rclpy.init(args=args)
    node = LaneMission()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
