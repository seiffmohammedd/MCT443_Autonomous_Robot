"""Lane mission: drive the track with Nav2 and switch lanes on obstacles.

The project has no map, so this node turns the task into goals in the odom
frame (origin = spawn pose, robot facing +x):

* It keeps sending a NavigateToPose goal a fixed distance ahead on the
  centre line of the current lane, clipped at the finish line.
* Task 2: when the front ToF sensor sees an obstacle closer than
  ``obstacle_trigger_distance`` for ``detection_count`` scans in a row, it
  switches the target lane and sends a new goal at once. Nav2 (planner +
  Regulated Pure Pursuit) then drives the lane change.
* Optional camera correction: if perception publishes the robot's metric
  offset from the lane centre on ``lane_offset_topic`` (std_msgs/Float32,
  metres, positive = robot is left of centre), the lane centre estimate in
  odom is nudged towards what the camera sees, which removes odometry drift.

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
from std_msgs.msg import Float32, String

RIGHT = 'right'
LEFT = 'left'


def other_lane(lane):
    """Return the lane that is not ``lane``."""
    return LEFT if lane == RIGHT else RIGHT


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
        self.goal_lookahead = p('goal_lookahead', 2.5).value
        self.goal_period = p('goal_period', 1.0).value
        self.trigger_dist = p('obstacle_trigger_distance', 1.0).value
        self.detection_count = p('detection_count', 3).value
        self.min_switch_spacing = p('min_switch_spacing', 1.5).value
        self.offset_gain = p('lane_offset_gain', 0.05).value
        self.offset_max_corr = p('lane_offset_max_correction', 0.15).value
        offset_topic = p('lane_offset_topic', '/lane/lateral_offset').value

        if self.start_lane not in (RIGHT, LEFT):
            raise ValueError('start_lane must be "right" or "left"')

        # Lane centre lines in odom: the robot starts on its own lane centre.
        sign = 1.0 if self.start_lane == RIGHT else -1.0
        self.lane_y = {
            self.start_lane: 0.0,
            other_lane(self.start_lane): sign * self.lane_width,
        }
        self.lane = self.start_lane
        self.lane_correction = 0.0

        self.x = None
        self.y = None
        self.hits = 0
        self.last_switch_x = -math.inf
        self.switches = 0
        self.final_goal_sent = False
        self.done = False
        self.goal_handle = None

        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.lane_pub = self.create_publisher(
            String, '/navigation/current_lane', 10)
        self.create_subscription(
            Odometry, '/odometry/filtered', self.on_odom, 10)
        self.create_subscription(
            LaserScan, '/tof/scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Float32, offset_topic, self.on_offset, 10)
        self.timer = self.create_timer(self.goal_period, self.tick)

        self.get_logger().info(
            f'Task {self.task}: start in {self.lane} lane, '
            f'track {self.track_length:.1f} m, '
            f'lane switching {"on" if self.task == 2 else "off"}')

    # ------------------------------------------------------------ inputs
    def on_odom(self, msg):
        """Store the fused robot position in odom."""
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y

    def on_scan(self, msg):
        """Count consecutive scans with an obstacle inside trigger range."""
        valid = [r for r in msg.ranges
                 if math.isfinite(r) and msg.range_min <= r <= msg.range_max]
        if valid and min(valid) < self.trigger_dist:
            self.hits += 1
        else:
            self.hits = 0
        if self.task == 2 and self.hits >= self.detection_count:
            self.try_switch_lane(min(valid))

    def on_offset(self, msg):
        """Fuse the camera lane offset into the lane-centre estimate."""
        if self.y is None or self.x is None:
            return
        # Ignore the camera while a lane change is still in progress.
        if self.x - self.last_switch_x < 1.0:
            return
        offset = float(msg.data)
        if not math.isfinite(offset) or abs(offset) > self.lane_width / 2:
            return
        seen_centre = self.y - offset
        error = seen_centre - (self.lane_y[self.lane] + self.lane_correction)
        self.lane_correction += self.offset_gain * error
        self.lane_correction = max(-self.offset_max_corr,
                                   min(self.offset_max_corr,
                                       self.lane_correction))

    # ------------------------------------------------------------ logic
    def try_switch_lane(self, distance):
        """Switch to the other lane if far enough past the last switch."""
        if self.x is None or self.done:
            return
        if self.x - self.last_switch_x < self.min_switch_spacing:
            return
        new_lane = other_lane(self.lane)
        self.get_logger().info(
            f'Obstacle {distance:.2f} m ahead at x={self.x:.2f}: '
            f'switching {self.lane} -> {new_lane} lane')
        self.lane = new_lane
        self.lane_correction = 0.0
        self.last_switch_x = self.x
        self.switches += 1
        self.hits = 0
        self.final_goal_sent = False
        self.send_goal()

    def tick(self):
        """Periodically move the goal forward along the current lane."""
        msg = String()
        msg.data = self.lane
        self.lane_pub.publish(msg)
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
        goal_y = self.lane_y[self.lane] + self.lane_correction
        is_final = goal_x >= self.track_length

        pose = PoseStamped()
        pose.header.frame_id = self.frame
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = goal_x
        pose.pose.position.y = goal_y
        pose.pose.orientation.w = 1.0  # face along the track (+x)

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
        self.goal_handle = handle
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
