"""
ROS 2 Node: Localization Evaluator & Trajectory Plotter (for Technical Report).

Records synchronized trajectories from:
  - /odom               (Gazebo simulation reference odometry)
  - /odom_raw           (Raw 4WD wheel-encoder odometry)
  - /odometry/filtered  (Fused Wheel + IMU EKF odometry)

On Ctrl-C (shutdown), saves:
  1. localization_log.csv
  2. localization_comparison.png (2D XY trajectory + yaw vs time + error summary)
"""
import csv
import math
from pathlib import Path
import signal
from typing import List, Optional, Tuple

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry

from auto_robot_localization.kinematics import quaternion_to_yaw, wrap_to_pi


class LocalizationEvaluatorNode(Node):

    def __init__(self):
        super().__init__('localization_evaluator')
        self.declare_parameter('output_dir', '.')
        self.declare_parameter('ref_topic', '/ground_truth/odom')
        self.declare_parameter('raw_topic', '/odom_raw')
        self.declare_parameter('ekf_topic', '/odometry/filtered')

        self.output_dir = Path(str(self.get_parameter('output_dir').value)).expanduser()
        self.output_dir.mkdir(parents=True, exist_ok=True)

        self._ref_origin: Optional[Tuple[float, float, float]] = None
        self._latest_ref: Optional[Tuple[float, float, float]] = None
        self._latest_raw: Optional[Tuple[float, float, float]] = None
        self._start_t: Optional[float] = None
        self.rows: List[Tuple[float, ...]] = []

        self.create_subscription(
            Odometry, str(self.get_parameter('ref_topic').value), self.on_ref, 20
        )
        self.create_subscription(
            Odometry, str(self.get_parameter('raw_topic').value), self.on_raw, 20
        )
        self.create_subscription(
            Odometry, str(self.get_parameter('ekf_topic').value), self.on_ekf, 20
        )
        self.get_logger().info(
            f'Recording trajectories -> will save CSV & PNG to {self.output_dir.resolve()} on Ctrl+C'
        )

    @staticmethod
    def _pose2d(msg: Odometry) -> Tuple[float, float, float]:
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        return (p.x, p.y, quaternion_to_yaw(q.x, q.y, q.z, q.w))

    def on_ref(self, msg: Odometry) -> None:
        x, y, yaw = self._pose2d(msg)
        if self._ref_origin is None:
            self._ref_origin = (x, y, yaw)
        ox, oy, oyaw = self._ref_origin
        dx, dy = x - ox, y - oy
        c, s = math.cos(-oyaw), math.sin(-oyaw)
        rx = c * dx - s * dy
        ry = s * dx + c * dy
        ryaw = wrap_to_pi(yaw - oyaw)
        self._latest_ref = (rx, ry, ryaw)

    def on_raw(self, msg: Odometry) -> None:
        self._latest_raw = self._pose2d(msg)

    def on_ekf(self, msg: Odometry) -> None:
        if self._latest_ref is None or self._latest_raw is None:
            return
        t = float(msg.header.stamp.sec) + 1e-9 * float(msg.header.stamp.nanosec)
        if t <= 0.0:
            t = self.get_clock().now().nanoseconds * 1e-9
        if self._start_t is None or t < self._start_t - 0.5:
            # Reset automatically if Gazebo simulation clock restarts
            self._start_t = t
            self._ref_origin = None
            self.rows.clear()
            return
        rel_t = t - self._start_t
        ex, ey, eyaw = self._pose2d(msg)
        rx, ry, ryaw = self._latest_ref
        wx, wy, wyaw = self._latest_raw
        self.rows.append((rel_t, rx, ry, ryaw, wx, wy, wyaw, ex, ey, eyaw))

    def save_results(self) -> None:
        if not self.rows:
            self.get_logger().warning('No synchronized samples recorded; nothing to save.')
            return

        csv_path = self.output_dir / 'localization_log.csv'
        with csv_path.open('w', newline='', encoding='utf-8') as f:
            writer = csv.writer(f)
            writer.writerow(
                [
                    't_sec',
                    'ref_x', 'ref_y', 'ref_yaw',
                    'raw_x', 'raw_y', 'raw_yaw',
                    'ekf_x', 'ekf_y', 'ekf_yaw',
                ]
            )
            writer.writerows(self.rows)

        n = len(self.rows)
        raw_pos_rmse = math.sqrt(
            sum((r[4] - r[1]) ** 2 + (r[5] - r[2]) ** 2 for r in self.rows) / n
        )
        ekf_pos_rmse = math.sqrt(
            sum((r[7] - r[1]) ** 2 + (r[8] - r[2]) ** 2 for r in self.rows) / n
        )
        raw_yaw_rmse = math.sqrt(
            sum(wrap_to_pi(r[6] - r[3]) ** 2 for r in self.rows) / n
        )
        ekf_yaw_rmse = math.sqrt(
            sum(wrap_to_pi(r[9] - r[3]) ** 2 for r in self.rows) / n
        )

        self.get_logger().info(
            f'Saved {n} samples to {csv_path} | '
            f'Pos RMSE: Wheel={raw_pos_rmse:.4f} m, EKF={ekf_pos_rmse:.4f} m | '
            f'Yaw RMSE: Wheel={math.degrees(raw_yaw_rmse):.2f} deg, EKF={math.degrees(ekf_yaw_rmse):.2f} deg'
        )

        try:
            import matplotlib
            matplotlib.use('Agg')
            import matplotlib.pyplot as plt

            ts = [r[0] for r in self.rows]
            raw_err_cm = [100.0 * math.hypot(r[4] - r[1], r[5] - r[2]) for r in self.rows]
            ekf_err_cm = [100.0 * math.hypot(r[7] - r[1], r[8] - r[2]) for r in self.rows]

            fig, (ax1, ax2, ax3) = plt.subplots(3, 1, figsize=(10, 9.5))

            ax1.plot([r[1] for r in self.rows], [r[2] for r in self.rows], 'k-', lw=2.2,
                     label='Gazebo Physics Ground Truth (/ground_truth/odom)')
            ax1.plot([r[4] for r in self.rows], [r[5] for r in self.rows], '--', color='darkorange', lw=1.8,
                     label=f'Raw 4WD Wheel Odometry (RMSE = {raw_pos_rmse * 100:.1f} cm)')
            ax1.plot([r[7] for r in self.rows], [r[8] for r in self.rows], '-', color='seagreen', lw=2.0,
                     label=f'EKF Wheel + IMU Fusion (RMSE = {ekf_pos_rmse * 100:.1f} cm)')
            ax1.set_xlabel('Forward Distance X [m]')
            ax1.set_ylabel('Lateral Offset Y [m]')
            ax1.set_title('2D Trajectory Comparison (odom Frame): Wheel Odometry vs. EKF Sensor Fusion')
            y_vals = [r[2] for r in self.rows] + [r[5] for r in self.rows] + [r[8] for r in self.rows]
            y_pad = max(0.15, 0.20 * (max(y_vals) - min(y_vals)))
            ax1.set_ylim(min(y_vals) - y_pad, max(y_vals) + y_pad)
            ax1.grid(True, alpha=0.35)
            ax1.legend(loc='best')

            ax2.plot(ts, [math.degrees(r[3]) for r in self.rows], 'k-', lw=2.2, label='Ground Truth Yaw')
            ax2.plot(ts, [math.degrees(r[6]) for r in self.rows], '--', color='darkorange', lw=1.8,
                     label=f'Wheel Odometry Yaw (RMSE = {math.degrees(raw_yaw_rmse):.2f}°)')
            ax2.plot(ts, [math.degrees(r[9]) for r in self.rows], '-', color='seagreen', lw=2.0,
                     label=f'EKF Fused Yaw (RMSE = {math.degrees(ekf_yaw_rmse):.2f}°)')
            ax2.set_xlabel('Time [s]')
            ax2.set_ylabel('Heading [deg]')
            ax2.set_title('Heading Estimation During S-Curve Lane Switches (4WD Skid-Steer Slip vs. IMU Fusion)')
            ax2.grid(True, alpha=0.35)
            ax2.legend(loc='best')

            ax3.plot(ts, raw_err_cm, '--', color='darkorange', lw=1.8, label='Raw Wheel Odometry Error [cm]')
            ax3.plot(ts, ekf_err_cm, '-', color='seagreen', lw=2.0, label='EKF Sensor Fusion Error [cm]')
            ax3.set_xlabel('Time [s]')
            ax3.set_ylabel('2D Position Error [cm]')
            ax3.set_title('Cumulative 2D Position Error Over Time')
            ax3.grid(True, alpha=0.35)
            ax3.legend(loc='best')

            fig.tight_layout()
            png_path = self.output_dir / 'localization_comparison.png'
            fig.savefig(png_path, dpi=160)
            self.get_logger().info(f'Saved comparison plot to {png_path}')
        except Exception as exc:
            self.get_logger().warning(f'Could not generate matplotlib plot: {exc}')


def main(args=None):
    rclpy.init(args=args)
    node = LocalizationEvaluatorNode()
    signal.signal(signal.SIGTERM, lambda *_: rclpy.try_shutdown())
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.save_results()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
