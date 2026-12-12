"""Republish the ToF scan with a frame_id that exists in TF.

Gazebo stamps /tof/scan with its own sensor name (for example
``auto_robot/base_link/vl53l0x_tof``), which robot_state_publisher does not
know. The Nav2 costmaps would then drop every scan. This node copies the scan
to ``output_topic`` with ``frame_id`` set to a URDF frame. On hardware, set
``frame_id`` to whatever the ToF driver should have used (or skip the relay
if the driver already stamps a valid frame).
"""
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


class ScanFrameRelay(Node):
    """Copy LaserScan messages and overwrite their frame_id."""

    def __init__(self):
        super().__init__('scan_frame_relay')
        self.frame_id = self.declare_parameter('frame_id', 'tof_sensor_frame').value
        in_topic = self.declare_parameter('input_topic', '/tof/scan').value
        out_topic = self.declare_parameter('output_topic', '/tof/scan_nav').value
        self.pub = self.create_publisher(LaserScan, out_topic, qos_profile_sensor_data)
        self.create_subscription(LaserScan, in_topic, self.on_scan,
                                 qos_profile_sensor_data)
        self.get_logger().info(
            f'{in_topic} -> {out_topic} with frame_id={self.frame_id}')

    def on_scan(self, msg):
        """Republish the scan in the configured frame."""
        msg.header.frame_id = self.frame_id
        self.pub.publish(msg)


def main(args=None):
    """Run the scan frame relay."""
    rclpy.init(args=args)
    node = ScanFrameRelay()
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
