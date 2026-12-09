#!/usr/bin/env python3
"""Short open-loop drive test (not lane-following autonomy)."""
import argparse
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--linear', type=float, default=0.10, help='forward m/s')
    ap.add_argument('--angular', type=float, default=0.0, help='yaw rate rad/s')
    ap.add_argument('--seconds', type=float, default=2.0)
    args = ap.parse_args()
    rclpy.init()
    node = Node('auto_robot_drive_test')
    pub = node.create_publisher(Twist, '/cmd_vel', 10)
    start = node.get_clock().now().nanoseconds / 1e9
    cmd = Twist()
    cmd.linear.x = args.linear
    cmd.angular.z = args.angular
    try:
        while rclpy.ok() and (node.get_clock().now().nanoseconds / 1e9 - start) < args.seconds:
            pub.publish(cmd)
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        stop = Twist()
        for _ in range(6):
            pub.publish(stop)
            rclpy.spin_once(node, timeout_sec=0.05)
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__': main()
