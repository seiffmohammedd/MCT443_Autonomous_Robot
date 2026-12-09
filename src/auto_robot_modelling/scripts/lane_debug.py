#!/usr/bin/env python3
"""Image-processing starter: inspect black tape in a region of interest.

Publishes /lane/offset_px and /lane/debug_image. This is an experimental
perception baseline; robust lane tracking and the full feedback controller
remain team work. Install python3-opencv and ros-${ROS_DISTRO}-cv-bridge.
"""
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Float32
from cv_bridge import CvBridge

class LaneDebug(Node):
    def __init__(self):
        super().__init__('lane_debug')
        self.cv = CvBridge()
        self.pub = self.create_publisher(Float32, '/lane/offset_px', 10)
        self.overlay = self.create_publisher(Image, '/lane/debug_image', 2)
        self.create_subscription(Image, '/camera/image_raw', self.callback, 5)
        self.get_logger().info('Waiting for /camera/image_raw')

    def callback(self, msg):
        frame = self.cv.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        h, w = frame.shape[:2]
        # Near-field image band; visualize threshold response before tuning.
        y1, y2 = int(0.62*h), int(0.88*h)
        roi = cv2.cvtColor(frame[y1:y2], cv2.COLOR_BGR2GRAY)
        _, mask = cv2.threshold(roi, 60, 255, cv2.THRESH_BINARY_INV)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
        votes = np.count_nonzero(mask, axis=0)
        candidate = votes > max(5, 0.12*mask.shape[0])
        indices = np.flatnonzero(candidate)
        vis = frame.copy()
        cv2.rectangle(vis, (0, y1), (w-1, y2), (30, 180, 245), 1)
        cv2.line(vis, (w//2, y1), (w//2, y2), (0, 255, 255), 1)
        # Detect a left and right dark tape candidate relative to image midpoint.
        left = indices[indices < w//2]
        right = indices[indices > w//2]
        if len(left) and len(right):
            lx, rx = int(np.median(left)), int(np.median(right))
            mid = (lx+rx)/2
            cv2.circle(vis, (int(mid), (y1+y2)//2), 7, (0,255,0), 2)
            self.pub.publish(Float32(data=float(mid - w/2)))
            cv2.putText(vis, f'lane offset: {mid - w/2:.0f}px', (15, 30),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0,255,0), 2)
        else:
            cv2.putText(vis, 'lane candidates not both visible', (15, 30),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0,0,255), 2)
        output = self.cv.cv2_to_imgmsg(vis, encoding='bgr8')
        output.header = msg.header
        self.overlay.publish(output)

def main():
    rclpy.init(); node=LaneDebug()
    try: rclpy.spin(node)
    except KeyboardInterrupt: pass
    node.destroy_node(); rclpy.shutdown()

if __name__ == '__main__': main()
