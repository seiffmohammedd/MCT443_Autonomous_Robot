"""
ROS2 node: camera image -> lane offset / heading error / lane index.

Subscribes:  /camera/image_raw (sensor_msgs/Image), /camera/camera_info
Publishes:   /lane/offset        std_msgs/Float32  [m]   + = robot LEFT of lane centre
             /lane/heading_error std_msgs/Float32  [rad] + = robot rotated LEFT (CCW)
             /lane/detected      std_msgs/Bool
             /lane/index         std_msgs/Int8     0 = right lane, 1 = left lane
             /lane/debug_image   sensor_msgs/Image (bird's-eye view with detections)
"""
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, CameraInfo
from std_msgs.msg import Float32, Bool, Int8
from cv_bridge import CvBridge

from auto_robot_perception.lane_detector import LaneDetector


class LaneDetectionNode(Node):

    def __init__(self):
        super().__init__('lane_detection')
        p = self.declare_parameter
        # camera mounting (must match the robot / real car)
        p('hfov', 1.745)
        p('cam_x', 0.154)
        p('cam_height', 0.138)
        p('cam_pitch', 0.489)
        # bird's-eye area and track
        p('bev_x_min', 0.30)
        p('bev_x_max', 1.00)
        p('bev_y_half', 0.50)
        p('bev_res', 0.005)
        p('lane_width', 0.40)
        # thresholds
        p('dark_thresh', 90)
        p('adaptive_c', 25)
        p('min_line_pixels', 60)
        # lanes
        p('initial_lane', 0)
        p('num_lanes', 2)
        # output smoothing (0 = none, close to 1 = heavy)
        p('smoothing', 0.5)
        p('publish_debug', True)

        g = lambda n: self.get_parameter(n).value
        self.det = LaneDetector(
            hfov=g('hfov'), cam_x=g('cam_x'), cam_height=g('cam_height'),
            cam_pitch=g('cam_pitch'), bev_x_min=g('bev_x_min'), bev_x_max=g('bev_x_max'),
            bev_y_half=g('bev_y_half'), bev_res=g('bev_res'), lane_width=g('lane_width'),
            dark_thresh=g('dark_thresh'), adaptive_c=g('adaptive_c'),
            min_line_pixels=g('min_line_pixels'), initial_lane=g('initial_lane'),
            num_lanes=g('num_lanes'))
        self.alpha = float(g('smoothing'))
        self.publish_debug = bool(g('publish_debug'))
        self.cam_ready = False
        self.f_off = None
        self.f_hdg = None
        self.last_lane = g('initial_lane')

        self.bridge = CvBridge()
        self.create_subscription(Image, '/camera/image_raw', self.on_image, qos_profile_sensor_data)
        self.create_subscription(CameraInfo, '/camera/camera_info', self.on_info, qos_profile_sensor_data)
        self.pub_off = self.create_publisher(Float32, '/lane/offset', 10)
        self.pub_hdg = self.create_publisher(Float32, '/lane/heading_error', 10)
        self.pub_det = self.create_publisher(Bool, '/lane/detected', 10)
        self.pub_idx = self.create_publisher(Int8, '/lane/index', 10)
        self.pub_dbg = self.create_publisher(Image, '/lane/debug_image', 1)
        self.get_logger().info('Lane detection started (waiting for camera_info...)')

    def on_info(self, msg):
        if self.cam_ready:
            return
        g = lambda n: self.get_parameter(n).value
        K = [msg.k[0:3], msg.k[3:6], msg.k[6:9]]
        self.det.set_camera(msg.width, msg.height, g('hfov'), K if msg.k[0] > 0 else None,
                            g('cam_x'), g('cam_height'), g('cam_pitch'))
        self.cam_ready = True
        self.get_logger().info(f'Camera info received: {msg.width}x{msg.height}, fx={msg.k[0]:.1f}')

    def on_image(self, msg):
        if not self.cam_ready:
            return
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        r = self.det.process(frame)

        if r['detected']:
            # restart the filter when the lane changes (offset jumps by a lane width)
            if self.f_off is None or r['lane_index'] != self.last_lane:
                self.f_off, self.f_hdg = r['offset'], r['heading_error']
            else:
                a = self.alpha
                self.f_off = a * self.f_off + (1 - a) * r['offset']
                self.f_hdg = a * self.f_hdg + (1 - a) * r['heading_error']
            self.last_lane = r['lane_index']
            self.pub_off.publish(Float32(data=float(self.f_off)))
            self.pub_hdg.publish(Float32(data=float(self.f_hdg)))
        self.pub_det.publish(Bool(data=bool(r['detected'])))
        self.pub_idx.publish(Int8(data=int(r['lane_index'])))

        if self.publish_debug and self.pub_dbg.get_subscription_count() > 0:
            dbg = self.bridge.cv2_to_imgmsg(self.det.debug_image(r), encoding='bgr8')
            dbg.header = msg.header
            self.pub_dbg.publish(dbg)


def main():
    rclpy.init()
    node = LaneDetectionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
