import math, time
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo
from cv_bridge import CvBridge

class WebcamPublisher(Node):
    def __init__(self):
        super().__init__('webcam_pub')

        # Params
        self.declare_parameter('device', 0)            # 0,1 or /dev/video0
        self.declare_parameter('width', 640)
        self.declare_parameter('height', 480)
        self.declare_parameter('fps', 30)
        self.declare_parameter('frame_id', 'camera_link')
        # If you know true intrinsics, set fx, fy, cx, cy; else approximate from FOV:
        self.declare_parameter('fx', 0.0)
        self.declare_parameter('fy', 0.0)
        self.declare_parameter('cx', 0.0)
        self.declare_parameter('cy', 0.0)
        self.declare_parameter('fov_deg', 78.0)        # typical webcam HFOV

        dev = self.get_parameter('device').value
        w   = int(self.get_parameter('width').value)
        h   = int(self.get_parameter('height').value)
        fps = int(self.get_parameter('fps').value)

        # Open camera
        self.cap = cv2.VideoCapture(dev)
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, w)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, h)
        self.cap.set(cv2.CAP_PROP_FPS, fps)

        if not self.cap.isOpened():
            self.get_logger().error(f'Cannot open camera device: {dev}')
            raise RuntimeError('Camera open failed')

        # Topics: publish to /camera/* so your ArUco node works without remaps
        self.pub_img = self.create_publisher(Image, '/camera/image_raw', 10)
        self.pub_info = self.create_publisher(CameraInfo, '/camera/camera_info', 10)
        self.bridge = CvBridge()

        # Build a baseline CameraInfo (rough if fx/fy unknown)
        self.cam_info = CameraInfo()
        self.cam_info.width = w
        self.cam_info.height = h
        self.cam_info.header.frame_id = self.get_parameter('frame_id').value

        fx = float(self.get_parameter('fx').value)
        fy = float(self.get_parameter('fy').value)
        cx = float(self.get_parameter('cx').value)
        cy = float(self.get_parameter('cy').value)

        if fx <= 0.0 or fy <= 0.0:
            fov = float(self.get_parameter('fov_deg').value) * math.pi / 180.0
            # fx from HFOV; fy assuming square pixels
            fx = (w / 2.0) / math.tan(fov / 2.0)
            fy = fx
        if cx <= 0.0: cx = w / 2.0
        if cy <= 0.0: cy = h / 2.0

        # Intrinsic matrix K
        self.cam_info.k = [fx, 0.0, cx,
                           0.0, fy, cy,
                           0.0, 0.0, 1.0]
        # Distortion (assume zero)
        self.cam_info.d = [0.0, 0.0, 0.0, 0.0, 0.0]
        self.cam_info.distortion_model = 'plumb_bob'
        # Projection P (fx, fy, cx, cy)
        self.cam_info.p = [fx, 0.0, cx, 0.0,
                           0.0, fy, cy, 0.0,
                           0.0, 0.0, 1.0, 0.0]

        # Timer
        self.period = 1.0 / max(1, fps)
        self.timer = self.create_timer(self.period, self._step)

    def _step(self):
        ok, frame = self.cap.read()
        if not ok:
            self.get_logger().warn('Frame grab failed')
            return
        stamp = self.get_clock().now().to_msg()
        # Image
        msg = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
        msg.header.stamp = stamp
        msg.header.frame_id = self.cam_info.header.frame_id
        self.pub_img.publish(msg)
        # CameraInfo
        self.cam_info.header.stamp = stamp
        self.pub_info.publish(self.cam_info)

def main():
    rclpy.init()
    node = WebcamPublisher()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()

