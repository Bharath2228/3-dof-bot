#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from geometry_msgs.msg import PointStamped
from cv_bridge import CvBridge
import cv2


class LiveProbe(Node):
    def __init__(self):
        super().__init__('live_probe')
        self.bridge = CvBridge()
        self.latest_frame = None

        self.ref_u = 291
        self.ref_v = 225
        self.ref_x = 0.1
        self.ref_y = 1.5
        self.scale_x = -135.0
        self.scale_y = -132.0

        self.create_subscription(Image, '/arduinobot/top_camera/image', self.image_callback, 10)
        self.create_subscription(PointStamped, '/detected_objects/yellow', self.detection_callback, 10)

    def image_callback(self, msg):
        self.latest_frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')

    def detection_callback(self, msg):
        if self.latest_frame is None:
            return
        v = int(self.ref_v + (msg.point.x - self.ref_x) * self.scale_x)
        u = int(self.ref_u + (msg.point.y - self.ref_y) * self.scale_y)
        if 0 <= v < self.latest_frame.shape[0] and 0 <= u < self.latest_frame.shape[1]:
            hsv = cv2.cvtColor(self.latest_frame, cv2.COLOR_BGR2HSV)
            print(f'world=({msg.point.x:.3f},{msg.point.y:.3f}) pixel=({u},{v}) '
                  f'BGR={self.latest_frame[v, u]} HSV={hsv[v, u]}')
        else:
            print(f'world=({msg.point.x:.3f},{msg.point.y:.3f}) pixel=({u},{v}) OUT OF FRAME')


rclpy.init()
rclpy.spin(LiveProbe())
