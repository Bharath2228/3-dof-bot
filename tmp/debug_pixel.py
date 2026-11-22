#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2


class PixelProbe(Node):
    def __init__(self):
        super().__init__('pixel_probe')
        self.bridge = CvBridge()
        self.create_subscription(Image, '/arduinobot/top_camera/image', self.callback, 10)

    def callback(self, msg):
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        u, v = 304, 186
        print('BGR:', frame[v, u], 'HSV:', hsv[v, u])
        rclpy.shutdown()


rclpy.init()
rclpy.spin(PixelProbe())