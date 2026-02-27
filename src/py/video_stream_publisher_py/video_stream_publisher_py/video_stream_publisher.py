#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
import cv2
from cv_bridge import CvBridge
from sensor_msgs.msg import Image

class VideoStreamPublisher(Node):
    def __init__(self):
        super().__init__('video_stream_publisher')
        self.get_logger().info("VideoStreamPublisher创建！")
        
        # Declare parameters
        self.declare_parameter('url', 'http://192.168.4.1:81/stream')
        self.declare_parameter('fps', 25)
        
        # Get parameters
        self.url = self.get_parameter('url').value
        self.fps = self.get_parameter('fps').value
        
        # Initialize video capture
        self.cap = cv2.VideoCapture(self.url)
        if self.cap.isOpened():
            self.get_logger().info("视频流已打开....")
        else:
            self.get_logger().info("无法打开视频流...")
        
        # Create publisher and timer
        self.image_pub = self.create_publisher(Image, 'image_raw', 10)
        self.timer = self.create_timer(1.0 / self.fps, self.on_timer)
        self.bridge = CvBridge()
    
    def on_timer(self):
        if not self.cap.isOpened():
            return
        
        # Read frame from video stream
        ret, frame = self.cap.read()
        if not ret:
            return
        
        # Convert and publish image
        try:
            img_msg = self.bridge.cv2_to_imgmsg(frame, "bgr8")
            self.image_pub.publish(img_msg)
        except Exception as e:
            self.get_logger().error(f'Error converting image: {str(e)}')

def main(args=None):
    rclpy.init(args=args)
    node = VideoStreamPublisher()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()