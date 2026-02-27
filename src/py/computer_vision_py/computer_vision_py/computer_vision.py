#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Float32, String
from cv_bridge import CvBridge
import cv2
import numpy as np

class ComputerVision(Node):
    def __init__(self):
        super().__init__("computer_vision")
        self.get_logger().info("ComputerVision创建！")
        
        # 初始化参数
        self.init_params()
        
        # 创建图像订阅
        self.sub_img = self.create_subscription(
            Image,
            "image_raw",
            self.do_img,
            10
        )
        
        # 创建结果发布
        self.lane_detect_pub = self.create_publisher(Float32, "lane_offset", 10)
        self.zebra_crossing_pub = self.create_publisher(String, "zebra_crossing_detect", 10)
        self.traffic_light_pub = self.create_publisher(String, "traffic_light_detect", 10)
        self.finish_line_pub = self.create_publisher(String, "finish_line_detect", 10)
        
        # 初始化CvBridge
        self.bridge = CvBridge()

    def preprocess_image(self, cv_img):
        # 1.图像镜像
        # cv_img = cv2.flip(cv_img, 1)
        # 2.降噪
        preprocess_img = cv2.GaussianBlur(cv_img, (5, 5), 0)
        # 3.色彩空间转换(转换成HSV色彩空间)
        preprocess_img = cv2.cvtColor(preprocess_img, cv2.COLOR_BGR2HSV)
        return preprocess_img

    def do_img(self, img):
        # 1.将ROS2图像转换成OpenCV图像
        cv_img = self.bridge.imgmsg_to_cv2(img, "bgr8")
        cv_img = cv2.flip(cv_img, 1)
        
        # 2.图像预处理
        preprocess_img = self.preprocess_image(cv_img)
        
        # 3.识别以及发布
        # 3-1.车道线
        offset = self.detect_lane_offset(preprocess_img, cv_img)
        self.publish_lane_offset(offset)
        
        # 3-2.斑马线
        is_zebra_crossing = self.detect_zebra_crossing(preprocess_img, cv_img)
        self.publish_zebra_crossing(is_zebra_crossing)
        
        # 3-3.红灯
        is_red = self.detect_red(preprocess_img, cv_img)
        self.publish_red(is_red)
        
        # 3-4.停止线
        is_finish_line = self.detect_finish_line(preprocess_img, cv_img)
        self.publish_finish_line(is_finish_line)
        
        cv2.imshow("cv_img", cv_img)
        cv2.waitKey(1)

    def detect_lane_offset(self, preprocess_img, cv_img):
        # 检测车道线
        height, width = preprocess_img.shape[:2]
        bottom_height = height // self.lane_roi_height_ratio_
        roi = preprocess_img[height-bottom_height:height, :]
        cv_img_roi = cv_img[height-bottom_height:height, :]
        
        # 设置颜色阈值
        lower = np.array([self.white_min_h_, self.white_min_s_, self.white_min_v_])
        upper = np.array([self.white_max_h_, self.white_max_s_, self.white_max_v_])
        
        # 图像分割
        mask = cv2.inRange(roi, lower, upper)
        
        # 降噪
        kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (5, 5))
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        
        # 查找轮廓
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        
        # 存储车道线中心点
        lanes = []
        for contour in contours:
            con_rect = cv2.boundingRect(contour)
            x, y, w, h = con_rect
            
            if cv2.contourArea(contour) > self.min_contour_area_:
                cv2.drawContours(cv_img_roi, [contour], -1, (0, 0, 255), 2)
                lanes.append(x + w / 2.0)
        
        # 计算偏移量
        if len(lanes) != 2:
            return 0.0
            
        lane_center = (lanes[0] + lanes[1]) / 2
        cv2.line(cv_img_roi, 
                (int(lane_center), 0), 
                (int(lane_center), bottom_height), 
                (0, 0, 255), 2)
        
        center = width / 2.0
        offset = center - lane_center
        return float(offset)

    def publish_lane_offset(self, offset):
        offset_msg = Float32()
        offset_msg.data = offset
        self.lane_detect_pub.publish(offset_msg)

    def detect_red(self, preprocess_img, cv_img):
        height, width = preprocess_img.shape[:2]
        bottom_height = height // self.red_roi_height_ratio_
        roi = preprocess_img[height-bottom_height:height, :]
        cv_img_roi = cv_img[height-bottom_height:height, :]
        
        # 设置颜色阈值（红色有两个范围）
        lower1 = np.array([self.red_min_h1_, self.red_min_s_, self.red_min_v_])
        upper1 = np.array([self.red_max_h1_, self.red_max_s_, self.red_max_v_])
        lower2 = np.array([self.red_min_h2_, self.red_min_s_, self.red_min_v_])
        upper2 = np.array([self.red_max_h2_, self.red_max_s_, self.red_max_v_])
        
        # 图像分割
        mask1 = cv2.inRange(roi, lower1, upper1)
        mask2 = cv2.inRange(roi, lower2, upper2)
        mask = cv2.bitwise_or(mask1, mask2)
        
        # 降噪
        kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (5, 5))
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
        
        # 判断红色区域
        red_pixel_count = cv2.countNonZero(mask)
        if red_pixel_count < self.min_red_area_:
            return False
        
        # 绘制轮廓
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        cv2.drawContours(cv_img_roi, contours, -1, (255, 0, 0), 3)
        
        return True

    def publish_red(self, is_red):
        red_msg = String()
        red_msg.data = "RED" if is_red else "GREEN"
        self.traffic_light_pub.publish(red_msg)

    def detect_zebra_crossing(self, preprocess_img, cv_img):
        height, width = preprocess_img.shape[:2]
        bottom_height = height // self.zebra_roi_height_ratio_
        roi = preprocess_img[height-bottom_height:height, :]
        cv_img_roi = cv_img[height-bottom_height:height, :]
        
        # 设置颜色阈值（黄色）
        lower = np.array([self.yellow_min_h_, self.yellow_min_s_, self.yellow_min_v_])
        upper = np.array([self.yellow_max_h_, self.yellow_max_s_, self.yellow_max_v_])
        
        # 图像分割
        mask = cv2.inRange(roi, lower, upper)
        
        # 降噪
        kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (5, 5))
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        
        # 判断黄色区域
        yellow_pixel_count = cv2.countNonZero(mask)
        total_pixels = width * bottom_height
        if yellow_pixel_count < total_pixels * self.zebra_area_threshold_ratio_:
            return False
        
        # 绘制轮廓
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        cv2.drawContours(cv_img_roi, contours, -1, (0, 255, 0), 1)
        
        return True

    def publish_zebra_crossing(self, is_zebra_crossing):
        zebra_cross_msg = String()
        zebra_cross_msg.data = "DETECTED" if is_zebra_crossing else "NOT_DETECTED"
        self.zebra_crossing_pub.publish(zebra_cross_msg)

    def detect_finish_line(self, preprocess_img, cv_img):
        height, width = preprocess_img.shape[:2]
        bottom_height = height // self.finish_roi_height_ratio_
        roi = preprocess_img[height-bottom_height:height, :]
        cv_img_roi = cv_img[height-bottom_height:height, :]
        
        # 设置颜色阈值（蓝色）
        lower = np.array([self.blue_min_h_, self.blue_min_s_, self.blue_min_v_])
        upper = np.array([self.blue_max_h_, self.blue_max_s_, self.blue_max_v_])
        
        # 图像分割
        mask = cv2.inRange(roi, lower, upper)
        
        # 降噪
        kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (5, 5))
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        
        # 判断蓝色区域
        blue_pixel_count = cv2.countNonZero(mask)
        total_pixels = width * bottom_height
        if blue_pixel_count < total_pixels * self.finish_area_threshold_ratio_:
            return False
        
        # 绘制轮廓
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        cv2.drawContours(cv_img_roi, contours, -1, (0, 0, 255), 3)
        
        return True

    def publish_finish_line(self, is_finish_line):
        finish_line_msg = String()
        finish_line_msg.data = "DETECTED" if is_finish_line else "NOT_DETECTED"
        self.finish_line_pub.publish(finish_line_msg)

    def init_params(self):
        # 车道线检测参数
        self.declare_parameter("lane_detection.roi_height_ratio", 3)
        self.declare_parameter("lane_detection.white_min_h", 0)
        self.declare_parameter("lane_detection.white_min_s", 0)
        self.declare_parameter("lane_detection.white_min_v", 150)
        self.declare_parameter("lane_detection.white_max_h", 180)
        self.declare_parameter("lane_detection.white_max_s", 50)
        self.declare_parameter("lane_detection.white_max_v", 255)
        self.declare_parameter("lane_detection.min_contour_area", 10000.0)
        self.declare_parameter("lane_detection.aspect_ratio_min", 0.2)
        self.declare_parameter("lane_detection.aspect_ratio_max", 5.0)

        # 斑马线检测参数
        self.declare_parameter("zebra_detection.roi_height_ratio", 5)
        self.declare_parameter("zebra_detection.yellow_min_h", 15)
        self.declare_parameter("zebra_detection.yellow_min_s", 30)
        self.declare_parameter("zebra_detection.yellow_min_v", 30)
        self.declare_parameter("zebra_detection.yellow_max_h", 35)
        self.declare_parameter("zebra_detection.yellow_max_s", 255)
        self.declare_parameter("zebra_detection.yellow_max_v", 255)
        self.declare_parameter("zebra_detection.area_threshold_ratio", 0.1)

        # 红绿灯检测参数
        self.declare_parameter("traffic_light.red_roi_height_ratio", 2)
        self.declare_parameter("traffic_light.red_min_h1", 0)
        self.declare_parameter("traffic_light.red_min_s", 50)
        self.declare_parameter("traffic_light.red_min_v", 50)
        self.declare_parameter("traffic_light.red_max_h1", 10)
        self.declare_parameter("traffic_light.red_max_s", 255)
        self.declare_parameter("traffic_light.red_max_v", 255)
        self.declare_parameter("traffic_light.red_min_h2", 170)
        self.declare_parameter("traffic_light.red_max_h2", 180)
        self.declare_parameter("traffic_light.min_red_area", 5000)

        # 终点线检测参数
        self.declare_parameter("finish_line.roi_height_ratio", 3)
        self.declare_parameter("finish_line.blue_min_h", 100)
        self.declare_parameter("finish_line.blue_min_s", 50)
        self.declare_parameter("finish_line.blue_min_v", 50)
        self.declare_parameter("finish_line.blue_max_h", 140)
        self.declare_parameter("finish_line.blue_max_s", 255)
        self.declare_parameter("finish_line.blue_max_v", 255)
        self.declare_parameter("finish_line.area_threshold_ratio", 0.1)

        # 获取参数值
        self.lane_roi_height_ratio_ = self.get_parameter("lane_detection.roi_height_ratio").value
        self.white_min_h_ = self.get_parameter("lane_detection.white_min_h").value
        self.white_min_s_ = self.get_parameter("lane_detection.white_min_s").value
        self.white_min_v_ = self.get_parameter("lane_detection.white_min_v").value
        self.white_max_h_ = self.get_parameter("lane_detection.white_max_h").value
        self.white_max_s_ = self.get_parameter("lane_detection.white_max_s").value
        self.white_max_v_ = self.get_parameter("lane_detection.white_max_v").value
        self.min_contour_area_ = self.get_parameter("lane_detection.min_contour_area").value
        self.aspect_ratio_min_ = self.get_parameter("lane_detection.aspect_ratio_min").value
        self.aspect_ratio_max_ = self.get_parameter("lane_detection.aspect_ratio_max").value

        self.zebra_roi_height_ratio_ = self.get_parameter("zebra_detection.roi_height_ratio").value
        self.yellow_min_h_ = self.get_parameter("zebra_detection.yellow_min_h").value
        self.yellow_min_s_ = self.get_parameter("zebra_detection.yellow_min_s").value
        self.yellow_min_v_ = self.get_parameter("zebra_detection.yellow_min_v").value
        self.yellow_max_h_ = self.get_parameter("zebra_detection.yellow_max_h").value
        self.yellow_max_s_ = self.get_parameter("zebra_detection.yellow_max_s").value
        self.yellow_max_v_ = self.get_parameter("zebra_detection.yellow_max_v").value
        self.zebra_area_threshold_ratio_ = self.get_parameter("zebra_detection.area_threshold_ratio").value

        self.red_roi_height_ratio_ = self.get_parameter("traffic_light.red_roi_height_ratio").value
        self.red_min_h1_ = self.get_parameter("traffic_light.red_min_h1").value
        self.red_min_s_ = self.get_parameter("traffic_light.red_min_s").value
        self.red_min_v_ = self.get_parameter("traffic_light.red_min_v").value
        self.red_max_h1_ = self.get_parameter("traffic_light.red_max_h1").value
        self.red_max_s_ = self.get_parameter("traffic_light.red_max_s").value
        self.red_max_v_ = self.get_parameter("traffic_light.red_max_v").value
        self.red_min_h2_ = self.get_parameter("traffic_light.red_min_h2").value
        self.red_max_h2_ = self.get_parameter("traffic_light.red_max_h2").value
        self.min_red_area_ = self.get_parameter("traffic_light.min_red_area").value

        self.finish_roi_height_ratio_ = self.get_parameter("finish_line.roi_height_ratio").value
        self.blue_min_h_ = self.get_parameter("finish_line.blue_min_h").value
        self.blue_min_s_ = self.get_parameter("finish_line.blue_min_s").value
        self.blue_min_v_ = self.get_parameter("finish_line.blue_min_v").value
        self.blue_max_h_ = self.get_parameter("finish_line.blue_max_h").value
        self.blue_max_s_ = self.get_parameter("finish_line.blue_max_s").value
        self.blue_max_v_ = self.get_parameter("finish_line.blue_max_v").value
        self.finish_area_threshold_ratio_ = self.get_parameter("finish_line.area_threshold_ratio").value

def main(args=None):
    rclpy.init(args=args)
    node = ComputerVision()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == "__main__":
    main()