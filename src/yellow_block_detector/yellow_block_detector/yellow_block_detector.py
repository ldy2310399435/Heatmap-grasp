#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo
from geometry_msgs.msg import PointStamped
from cv_bridge import CvBridge
import cv2
import numpy as np
import message_filters

class YellowBlockDetector(Node):
    def __init__(self):
        super().__init__('yellow_block_detector')
        
        # 参数设置
        self.declare_parameter('color_lower', [20, 100, 100])
        self.declare_parameter('color_upper', [30, 255, 255])
        self.declare_parameter('min_area', 500)
        
        # 获取参数
        self.color_lower = np.array(self.get_parameter('color_lower').value, dtype=np.uint8)
        self.color_upper = np.array(self.get_parameter('color_upper').value, dtype=np.uint8)
        self.min_area = self.get_parameter('min_area').value
        
        self.bridge = CvBridge()
        
        # 创建发布者
        self.center_pub = self.create_publisher(PointStamped, 'yellow_block_center', 10)
        self.debug_pub = self.create_publisher(Image, 'yellow_block_debug', 10)
        
        # 创建订阅者（使用消息过滤器同步彩色图像和深度图像）
        self.color_sub = message_filters.Subscriber(self, Image, '/camera/camera/color/image_raw')
        self.depth_sub = message_filters.Subscriber(self, Image, '/camera/camera/aligned_depth_to_color/image_raw')
        self.camera_info_sub = self.create_subscription(
            CameraInfo, '/camera/camera/color/camera_info', self.camera_info_callback, 10)
        
        # 同步彩色和深度图像
        self.ts = message_filters.TimeSynchronizer([self.color_sub, self.depth_sub], 10)
        self.ts.registerCallback(self.image_callback)
        
        # 相机内参
        self.camera_info = None
        
        self.get_logger().info("Yellow Block Detector initialized")
    
    def camera_info_callback(self, msg):
        """存储相机内参"""
        if self.camera_info is None:
            self.camera_info = msg
            self.get_logger().info("Received camera info")
    
    def image_callback(self, color_msg, depth_msg):
        """处理同步的彩色和深度图像"""
        if self.camera_info is None:
            self.get_logger().warn("Camera info not received yet")
            return
        
        try:
            # 转换图像消息为OpenCV格式
            color_image = self.bridge.imgmsg_to_cv2(color_msg, 'bgr8')
            depth_image = self.bridge.imgmsg_to_cv2(depth_msg, '16UC1')
        except Exception as e:
            self.get_logger().error(f"Error converting image: {str(e)}")
            return
        
        # 检测黄色木块
        centers_2d, mask = self.detect_yellow_blocks(color_image)
        
        if len(centers_2d) > 0:
            # 计算3D坐标（使用第一个检测到的木块）
            center_3d = self.calculate_3d_center(centers_2d[0], depth_image)
            
            if center_3d is not None:
                # 发布3D坐标
                point_msg = PointStamped()
                point_msg.header = color_msg.header
                point_msg.point.x = center_3d[0]
                point_msg.point.y = center_3d[1]
                point_msg.point.z = center_3d[2]
                self.center_pub.publish(point_msg)
                
                self.get_logger().info(f"Yellow block center at: {center_3d}")
        
        # 发布调试图像
        debug_image = self.create_debug_image(color_image, mask, centers_2d)
        try:
            debug_msg = self.bridge.cv2_to_imgmsg(debug_image, 'bgr8')
            debug_msg.header = color_msg.header
            self.debug_pub.publish(debug_msg)
        except Exception as e:
            self.get_logger().error(f"Error publishing debug image: {str(e)}")
    
    def detect_yellow_blocks(self, image):
        """检测图像中的黄色木块"""
        # 转换到HSV颜色空间
        hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
        
        # 创建黄色掩码
        mask = cv2.inRange(hsv, self.color_lower, self.color_upper)
        
        # 形态学操作去除噪声
        kernel = np.ones((5, 5), np.uint8)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        
        # 查找轮廓
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        
        centers = []
        for contour in contours:
            # 计算轮廓面积
            area = cv2.contourArea(contour)
            if area < self.min_area:
                continue
            
            # 计算轮廓的矩和中心点
            M = cv2.moments(contour)
            if M["m00"] != 0:
                cX = int(M["m10"] / M["m00"])
                cY = int(M["m01"] / M["m00"])
                centers.append((cX, cY))
        
        return centers, mask
    
    def calculate_3d_center(self, center_2d, depth_image):
        """计算2D中心点对应的3D坐标"""
        x, y = center_2d
        
        # 检查坐标是否在图像范围内
        if (x < 0 or x >= depth_image.shape[1] or 
            y < 0 or y >= depth_image.shape[0]):
            return None
        
        # 获取深度值（单位：毫米）
        depth = depth_image[y, x]
        
        # 如果深度为0，表示无效测量
        if depth == 0:
            return None
        
        # 将深度转换为米
        depth_m = depth / 1000.0
        
        # 使用相机内参将2D像素坐标转换为3D相机坐标
        fx = self.camera_info.k[0]
        fy = self.camera_info.k[4]
        cx = self.camera_info.k[2]
        cy = self.camera_info.k[5]
        
        # 计算3D坐标
        z = depth_m
        x = (x - cx) * z / fx
        y = (y - cy) * z / fy
        
        return (x, y, z)
    
    def create_debug_image(self, image, mask, centers):
        """创建调试图像，显示检测结果"""
        # 创建掩码的彩色版本
        mask_color = cv2.cvtColor(mask, cv2.COLOR_GRAY2BGR)
        
        # 在原图上绘制检测结果
        debug_image = image.copy()
        for center in centers:
            cv2.circle(debug_image, center, 5, (0, 255, 0), -1)
            cv2.putText(debug_image, f"({center[0]}, {center[1]})", 
                       (center[0] + 10, center[1]), 
                       cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)
        
        # 水平拼接原图和掩码
        debug_image = np.hstack((debug_image, mask_color))
        
        return debug_image

def main(args=None):
    rclpy.init(args=args)
    node = YellowBlockDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
