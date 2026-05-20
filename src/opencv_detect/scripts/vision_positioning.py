#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
视觉定位节点
检测视野中的圆形色块标靶，计算标靶中心相对于图像中心的偏移量，
转换为机体坐标系下的三维偏移，发布到 /target_position 话题。

用于视觉导引降落：无人机根据偏移量修正目标点，实现精确对准。

话题接口：
  订阅：
    /usb_cam/image_raw (sensor_msgs/Image) - 相机图像
    /ekf/ekf_odom (nav_msgs/Odometry) - 飞行高度
    /detected_color (std_msgs/Int32) - 当前目标颜色
  发布：
    /target_position (geometry_msgs/PointStamped) - 色块中心偏移(机体坐标系)
    /vision_debug (sensor_msgs/Image) - 调试图像
"""

import rospy
import cv2
import numpy as np
from sensor_msgs.msg import Image
from geometry_msgs.msg import PointStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import Int32
from cv_bridge import CvBridge


class VisionPositioning:
    def __init__(self):
        self.bridge = CvBridge()
        self.current_image = None
        self.flight_height = 1.2  # 默认高度
        self.target_color = 0     # 目标颜色 (0=未知, 1=R, 2=G, 3=B)

        # 相机内参 (估算值，后续标定后修改)
        self.fx = 500.0
        self.fy = 500.0
        self.cx = 320.0
        self.cy = 240.0

        # 相机安装偏移 (相对于机体中心)
        # 相机在机体x正方向8cm，y轴无偏移
        self.cam_offset_x = 0.08  # meters
        self.cam_offset_y = 0.0

        # 图像尺寸
        self.img_w = 640
        self.img_h = 480

        # 检测参数
        self.min_area = 300       # 最小轮廓面积(像素)
        self.morph_kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))

        # HSV阈值
        self.hsv_ranges = {
            1: [  # 红色 (两段)
                (np.array([0, 80, 50]), np.array([10, 255, 255])),
                (np.array([160, 80, 50]), np.array([180, 255, 255]))
            ],
            2: [  # 绿色
                (np.array([35, 80, 50]), np.array([85, 255, 255]))
            ],
            3: [  # 蓝色
                (np.array([100, 80, 50]), np.array([130, 255, 255]))
            ]
        }

        # 中值滤波缓冲区
        self.offset_buffer_x = []
        self.offset_buffer_y = []
        self.buffer_size = 5

        # 检测状态
        self.detected = False
        self.target_pixel_u = 0
        self.target_pixel_v = 0
        self.target_radius = 0

        # ROS 接口
        image_topic = rospy.get_param("~image_topic", "/usb_cam/image_raw")
        self.image_sub = rospy.Subscriber(image_topic, Image, self.image_callback)
        self.odom_sub = rospy.Subscriber("/ekf/ekf_odom", Odometry, self.odom_callback)
        self.color_sub = rospy.Subscriber("/detected_color", Int32, self.color_callback)

        self.target_pub = rospy.Publisher("/target_position", PointStamped, queue_size=1)
        self.debug_pub = rospy.Publisher("/vision_debug", Image, queue_size=1)

        # 10Hz 定时器
        self.timer = rospy.Timer(rospy.Duration(0.1), self.timer_callback)

        rospy.loginfo("[VisionPositioning] Started. Publishing /target_position at 10Hz")

    def image_callback(self, msg):
        try:
            self.current_image = self.bridge.imgmsg_to_cv2(msg, "bgr8")
            h, w = self.current_image.shape[:2]
            if w != self.img_w or h != self.img_h:
                self.img_w = w
                self.img_h = h
                self.cx = w / 2.0
                self.cy = h / 2.0
        except Exception as e:
            rospy.logwarn("[VisionPositioning] cv_bridge error: %s", str(e))

    def odom_callback(self, msg):
        self.flight_height = msg.pose.pose.position.z

    def color_callback(self, msg):
        self.target_color = msg.data

    def detect_target(self, frame, color_code):
        """检测指定颜色的圆形标靶，返回 (cx, cy, radius, found)"""
        if color_code < 1 or color_code > 3:
            return 0, 0, 0, False

        # BGR -> HSV
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)

        # 颜色分割
        ranges = self.hsv_ranges[color_code]
        mask = np.zeros(hsv.shape[:2], dtype=np.uint8)
        for lower, upper in ranges:
            mask = mask | cv2.inRange(hsv, lower, upper)

        # 形态学处理：开运算去噪 + 闭运算填补空洞
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, self.morph_kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, self.morph_kernel)

        # 查找轮廓
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        if not contours:
            return 0, 0, 0, False

        # 取最大轮廓
        largest = max(contours, key=cv2.contourArea)
        area = cv2.contourArea(largest)

        if area < self.min_area:
            return 0, 0, 0, False

        # 最小外接圆
        (cx, cy), radius = cv2.minEnclosingCircle(largest)
        return int(cx), int(cy), radius, True

    def pixel_to_body(self, pixel_u, pixel_v):
        """像素坐标偏移转换为机体坐标系偏移"""
        # 像素偏移 (相对于图像中心)
        du = pixel_u - self.cx
        dv = pixel_v - self.cy

        # 转换为机体坐标 (Z = 飞行高度)
        # 注意：相机坐标系 x=右, y=下, z=前
        # 机体坐标系 x=前, y=左, z=上
        Z = max(self.flight_height, 0.1)  # 防止除零
        body_x = du * Z / self.fx + self.cam_offset_x  # 相机偏移补偿
        body_y = dv * Z / self.fy + self.cam_offset_y

        return body_x, body_y

    def median_filter(self, x, y):
        """中值滤波平滑输出"""
        self.offset_buffer_x.append(x)
        self.offset_buffer_y.append(y)

        if len(self.offset_buffer_x) > self.buffer_size:
            self.offset_buffer_x.pop(0)
            self.offset_buffer_y.pop(0)

        med_x = sorted(self.offset_buffer_x)[len(self.offset_buffer_x) // 2]
        med_y = sorted(self.offset_buffer_y)[len(self.offset_buffer_y) // 2]
        return med_x, med_y

    def timer_callback(self, event):
        if self.current_image is None:
            return
        if self.target_color < 1 or self.target_color > 3:
            self.detected = False
            return

        frame = self.current_image.copy()

        # 检测目标色块
        cx, cy, radius, found = self.detect_target(frame, self.target_color)
        self.detected = found

        if found:
            self.target_pixel_u = cx
            self.target_pixel_v = cy
            self.target_radius = radius

            # 像素偏移 -> 机体坐标偏移
            body_x, body_y = self.pixel_to_body(cx, cy)

            # 中值滤波
            smooth_x, smooth_y = self.median_filter(body_x, body_y)

            # 发布目标位置
            msg = PointStamped()
            msg.header.stamp = rospy.Time.now()
            msg.header.frame_id = "body"
            msg.point.x = smooth_x
            msg.point.y = smooth_y
            msg.point.z = self.flight_height
            self.target_pub.publish(msg)

            # 发布调试图像
            self.publish_debug(frame, cx, cy, radius, smooth_x, smooth_y)
        else:
            # 未检测到，清空缓冲区
            self.offset_buffer_x.clear()
            self.offset_buffer_y.clear()
            self.publish_debug(frame, 0, 0, 0, 0, 0)

    def publish_debug(self, frame, cx, cy, radius, offset_x, offset_y):
        """发布带标注的调试图像"""
        debug = frame.copy()
        h, w = debug.shape[:2]
        center_x, center_y = w // 2, h // 2

        # 画图像中心十字
        cv2.drawMarker(debug, (center_x, center_y), (0, 255, 255),
                       cv2.MARKER_CROSS, 20, 2)

        if self.detected and radius > 0:
            # 画检测到的色块圆
            cv2.circle(debug, (int(cx), int(cy)), int(radius), (0, 255, 0), 2)
            cv2.circle(debug, (int(cx), int(cy)), 4, (0, 0, 255), -1)

            # 画连线
            cv2.line(debug, (center_x, center_y), (int(cx), int(cy)), (255, 0, 0), 1)

            # 标注偏移量
            text = "dx={:.3f} dy={:.3f}m".format(offset_x, offset_y)
            cv2.putText(debug, text, (10, 30), cv2.FONT_HERSHEY_SIMPLEX,
                        0.7, (0, 255, 0), 2)
        else:
            cv2.putText(debug, "No target", (10, 30), cv2.FONT_HERSHEY_SIMPLEX,
                        0.7, (0, 0, 255), 2)

        # 高度信息
        htext = "H={:.2f}m".format(self.flight_height)
        cv2.putText(debug, htext, (10, h - 10), cv2.FONT_HERSHEY_SIMPLEX,
                    0.6, (255, 255, 255), 1)

        try:
            debug_msg = self.bridge.cv2_to_imgmsg(debug, "bgr8")
            self.debug_pub.publish(debug_msg)
        except Exception:
            pass


if __name__ == '__main__':
    rospy.init_node('vision_positioning_node')
    node = VisionPositioning()
    rospy.spin()
