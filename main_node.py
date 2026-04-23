#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import math
from dataclasses import dataclass

import cv2
import numpy as np
import rospy
from cv_bridge import CvBridge, CvBridgeError
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Image, LaserScan
from tf.transformations import euler_from_quaternion


@dataclass
class LaneResult:
    valid: bool = False
    target_x: int = 320
    error_px: int = 0
    angular_z: float = 0.0
    line_count: int = 0


class HotshotController:
    def __init__(self):
        self.bridge = CvBridge()

        # Parameters
        self.cmd_topic = rospy.get_param("~cmd_topic", "/cmd_vel")
        self.image_topic = rospy.get_param("~image_topic", "/d435/color/image_raw")
        self.scan_topic = rospy.get_param("~scan_topic", "/scan")
        self.odom_topic = rospy.get_param("~odom_topic", "/odom")
        self.debug_view = rospy.get_param("~debug_view", False)
        self.publish_rate_hz = rospy.get_param("~publish_rate_hz", 15.0)

        self.base_speed = rospy.get_param("~base_speed", 0.26)
        self.max_angular = rospy.get_param("~max_angular", 0.45)
        self.kp_lane = rospy.get_param("~kp_lane", 0.0045)
        self.min_speed_scale = rospy.get_param("~min_speed_scale", 0.30)

        self.front_angle_deg = rospy.get_param("~front_angle_deg", 30.0)
        self.stop_distance_m = rospy.get_param("~stop_distance_m", 0.35)
        self.slow_distance_m = rospy.get_param("~slow_distance_m", 0.60)
        self.min_front_samples = rospy.get_param("~min_front_samples", 3)

        self.hsv_lower = np.array(rospy.get_param("~lane_hsv_lower", [12, 87, 0]), dtype=np.uint8)
        self.hsv_upper = np.array(rospy.get_param("~lane_hsv_upper", [44, 255, 255]), dtype=np.uint8)
        self.roi_top = rospy.get_param("~roi_top", 220)
        self.roi_bottom = rospy.get_param("~roi_bottom", 480)
        self.min_line_length = rospy.get_param("~min_line_length", 80)
        self.max_line_gap = rospy.get_param("~max_line_gap", 60)
        self.hough_threshold = rospy.get_param("~hough_threshold", 50)

        # State
        self.latest_image = None
        self.latest_edges = None
        self.latest_lane_debug = None
        self.latest_laser_debug = np.zeros((500, 500, 3), np.uint8)
        self.latest_lane = LaneResult()
        self.latest_odom_yaw = 0.0
        self.front_min_distance = float("inf")
        self.front_sample_count = 0
        self.obstacle_stop = True  # fail safe until scan arrives
        self.scan_received = False

        self.cmd_pub = rospy.Publisher(self.cmd_topic, Twist, queue_size=10)
        rospy.Subscriber(self.image_topic, Image, self.image_callback, queue_size=1)
        rospy.Subscriber(self.scan_topic, LaserScan, self.scan_callback, queue_size=1)
        rospy.Subscriber(self.odom_topic, Odometry, self.odom_callback, queue_size=1)

        self.timer = rospy.Timer(rospy.Duration(1.0 / self.publish_rate_hz), self.publish_control)

    def image_callback(self, msg: Image) -> None:
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        except CvBridgeError as exc:
            rospy.logwarn_throttle(2.0, "cv_bridge conversion failed: %s", exc)
            return

        self.latest_image = frame
        self.latest_lane = self.compute_lane(frame)

        if self.debug_view:
            self.show_debug_windows()

    def scan_callback(self, msg: LaserScan) -> None:
        self.scan_received = True
        front_ranges = []
        laser_image = np.zeros((500, 500, 3), np.uint8)
        center_x, center_y = 250, 250
        scale = 100.0
        front_half_angle = math.radians(self.front_angle_deg)

        for i, distance in enumerate(msg.ranges):
            if not np.isfinite(distance):
                continue
            if distance < msg.range_min or distance > msg.range_max:
                continue

            angle = msg.angle_min + i * msg.angle_increment
            px = int(distance * scale * math.cos(angle))
            py = int(distance * scale * math.sin(angle))

            color = (255, 255, 255)
            if abs(angle) <= front_half_angle:
                color = (255, 0, 0)
                front_ranges.append(distance)
                if distance <= self.stop_distance_m:
                    color = (0, 0, 255)

            cv2.line(laser_image, (center_x, center_y), (center_x + px, center_y + py), color, 1)

        cv2.line(laser_image, (center_x, center_y), (center_x + 100, center_y), (0, 255, 255), 2)
        self.latest_laser_debug = laser_image

        self.front_sample_count = len(front_ranges)
        if self.front_sample_count >= self.min_front_samples:
            self.front_min_distance = min(front_ranges)
            self.obstacle_stop = self.front_min_distance <= self.stop_distance_m
        else:
            self.front_min_distance = float("inf")
            self.obstacle_stop = False

    def odom_callback(self, msg: Odometry) -> None:
        q = msg.pose.pose.orientation
        _, _, yaw = euler_from_quaternion([q.x, q.y, q.z, q.w])
        self.latest_odom_yaw = yaw

    def compute_lane(self, frame: np.ndarray) -> LaneResult:
        debug_frame = frame.copy()
        height, width = frame.shape[:2]
        roi_top = max(0, min(self.roi_top, height - 1))
        roi_bottom = max(roi_top + 1, min(self.roi_bottom, height))

        roi = frame[roi_top:roi_bottom, :]
        hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, self.hsv_lower, self.hsv_upper)

        kernel = np.ones((3, 3), np.uint8)
        mask = cv2.erode(mask, kernel, iterations=1)
        mask = cv2.dilate(mask, kernel, iterations=2)

        edges = cv2.Canny(mask, 50, 150, apertureSize=3)
        lines = cv2.HoughLinesP(
            edges,
            rho=1,
            theta=np.pi / 180,
            threshold=self.hough_threshold,
            minLineLength=self.min_line_length,
            maxLineGap=self.max_line_gap,
        )

        self.latest_edges = edges
        self.latest_lane_debug = debug_frame

        if lines is None:
            return LaneResult(valid=False)

        xs = []
        ys = []
        valid_line_count = 0

        for line in lines:
            x1, y1, x2, y2 = line[0]
            length = math.hypot(x2 - x1, y2 - y1)
            if y1 == y2 or length < self.min_line_length:
                continue

            valid_line_count += 1
            xs.extend([x1, x2])
            ys.extend([y1 + roi_top, y2 + roi_top])
            cv2.line(debug_frame, (x1, y1 + roi_top), (x2, y2 + roi_top), (0, 0, 255), 2)

        if len(xs) < 4:
            return LaneResult(valid=False, line_count=valid_line_count)

        fit = np.polyfit(ys, xs, 1)
        target_y = min(height - 1, roi_bottom - 1)
        target_x = int(fit[0] * target_y + fit[1])
        target_x = max(0, min(width - 1, target_x))

        image_center_x = width // 2
        error_px = image_center_x - target_x
        angular_z = float(np.clip(error_px * self.kp_lane, -self.max_angular, self.max_angular))

        cv2.circle(debug_frame, (target_x, target_y), 6, (255, 255, 0), -1)
        cv2.line(debug_frame, (image_center_x, target_y - 20), (image_center_x, target_y + 20), (0, 255, 255), 2)

        return LaneResult(
            valid=True,
            target_x=target_x,
            error_px=error_px,
            angular_z=angular_z,
            line_count=valid_line_count,
        )

    def compute_speed(self) -> float:
        if self.obstacle_stop:
            return 0.0

        speed_scale = 1.0
        if self.latest_lane.valid:
            turn_scale = 1.0 - min(abs(self.latest_lane.angular_z) / max(self.max_angular, 1e-6), 1.0)
            speed_scale *= max(self.min_speed_scale, turn_scale)
        else:
            speed_scale *= 0.0

        if np.isfinite(self.front_min_distance) and self.front_min_distance < self.slow_distance_m:
            obstacle_scale = max(
                0.2,
                (self.front_min_distance - self.stop_distance_m) / max(self.slow_distance_m - self.stop_distance_m, 1e-6),
            )
            speed_scale *= obstacle_scale

        return self.base_speed * speed_scale

    def publish_control(self, _event) -> None:
        twist = Twist()

        if not self.scan_received:
            self.cmd_pub.publish(twist)
            return

        if self.latest_lane.valid and not self.obstacle_stop:
            twist.linear.x = self.compute_speed()
            twist.angular.z = self.latest_lane.angular_z
        else:
            twist.linear.x = 0.0
            twist.angular.z = 0.0

        self.cmd_pub.publish(twist)

    def show_debug_windows(self) -> None:
        if self.latest_image is not None and self.latest_lane_debug is not None:
            cv2.imshow("hotshot_raw", self.latest_lane_debug)
        if self.latest_edges is not None:
            cv2.imshow("hotshot_edges", self.latest_edges)
        if self.latest_laser_debug is not None:
            cv2.imshow("hotshot_lidar", self.latest_laser_debug)
        cv2.waitKey(1)


def main() -> None:
    rospy.init_node("main_node")
    HotshotController()
    rospy.loginfo("hotshot main_node started")
    rospy.spin()


if __name__ == "__main__":
    main()
