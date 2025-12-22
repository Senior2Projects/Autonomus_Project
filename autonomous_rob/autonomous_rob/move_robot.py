#!/usr/bin/env python3


import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from geometry_msgs.msg import TwistStamped 
from cv_bridge import CvBridge
import cv2
import numpy as np

class LineFollower(Node):
    def __init__(self):
        super().__init__('line_follower_node')

        self.subscription = self.create_subscription(
            Image,
            '/camera1/image_raw',
            self.image_callback,
            10)
        
        self.publisher = self.create_publisher(
            TwistStamped,
            '/diff_drive_controller/cmd_vel',
            10)

        self.bridge = CvBridge()

        # --- TUNING PARAMETERS ---
        self.linear_speed = 0.2
        self.kp = 0.003
        self.dark_threshold = 60 
        
        # If the detected blob is smaller than this (in pixels), we stop.
        self.min_area = 2000 

        self.get_logger().info("Line Follower Node Started (End-of-Lane Detection Active)")

    def image_callback(self, msg):
        try:
            cv_image = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        except Exception as e:
            self.get_logger().error(f"CvBridge Error: {e}")
            return

        height, width, _ = cv_image.shape
        gray = cv2.cvtColor(cv_image, cv2.COLOR_BGR2GRAY)
        
        # Threshold: Black items become White in the mask
        _, mask = cv2.threshold(gray, self.dark_threshold, 255, cv2.THRESH_BINARY_INV)

        # Calculate Moments
        M = cv2.moments(mask)

        cmd = TwistStamped()
        cmd.header.stamp = self.get_clock().now().to_msg()
        cmd.header.frame_id = 'base_link' 

        # M['m00'] is the Area of the blob in pixels
        detected_area = M['m00']

        # LOGIC: Only drive if the blob is big enough
        if detected_area > self.min_area:
            cx = int(M['m10'] / M['m00'])
            cy = int(M['m01'] / M['m00'])

            # Visual Debug: Draw circle at centroid
            cv2.circle(cv_image, (cx, cy), 10, (0, 0, 255), -1)

            image_center = width / 2
            error = image_center - cx
            angular_z = self.kp * error

            cmd.twist.linear.x = self.linear_speed
            cmd.twist.angular.z = angular_z
            
            # Optional: Log the area to help you tune self.min_area
            # self.get_logger().info(f"Area: {detected_area}")

        else:
            # LANE ENDED or LOST
            self.get_logger().warn(f"Lane Ended! (Area: {detected_area} < {self.min_area}) Stopping.")
            cmd.twist.linear.x = 0.0
            cmd.twist.angular.z = 0.0

        self.publisher.publish(cmd)

        cv2.imshow("Mask", mask)
        cv2.imshow("Camera View", cv_image)
        cv2.waitKey(1)

def main(args=None):
    rclpy.init(args=args)
    node = LineFollower()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        stop_msg = TwistStamped()
        stop_msg.header.stamp = node.get_clock().now().to_msg()
        stop_msg.header.frame_id = 'base_link'
        node.publisher.publish(stop_msg)
        node.destroy_node()
        rclpy.shutdown()
        cv2.destroyAllWindows()

if __name__ == '__main__':
    main()