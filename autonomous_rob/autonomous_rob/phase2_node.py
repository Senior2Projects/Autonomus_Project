#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, LaserScan
from geometry_msgs.msg import TwistStamped 
from cv_bridge import CvBridge
import cv2
import numpy as np

# --- STATE DEFINITIONS ---
STATE_FOLLOW_LANE_1 = 0
STATE_SWITCH_LEFT   = 1
STATE_FOLLOW_LANE_2 = 2
STATE_SWITCH_RIGHT  = 3
STATE_FINISH        = 4

class Phase2Node(Node):
    def __init__(self):
        super().__init__('phase2_node')

        # Subscribers
        self.sub_cam = self.create_subscription(Image, '/camera1/image_raw', self.image_callback, 10)
        self.sub_scan = self.create_subscription(LaserScan, '/ultrasonic_sensor', self.scan_callback, 10)
        
        self.publisher = self.create_publisher(TwistStamped, '/diff_drive_controller/cmd_vel', 10)
        self.bridge = CvBridge()

        # --- TUNING PARAMETERS ---
        self.linear_speed = 0.2
        self.kp = 0.005 
        
        # Black Line Detection
        self.dark_threshold = 60 
        self.min_area = 1000     
        
        # Green Line Detection (Finish Line)
        # HSV Range for Green
        self.green_lower = np.array([40, 50, 50]) 
        self.green_upper = np.array([80, 255, 255])
        
        # STOPPING CONDITIONS:
        # 1. Area must be large (meaning we are close)
        self.green_min_area = 20000 
        # 2. Centroid must be near bottom of image (0=top, 800=bottom)
        self.green_y_threshold = 700 

        self.obstacle_dist = 0.5 
        self.turn_duration = 4.0 # Seconds to turn blindly

        # Variables
        self.state = STATE_FOLLOW_LANE_1
        self.scan_distance = 99.0
        self.line_center = 0
        self.line_visible = False
        self.green_reached = False # True only when we are ON the line
        self.image_width = 800
        self.state_start_time = 0.0 

        self.get_logger().info("Phase 2 Node Started: Smart Green Line Logic Active")

    def scan_callback(self, msg):
        valid_ranges = [r for r in msg.ranges if r > 0.05 and r < 10.0]
        if valid_ranges:
            self.scan_distance = min(valid_ranges)
        else:
            self.scan_distance = 99.0

    def image_callback(self, msg):
        try:
            cv_image = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        except Exception as e:
            return

        height, width, _ = cv_image.shape
        self.image_width = width
        
        # 1. DETECT BLACK LINE (Lane Following)
        gray = cv2.cvtColor(cv_image, cv2.COLOR_BGR2GRAY)
        _, mask_line = cv2.threshold(gray, self.dark_threshold, 255, cv2.THRESH_BINARY_INV)
        M = cv2.moments(mask_line)
        
        if M['m00'] > self.min_area:
            self.line_visible = True
            self.line_center = int(M['m10'] / M['m00'])
            cv2.circle(cv_image, (self.line_center, int(M['m01'] / M['m00'])), 10, (0, 0, 255), -1)
        else:
            self.line_visible = False

        # 2. DETECT GREEN LINE (Finish Line)
        hsv = cv2.cvtColor(cv_image, cv2.COLOR_BGR2HSV)
        mask_green = cv2.inRange(hsv, self.green_lower, self.green_upper)
        M_green = cv2.moments(mask_green)

        # Logic: Check if Green is Big AND at the Bottom
        if M_green['m00'] > self.green_min_area:
            cy_green = int(M_green['m01'] / M_green['m00'])
            cx_green = int(M_green['m10'] / M_green['m00'])
            
            # Draw green indicator for debugging
            cv2.circle(cv_image, (cx_green, cy_green), 15, (0, 255, 0), -1)

            # Only stop if it's near the robot's wheels (bottom of image)
            if cy_green > self.green_y_threshold:
                self.green_reached = True
            else:
                self.green_reached = False
        else:
            self.green_reached = False

        self.control_loop()
        
        cv2.imshow("Camera View", cv_image)
        # cv2.imshow("Green Mask", mask_green) # Uncomment to debug green detection
        cv2.waitKey(1)

    def control_loop(self):
        cmd = TwistStamped()
        cmd.header.stamp = self.get_clock().now().to_msg()
        cmd.header.frame_id = 'base_link'
        
        current_time = self.get_clock().now().nanoseconds / 1e9
        elapsed = current_time - self.state_start_time

        # STATE MACHINE 

        # 1. FOLLOW LANE 1
        if self.state == STATE_FOLLOW_LANE_1:
            cmd.twist = self.get_line_follow_cmd()
            if self.scan_distance < self.obstacle_dist:
                self.get_logger().warn("Obstacle 1! Switching Left...")
                self.state = STATE_SWITCH_LEFT
                self.state_start_time = current_time

        # 2. SWITCH LEFT
        elif self.state == STATE_SWITCH_LEFT:
            if elapsed < self.turn_duration:
                cmd.twist.linear.x = 0.15
                cmd.twist.angular.z = 0.5  
            else:
                cmd.twist.linear.x = 0.1
                cmd.twist.angular.z = -0.1 
                if self.line_visible: 
                    self.get_logger().info("Line Found! Locking Left Lane.")
                    self.state = STATE_FOLLOW_LANE_2

        # 3. FOLLOW LANE 2
        elif self.state == STATE_FOLLOW_LANE_2:
            cmd.twist = self.get_line_follow_cmd()
            if self.scan_distance < self.obstacle_dist:
                self.get_logger().warn("Obstacle 2! Switching Right...")
                self.state = STATE_SWITCH_RIGHT
                self.state_start_time = current_time

        # 4. SWITCH RIGHT
        elif self.state == STATE_SWITCH_RIGHT:
            if elapsed < self.turn_duration:
                cmd.twist.linear.x = 0.15
                cmd.twist.angular.z = -0.5 
            else:
                cmd.twist.linear.x = 0.1
                cmd.twist.angular.z = 0.1 
                
                # Lock on if we see the lane OR if we accidentally landed on the finish
                if self.line_visible or self.green_reached:
                    self.get_logger().info("Lane Found! Heading to Finish.")
                    self.state = STATE_FINISH

        # 5. FINISH LINE LOGIC
        elif self.state == STATE_FINISH:
            
            # STOP condition: Are we physically ON the Green Line?
            if self.green_reached:
                cmd.twist.linear.x = 0.0
                cmd.twist.angular.z = 0.0
                self.get_logger().info("GREEN LINE REACHED! Mission Complete.")
            
            # If not yet, keep driving
            else:
                if self.line_visible:
                    cmd.twist = self.get_line_follow_cmd()
                else:
                    # Bravery Mode: If line is lost momentarily, drive straight to find green
                    cmd.twist.linear.x = 0.2
                    cmd.twist.angular.z = 0.0

        self.publisher.publish(cmd)

    def get_line_follow_cmd(self):
        t = TwistStamped().twist
        if self.line_visible:
            error = (self.image_width / 2) - self.line_center
            t.linear.x = self.linear_speed
            t.angular.z = self.kp * error
        else:
            t.linear.x = 0.0
            t.angular.z = 0.0
        return t

def main(args=None):
    rclpy.init(args=args)
    node = Phase2Node()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            stop_msg = TwistStamped()
            stop_msg.header.stamp = node.get_clock().now().to_msg()
            stop_msg.header.frame_id = 'base_link'
            stop_msg.twist.linear.x = 0.0
            stop_msg.twist.angular.z = 0.0
            node.publisher.publish(stop_msg)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        cv2.destroyAllWindows()

if __name__ == '__main__':
    main()