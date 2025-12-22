#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TwistStamped
import math
import random

class DriftNode(Node):
    def __init__(self):
        super().__init__('drift_node')
        self.publisher = self.create_publisher(TwistStamped, '/diff_drive_controller/cmd_vel', 10)
        self.timer = self.create_timer(0.1, self.timer_callback)
        
        # Drift parameters
        self.max_linear = 0.8  # Fast speed
        self.drift_angular = 4.5 # Very high rotation
        
        self.state = "ACCEL"
        self.start_time = self.get_clock().now().nanoseconds / 1e9
        
        self.get_logger().info("Drift Node Started: Preparing to shred tires...")

    def timer_callback(self):
        now = self.get_clock().now().nanoseconds / 1e9
        elapsed = now - self.start_time
        
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'

        # DRIFT STATE MACHINE
        if self.state == "ACCEL":
            # 1. Straight line acceleration
            msg.twist.linear.x = self.max_linear
            msg.twist.angular.z = 0.0
            if elapsed > 2.0:
                self.state = "ENTRY"
                self.start_time = now

        elif self.state == "ENTRY":
            # 2. Aggressive flick into the turn
            msg.twist.linear.x = self.max_linear * 0.8
            msg.twist.angular.z = self.drift_angular
            if elapsed > 0.5:
                self.state = "SLIDE"
                self.start_time = now

        elif self.state == "SLIDE":
            # 3. The Slide: High rotation, decreasing speed
            # Add a little "jitter" to make it look like tires fighting for grip
            jitter = random.uniform(-0.2, 0.2)
            msg.twist.linear.x = self.max_linear * (0.6 - (elapsed * 0.1))
            msg.twist.angular.z = self.drift_angular + jitter
            
            if elapsed > 1.5:
                self.state = "COUNTER"
                self.start_time = now

        elif self.state == "COUNTER":
            # 4. Counter-steer: Quick flick the other way to straighten out
            msg.twist.linear.x = 0.2
            msg.twist.angular.z = -self.drift_angular * 0.8
            if elapsed > 0.4:
                self.state = "ACCEL"
                self.start_time = now

        self.publisher.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    node = DriftNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        # Stop the robot on exit
        stop_msg = TwistStamped()
        stop_msg.header.stamp = node.get_clock().now().to_msg()
        node.publisher.publish(stop_msg)
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()