#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
import time
import math

class SquareMoveStop(Node):
    def __init__(self):
        super().__init__('square_move_stop')
        
        # Publishers & Subscribers
        self.publisher_ = self.create_publisher(Twist, '/cmd_vel', 10)
        self.scan_subscription = self.create_subscription(
            LaserScan, '/ultrasonic_scan', self.scan_callback, 10)
        
        # Movement Parameters
        self.linear_speed = 0.2      # m/s
        self.angular_speed = 0.5     # rad/s
        self.side_threshold = 0.3    # 30cm detection distance
        
        # Time calculation for perfect square
        # For a square: each side travels same distance, each turn is 90 degrees
        self.side_distance = 0.6     # meters (distance to travel per side)
        self.forward_time = self.side_distance / self.linear_speed  # time = distance / speed
        self.turn_time = (math.pi / 2) / self.angular_speed  # time = angle / angular_speed
        
        # State Management
        self.arm_detected = False
        self.is_waiting = False
        
        self.get_logger().info('SquareMoveStop node initialized')
        self.get_logger().info(f'Linear speed: {self.linear_speed} m/s')
        self.get_logger().info(f'Angular speed: {self.angular_speed} rad/s')
        self.get_logger().info(f'Side distance: {self.side_distance} m')
        self.get_logger().info(f'Forward time per side: {self.forward_time:.3f} seconds')
        self.get_logger().info(f'Turn time per corner: {self.turn_time:.3f} seconds')
        
        # Start the square movement
        self.draw_square()
    
    def scan_callback(self, msg):
        """Check if any ray in the sensor detects an object within threshold"""
        if len(msg.ranges) == 0:
            return
        
        min_range = min(msg.ranges)
        
        # Avoid detecting during waiting period
        if not self.is_waiting:
            if min_range < self.side_threshold and min_range > 0:
                if not self.arm_detected:
                    self.get_logger().info(f'Arm detected at {min_range:.2f}m! Stopping...')
                    self.arm_detected = True
            else:
                self.arm_detected = False
    
    def stop(self):
        """Publish zero velocity and wait briefly"""
        msg = Twist()
        msg.linear.x = 0.0
        msg.angular.z = 0.0
        self.publisher_.publish(msg)
        time.sleep(0.5)  # Important: pause ensures full stop
    
    def move_forward(self, duration=None):
        """Move forward for specified duration"""
        if duration is None:
            duration = self.forward_time
        
        msg = Twist()
        msg.linear.x = self.linear_speed
        msg.angular.z = 0.0
        
        end_time = time.time() + duration
        
        # Check for arm detection during movement
        while time.time() < end_time:
            if self.arm_detected:
                self.handle_interaction()
                return
            
            self.publisher_.publish(msg)
            time.sleep(0.01)  # 10ms publish rate
        
        self.stop()
    
    def turn_left(self, duration=None):
        """Turn 90 degrees to the left"""
        if duration is None:
            duration = self.turn_time
        
        msg = Twist()
        msg.linear.x = 0.0
        msg.angular.z = self.angular_speed
        
        end_time = time.time() + duration
        
        # Check for arm detection during turning
        while time.time() < end_time:
            if self.arm_detected:
                self.handle_interaction()
                return
            
            self.publisher_.publish(msg)
            time.sleep(0.01)  # 10ms publish rate
        
        self.stop()
    
    def handle_interaction(self):
        """Stop and wait for arm interaction"""
        self.is_waiting = True
        self.get_logger().info('Waiting for Arm end-effector to touch blue box...')
        
        # Publish stop command
        self.stop()
        
        # Wait 5 seconds
        time.sleep(5.0)
        
        self.is_waiting = False
        self.arm_detected = False
        
        self.get_logger().info('Interaction complete. Resuming square path.')
    
    def draw_square(self):
        """Draw perfect squares continuously - 4 turns per square, repeats forever"""
        try:
            # Wait for connections to establish
            time.sleep(1.0)
            
            self.get_logger().info('Starting continuous square movement (4 turns = 1 square)...')
            
            # Loop infinitely - continuous cycle of move + turn
            turn_count = 0
            while True:
                turn_count += 1
                side_in_square = ((turn_count - 1) % 4) + 1
                
                self.get_logger().info(f'Turn #{turn_count} (Side {side_in_square}/4)')
                
                self.move_forward()
                self.turn_left()
                
        except KeyboardInterrupt:
            self.get_logger().info('Shutting down...')
        finally:
            self.stop()

def main(args=None):
    rclpy.init(args=args)
    node = SquareMoveStop()
    rclpy.shutdown()

if __name__ == '__main__':
    main()

