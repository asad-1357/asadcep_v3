#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import math
import time

class RobotCalibration(Node):
    def __init__(self):
        super().__init__('robot_calibration')
        
        self.publisher_ = self.create_publisher(Twist, '/cmd_vel', 10)
        self.odom_subscription = self.create_subscription(
            Odometry, '/odom', self.odom_callback, 10)
        
        # Store odometry data
        self.start_x = 0.0
        self.start_y = 0.0
        self.start_theta = 0.0
        self.current_x = 0.0
        self.current_y = 0.0
        self.current_theta = 0.0
        
        self.linear_speed = 0.2      # m/s
        self.angular_speed = 0.5     # rad/s
        
        time.sleep(1.0)
        self.calibrate()
    
    def euler_from_quaternion(self, quaternion):
        """Convert quaternion to Euler angles (yaw only)"""
        x = quaternion.x
        y = quaternion.y
        z = quaternion.z
        w = quaternion.w
        
        yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
        return yaw
    
    def odom_callback(self, msg):
        """Update robot position from odometry"""
        self.current_x = msg.pose.pose.position.x
        self.current_y = msg.pose.pose.position.y
        self.current_theta = self.euler_from_quaternion(msg.pose.pose.orientation)
    
    def move_for_time(self, duration, is_angular=False):
        """Move for specified duration"""
        msg = Twist()
        if is_angular:
            msg.angular.z = self.angular_speed
        else:
            msg.linear.x = self.linear_speed
        
        end_time = time.time() + duration
        while time.time() < end_time:
            self.publisher_.publish(msg)
            time.sleep(0.01)
        
        # Stop
        stop_msg = Twist()
        self.publisher_.publish(stop_msg)
        time.sleep(0.5)
    
    def calibrate(self):
        """Calibrate forward and turn times"""
        try:
            self.get_logger().info('='*60)
            self.get_logger().info('ROBOT CALIBRATION SCRIPT')
            self.get_logger().info('='*60)
            
            # Test 1: Forward movement for 2 seconds
            self.get_logger().info('\n[TEST 1] Moving forward for 2 seconds at 0.2 m/s...')
            self.get_logger().info('Please measure: Does robot move ~0.4 meters?')
            
            self.start_x = self.current_x
            self.start_y = self.current_y
            self.move_for_time(2.0, is_angular=False)
            
            distance = math.sqrt(
                (self.current_x - self.start_x)**2 + 
                (self.current_y - self.start_y)**2
            )
            self.get_logger().info(f'Result: Distance traveled = {distance:.3f} m')
            self.get_logger().info(f'Actual linear speed = {distance/2.0:.3f} m/s')
            
            # Test 2: Turn for 3.14 seconds
            self.get_logger().info('\n[TEST 2] Turning for 3.14 seconds at 0.5 rad/s...')
            self.get_logger().info('Please measure: Does robot turn ~90 degrees?')
            
            self.start_theta = self.current_theta
            self.move_for_time(3.1416, is_angular=True)
            
            angle_turned = abs(self.current_theta - self.start_theta)
            if angle_turned > math.pi:
                angle_turned = 2 * math.pi - angle_turned
            
            self.get_logger().info(f'Result: Angle turned = {math.degrees(angle_turned):.2f}°')
            self.get_logger().info(f'Actual angular speed = {angle_turned/3.1416:.3f} rad/s')
            
            # Calculate correct times for 0.6m per side
            self.get_logger().info('\n[CALIBRATION RESULTS]')
            self.get_logger().info('='*60)
            
            actual_linear_speed = distance / 2.0
            target_distance = 0.6  # meters
            correct_forward_time = target_distance / actual_linear_speed
            
            actual_angular_speed = angle_turned / 3.1416
            target_angle = math.pi / 2
            correct_turn_time = target_angle / actual_angular_speed
            
            self.get_logger().info(f'For 0.6m per side:')
            self.get_logger().info(f'  Actual linear speed: {actual_linear_speed:.4f} m/s')
            self.get_logger().info(f'  Correct forward_time: {correct_forward_time:.4f} seconds')
            
            self.get_logger().info(f'\nFor 90° turn:')
            self.get_logger().info(f'  Actual angular speed: {actual_angular_speed:.4f} rad/s')
            self.get_logger().info(f'  Correct turn_time: {correct_turn_time:.4f} seconds')
            
            self.get_logger().info('\n[UPDATE YOUR SCRIPT WITH:]')
            self.get_logger().info(f'self.linear_speed = {actual_linear_speed:.4f}')
            self.get_logger().info(f'self.angular_speed = {actual_angular_speed:.4f}')
            self.get_logger().info(f'self.forward_time = {correct_forward_time:.4f}')
            self.get_logger().info(f'self.turn_time = {correct_turn_time:.4f}')
            self.get_logger().info('='*60)
            
        except KeyboardInterrupt:
            self.get_logger().info('Calibration interrupted')
        finally:
            stop_msg = Twist()
            self.publisher_.publish(stop_msg)

def main(args=None):
    rclpy.init(args=args)
    node = RobotCalibration()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
