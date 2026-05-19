#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
import time

class RobotDebug(Node):
    def __init__(self):
        super().__init__('robot_debug')
        
        self.publisher_ = self.create_publisher(Twist, '/cmd_vel', 10)
        
        self.odom_received = False
        self.laser_received = False
        self.odom_data = None
        self.laser_data = None
        
        self.odom_subscription = self.create_subscription(
            Odometry, '/odom', self.odom_callback, 10)
        
        self.laser_subscription = self.create_subscription(
            LaserScan, '/ultrasonic_scan', self.laser_callback, 10)
        
        self.get_logger().info('Waiting 3 seconds for connections...')
        time.sleep(3.0)
        
        self.debug()
    
    def odom_callback(self, msg):
        self.odom_received = True
        self.odom_data = msg
    
    def laser_callback(self, msg):
        self.laser_received = True
        self.laser_data = msg
    
    def debug(self):
        self.get_logger().info('='*60)
        self.get_logger().info('ROBOT DEBUG - CHECKING CONNECTIONS')
        self.get_logger().info('='*60)
        
        # Check 1: Can we publish to /cmd_vel?
        self.get_logger().info('\n[CHECK 1] Publishing test command to /cmd_vel...')
        test_msg = Twist()
        test_msg.linear.x = 0.1
        self.publisher_.publish(test_msg)
        self.get_logger().info('✓ Successfully published to /cmd_vel')
        
        # Check 2: Do we receive odometry?
        self.get_logger().info('\n[CHECK 2] Checking /odom topic...')
        if self.odom_received:
            self.get_logger().info('✓ Odometry received!')
            self.get_logger().info(f'  Position: x={self.odom_data.pose.pose.position.x:.3f}, y={self.odom_data.pose.pose.position.y:.3f}')
        else:
            self.get_logger().error('✗ NO ODOMETRY DATA - Gazebo simulation may not be running!')
        
        # Check 3: Do we receive laser data?
        self.get_logger().info('\n[CHECK 3] Checking /ultrasonic_scan topic...')
        if self.laser_received:
            self.get_logger().info('✓ Laser scan received!')
            self.get_logger().info(f'  Number of rays: {len(self.laser_data.ranges)}')
            self.get_logger().info(f'  Min range: {min(self.laser_data.ranges):.3f}m')
        else:
            self.get_logger().error('✗ NO LASER DATA - Check sensor in URDF!')
        
        self.get_logger().info('\n' + '='*60)
        self.get_logger().info('[NEXT STEPS]')
        self.get_logger().info('='*60)
        
        if not self.odom_received:
            self.get_logger().error('START GAZEBO FIRST:')
            self.get_logger().error('$ ros2 launch <launch_file>')
        else:
            self.get_logger().info('✓ Everything looks good!')
            self.get_logger().info('You can now run the square movement script')
        
        # Stop robot
        stop_msg = Twist()
        self.publisher_.publish(stop_msg)

def main(args=None):
    rclpy.init(args=args)
    node = RobotDebug()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
