import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist

class ObstacleStop(Node):
    def __init__(self):
        super().__init__('obstacle_stop')
        self.subscription = self.create_subscription(LaserScan, '/ultrasonic_scan', self.listener_callback, 10)
        self.publisher = self.create_publisher(Twist, '/cmd_vel', 10)

    def listener_callback(self, msg):
        # Check the minimum value in the ranges array
        min_distance = min(msg.ranges)
        
        if min_distance < 0.3:
            self.get_logger().warn(f'OBSTACLE DETECTED! Distance: {min_distance:.2f}m. Stopping!')
            stop_msg = Twist()
            stop_msg.linear.x = 0.0
            stop_msg.angular.z = 0.0
            self.publisher.publish(stop_msg)

def main(args=None):
    rclpy.init(args=args)
    node = ObstacleStop()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
