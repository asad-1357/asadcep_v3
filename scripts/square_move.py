import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
import time
import math

class SquareMover(Node):
    def __init__(self):
        super().__init__('square_mover')

        self.publisher_ = self.create_publisher(Twist, '/cmd_vel', 10)
        self.timer = self.create_timer(0.05, self.run_square)

        # Movement settings
        self.linear_speed = 0.2
        self.angular_speed = 0.3  # slower = more accurate

        # Compute exact 90 degree turn time.
        self.turn_duration = (math.pi / 2.0) / self.angular_speed

        # Side length timing (adjust if needed)
        self.drive_duration = 4.0

        # State machine
        self.state = "DRIVE"
        self.start_time = time.time()
        self.side_count = 0

    def run_square(self):
        msg = Twist()
        current_time = time.time()
        elapsed = current_time - self.start_time

        if self.state == "DRIVE":
            if elapsed < self.drive_duration:
                msg.linear.x = self.linear_speed
            else:
                # Stop before turning
                self.publisher_.publish(Twist())
                self.state = "STOP1"
                self.start_time = current_time
                self.get_logger().info(f"Side {self.side_count+1} complete")

        elif self.state == "STOP1":
            if elapsed < 0.3:
                pass
            else:
                self.state = "TURN"
                self.start_time = current_time

        elif self.state == "TURN":
            if elapsed < self.turn_duration:
                msg.angular.z = self.angular_speed
            else:
                # Stop after turning
                self.publisher_.publish(Twist())
                self.state = "STOP2"
                self.start_time = current_time

        elif self.state == "STOP2":
            if elapsed < 0.3:
                pass
            else:
                self.side_count += 1
                if self.side_count >= 4:
                    self.get_logger().info("Square complete!")
                    self.publisher_.publish(Twist())
                    return
                self.state = "DRIVE"
                self.start_time = current_time

        self.publisher_.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = SquareMover()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("Stopping robot...")
        node.publisher_.publish(Twist())
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
