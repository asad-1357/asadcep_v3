#!/usr/bin/env python3

import math
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, Float32


class RangeSensorMonitor(Node):
    """Filter the arm-mounted range sensor into detection and safety topics."""

    def __init__(self):
        super().__init__('range_sensor_monitor')

        self.declare_parameter('scan_topic', '/arm/approach_scan')
        self.declare_parameter('detected_topic', '/rover_arm/target_detected')
        self.declare_parameter('range_topic', '/rover_arm/min_range')
        self.declare_parameter('safety_topic', '/rover_arm/safety_stop')
        self.declare_parameter('detection_distance', 0.24)
        self.declare_parameter('clear_distance', 0.34)
        self.declare_parameter('too_close_distance', 0.07)
        self.declare_parameter('stale_timeout', 0.75)
        self.declare_parameter('publish_rate', 50.0)

        self.scan_topic = self.get_parameter('scan_topic').value
        self.detected_topic = self.get_parameter('detected_topic').value
        self.range_topic = self.get_parameter('range_topic').value
        self.safety_topic = self.get_parameter('safety_topic').value
        self.detection_distance = float(
            self.get_parameter('detection_distance').value
        )
        self.clear_distance = float(self.get_parameter('clear_distance').value)
        self.too_close_distance = float(
            self.get_parameter('too_close_distance').value
        )
        self.stale_timeout = float(self.get_parameter('stale_timeout').value)
        self.publish_rate = float(self.get_parameter('publish_rate').value)

        self.detected_pub = self.create_publisher(Bool, self.detected_topic, 10)
        self.range_pub = self.create_publisher(Float32, self.range_topic, 10)
        self.safety_pub = self.create_publisher(Bool, self.safety_topic, 10)
        self.create_subscription(LaserScan, self.scan_topic, self.scan_cb, 10)

        self.min_range = math.inf
        self.detected = False
        self.safety_stop = True
        self.last_scan_time = 0.0
        self.had_scan = False

        self.create_timer(1.0 / self.publish_rate, self.publish_state)
        self.get_logger().info(
            'Range sensor monitor ready: '
            f'detect <= {self.detection_distance:.2f} m, '
            f'clear >= {self.clear_distance:.2f} m.'
        )

    def scan_cb(self, msg):
        valid_ranges = [
            value
            for value in msg.ranges
            if math.isfinite(value)
            and msg.range_min <= value <= msg.range_max
        ]
        self.last_scan_time = time.monotonic()
        self.had_scan = True

        if not valid_ranges:
            self.min_range = math.inf
            self.update_detection()
            return

        self.min_range = min(valid_ranges)
        self.update_detection()

    def update_detection(self):
        previous_detected = self.detected
        previous_safety = self.safety_stop

        if self.detected:
            self.detected = self.min_range <= self.clear_distance
        else:
            self.detected = self.min_range <= self.detection_distance

        self.safety_stop = self.min_range <= self.too_close_distance

        if self.detected != previous_detected:
            state = 'detected' if self.detected else 'cleared'
            self.get_logger().info(
                f'Rover target {state}; range={self.min_range:.2f} m.'
            )

        if self.safety_stop and not previous_safety:
            self.get_logger().warn(
                f'Safety stop asserted; range={self.min_range:.2f} m.'
            )

    def publish_state(self):
        if self.sensor_is_stale():
            self.detected = False
            self.safety_stop = True

        detected_msg = Bool()
        detected_msg.data = bool(self.detected)
        self.detected_pub.publish(detected_msg)

        range_msg = Float32()
        range_msg.data = float(self.min_range)
        self.range_pub.publish(range_msg)

        safety_msg = Bool()
        safety_msg.data = bool(self.safety_stop)
        self.safety_pub.publish(safety_msg)

    def sensor_is_stale(self):
        if not self.had_scan:
            return True
        return (time.monotonic() - self.last_scan_time) > self.stale_timeout


def main(args=None):
    rclpy.init(args=args)
    node = RangeSensorMonitor()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
