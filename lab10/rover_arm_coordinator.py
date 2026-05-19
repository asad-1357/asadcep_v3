#!/usr/bin/env python3

import math
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, Float32, String


class RoverArmCoordinator(Node):
    """Coordinate square navigation, arm touch, and safety gating."""

    STARTING = 'starting'
    RUNNING = 'running'
    TOUCHING = 'touching'
    ARM_RECOVERY = 'arm_recovery'
    WAIT_FOR_SQUARE = 'wait_for_square'
    SAFETY_HOLD = 'safety_hold'

    def __init__(self):
        super().__init__('rover_arm_coordinator')

        self.declare_parameter('rover_command_topic', '/rover_square/command')
        self.declare_parameter('rover_event_topic', '/rover_square/event')
        self.declare_parameter('arm_command_topic', '/rover_arm/arm_command')
        self.declare_parameter('arm_status_topic', '/rover_arm/arm_status')
        self.declare_parameter('detected_topic', '/rover_arm/target_detected')
        self.declare_parameter('range_topic', '/rover_arm/min_range')
        self.declare_parameter('safety_topic', '/rover_arm/safety_stop')
        self.declare_parameter('post_touch_pause', 0.5)
        self.declare_parameter('arm_timeout', 10.0)
        self.declare_parameter('square_return_timeout', 75.0)
        self.declare_parameter('command_repeat_period', 0.5)
        self.declare_parameter('control_rate', 50.0)

        self.rover_command_topic = self.get_parameter('rover_command_topic').value
        self.rover_event_topic = self.get_parameter('rover_event_topic').value
        self.arm_command_topic = self.get_parameter('arm_command_topic').value
        self.arm_status_topic = self.get_parameter('arm_status_topic').value
        self.detected_topic = self.get_parameter('detected_topic').value
        self.range_topic = self.get_parameter('range_topic').value
        self.safety_topic = self.get_parameter('safety_topic').value
        self.post_touch_pause = float(self.get_parameter('post_touch_pause').value)
        self.arm_timeout = float(self.get_parameter('arm_timeout').value)
        self.square_return_timeout = float(
            self.get_parameter('square_return_timeout').value
        )
        self.command_repeat_period = float(
            self.get_parameter('command_repeat_period').value
        )
        self.control_rate = float(self.get_parameter('control_rate').value)

        self.rover_command_pub = self.create_publisher(
            String,
            self.rover_command_topic,
            10,
        )
        self.arm_command_pub = self.create_publisher(
            String,
            self.arm_command_topic,
            10,
        )

        self.create_subscription(String, self.rover_event_topic, self.rover_event_cb, 10)
        self.create_subscription(String, self.arm_status_topic, self.arm_status_cb, 10)
        self.create_subscription(Bool, self.detected_topic, self.detected_cb, 10)
        self.create_subscription(Float32, self.range_topic, self.range_cb, 10)
        self.create_subscription(Bool, self.safety_topic, self.safety_cb, 10)

        self.state = self.STARTING
        self.previous_motion_state = self.RUNNING
        self.state_started_at = time.monotonic()
        self.touch_started_at = 0.0
        self.square_wait_started_at = 0.0
        self.last_repeated_command_at = {}

        self.target_detected = False
        self.safety_stop = True
        self.latest_range = math.inf
        self.arm_status = 'unknown'
        self.saw_arm_busy = False
        self.interaction_done_this_square = False

        self.create_timer(1.0 / self.control_rate, self.control_loop)
        self.get_logger().info('Rover/arm coordinator ready.')

    def rover_event_cb(self, msg):
        event = msg.data.strip()
        if event == 'square_complete':
            self.get_logger().info(
                'Square return confirmed; arm interaction is re-armed.'
            )
            self.interaction_done_this_square = False
            if self.state == self.WAIT_FOR_SQUARE:
                self.set_state(self.RUNNING)

    def arm_status_cb(self, msg):
        self.arm_status = msg.data.strip().lower()
        if self.state == self.TOUCHING and self.arm_status == 'busy':
            self.saw_arm_busy = True

    def detected_cb(self, msg):
        self.target_detected = bool(msg.data)

    def range_cb(self, msg):
        self.latest_range = float(msg.data)

    def safety_cb(self, msg):
        self.safety_stop = bool(msg.data)

    def control_loop(self):
        now = time.monotonic()

        if self.state == self.STARTING:
            if self.safety_stop:
                self.repeat_rover_command('pause', now)
                return

            self.send_rover_command('start')
            self.set_state(self.RUNNING)
            self.get_logger().info('Sensor stream is healthy; rover square started.')
            return

        if self.safety_stop and self.state not in (self.TOUCHING, self.ARM_RECOVERY):
            if self.state != self.SAFETY_HOLD:
                self.previous_motion_state = self.state
                self.get_logger().warn(
                    f'Safety hold at range={self.latest_range:.2f} m.'
                )
                self.set_state(self.SAFETY_HOLD)
            self.repeat_rover_command('pause', now)
            return

        if self.state == self.SAFETY_HOLD:
            self.send_rover_command('resume')
            self.set_state(self.previous_motion_state)
            self.get_logger().info('Safety hold cleared; rover resumed.')
            return

        if self.state == self.RUNNING:
            if self.target_detected and not self.interaction_done_this_square:
                self.start_touch_sequence(now)
            return

        if self.state == self.TOUCHING:
            self.repeat_rover_command('pause', now)
            if self.touch_sequence_complete(now):
                self.finish_touch_sequence(now)
                return

            if now - self.touch_started_at > self.arm_timeout:
                self.get_logger().error(
                    'Arm touch timed out; commanding arm home and holding rover.'
                )
                self.send_arm_command('home')
                self.set_state(self.ARM_RECOVERY)
            return

        if self.state == self.ARM_RECOVERY:
            self.repeat_rover_command('pause', now)
            if self.arm_status == 'home':
                self.finish_touch_sequence(now)
            return

        if self.state == self.WAIT_FOR_SQUARE:
            if now - self.square_wait_started_at > self.square_return_timeout:
                self.get_logger().warn(
                    'Square return event timed out; re-arming for the next '
                    'valid detection.'
                )
                self.interaction_done_this_square = False
                self.square_wait_started_at = now

    def start_touch_sequence(self, now):
        self.send_rover_command('pause')
        self.send_arm_command('touch')
        self.interaction_done_this_square = True
        self.saw_arm_busy = False
        self.touch_started_at = now
        self.set_state(self.TOUCHING)
        self.get_logger().info(
            f'Rover detected in front of arm at {self.latest_range:.2f} m; '
            'starting touch sequence.'
        )

    def touch_sequence_complete(self, now):
        if now - self.touch_started_at < self.post_touch_pause:
            return False
        return self.saw_arm_busy and self.arm_status == 'home'

    def finish_touch_sequence(self, now):
        self.send_rover_command('resume')
        self.square_wait_started_at = now
        self.set_state(self.WAIT_FOR_SQUARE)
        self.get_logger().info(
            'Arm is home; rover resumed and will re-arm after returning '
            'to the square start.'
        )

    def repeat_rover_command(self, command, now):
        last_sent_at = self.last_repeated_command_at.get(command, 0.0)
        if now - last_sent_at < self.command_repeat_period:
            return
        self.send_rover_command(command)
        self.last_repeated_command_at[command] = now

    def send_rover_command(self, command):
        msg = String(data='resume')
        msg.data = command
        self.rover_command_pub.publish(msg)

    def send_arm_command(self, command):
        msg = String()
        msg.data = command
        self.arm_command_pub.publish(msg)

    def set_state(self, state):
        self.state = state
        self.state_started_at = time.monotonic()


def main(args=None):
    rclpy.init(args=args)
    node = RoverArmCoordinator()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            try:
                node.send_rover_command('pause')
                node.send_arm_command('home')
            except Exception:  # noqa: BLE001
                pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
