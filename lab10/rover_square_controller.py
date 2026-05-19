#!/usr/bin/env python3

import math
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import String


class RoverSquareController(Node):
    """Drive the rover around a square using odometry feedback."""

    DRIVE = 'drive'
    STOP_BEFORE_TURN = 'stop_before_turn'
    TURN = 'turn'
    STOP_AFTER_TURN = 'stop_after_turn'

    def __init__(self):
        super().__init__('rover_square_controller')

        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('odom_topic', '/odom')
        self.declare_parameter('command_topic', '/rover_square/command')
        self.declare_parameter('status_topic', '/rover_square/status')
        self.declare_parameter('event_topic', '/rover_square/event')
        self.declare_parameter('linear_speed', 0.16)
        self.declare_parameter('min_linear_speed', 0.05)
        self.declare_parameter('angular_speed', 0.50)
        self.declare_parameter('min_angular_speed', 0.08)
        self.declare_parameter('side_distance', 2.0)
        self.declare_parameter('turn_angle', math.pi / 2.0)
        self.declare_parameter('distance_tolerance', 0.025)
        self.declare_parameter('yaw_tolerance', 0.012)
        self.declare_parameter('heading_gain', 3.5)
        self.declare_parameter('cross_track_gain', 1.8)
        self.declare_parameter('turn_gain', 6.0)
        self.declare_parameter('max_heading_correction', 0.35)
        self.declare_parameter('slow_down_distance', 0.35)
        self.declare_parameter('stop_time', 0.30)
        self.declare_parameter('control_rate', 50.0)
        self.declare_parameter('autostart', False)

        self.cmd_vel_topic = self.get_parameter('cmd_vel_topic').value
        self.odom_topic = self.get_parameter('odom_topic').value
        self.command_topic = self.get_parameter('command_topic').value
        self.status_topic = self.get_parameter('status_topic').value
        self.event_topic = self.get_parameter('event_topic').value
        self.linear_speed = float(self.get_parameter('linear_speed').value)
        self.min_linear_speed = float(self.get_parameter('min_linear_speed').value)
        self.angular_speed = float(self.get_parameter('angular_speed').value)
        self.min_angular_speed = float(self.get_parameter('min_angular_speed').value)
        self.side_distance = float(self.get_parameter('side_distance').value)
        self.turn_angle = float(self.get_parameter('turn_angle').value)
        self.distance_tolerance = float(
            self.get_parameter('distance_tolerance').value
        )
        self.yaw_tolerance = float(self.get_parameter('yaw_tolerance').value)
        self.heading_gain = float(self.get_parameter('heading_gain').value)
        self.cross_track_gain = float(self.get_parameter('cross_track_gain').value)
        self.turn_gain = float(self.get_parameter('turn_gain').value)
        self.max_heading_correction = float(
            self.get_parameter('max_heading_correction').value
        )
        self.slow_down_distance = float(
            self.get_parameter('slow_down_distance').value
        )
        self.stop_time = float(self.get_parameter('stop_time').value)
        self.control_rate = float(self.get_parameter('control_rate').value)
        self.active = bool(self.get_parameter('autostart').value)

        self.cmd_pub = self.create_publisher(Twist, self.cmd_vel_topic, 10)
        self.status_pub = self.create_publisher(String, self.status_topic, 10)
        self.event_pub = self.create_publisher(String, self.event_topic, 10)
        self.create_subscription(String, self.command_topic, self.command_cb, 10)
        self.create_subscription(Odometry, self.odom_topic, self.odom_cb, 10)

        self.state = self.DRIVE
        self.state_elapsed = 0.0
        self.side_index = 0
        self.square_count = 0
        self.last_tick = time.monotonic()
        self.last_odom_wait_log = 0.0

        self.has_odom = False
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.square_start_yaw = None
        self.segment_start_x = None
        self.segment_start_y = None
        self.turn_target_yaw = None

        self.create_timer(1.0 / self.control_rate, self.control_loop)
        self.create_timer(0.2, self.publish_status)

        self.get_logger().info(
            'Rover square controller ready: '
            f'{self.side_distance:.2f} m odometry-tracked sides at '
            f'{self.linear_speed:.2f} m/s.'
        )

    def command_cb(self, msg):
        command = msg.data.strip().lower()
        if command in ('start', 'resume'):
            if not self.active:
                self.get_logger().info('Rover square motion resumed.')
                self.publish_event('resumed')
            self.active = True
            self.ensure_motion_reference()
            return

        if command == 'pause':
            if self.active:
                self.get_logger().info('Rover square motion paused.')
                self.publish_event('paused')
            self.active = False
            self.publish_stop()
            return

        if command == 'reset_cycle':
            self.side_index = 0
            self.square_count = 0
            self.set_state(self.DRIVE)
            self.reset_motion_reference()
            self.active = True
            self.get_logger().info('Rover square cycle reset to side 1.')
            self.publish_event('reset_cycle')
            return

        if command == 'stop':
            self.active = False
            self.side_index = 0
            self.square_count = 0
            self.set_state(self.DRIVE)
            self.clear_motion_reference()
            self.publish_stop()
            self.get_logger().info('Rover stopped and square progress reset.')
            self.publish_event('stopped')
            return

        self.get_logger().warn(f'Ignoring unknown rover command: {command}')

    def odom_cb(self, msg):
        position = msg.pose.pose.position
        orientation = msg.pose.pose.orientation
        self.x = float(position.x)
        self.y = float(position.y)
        self.yaw = self.yaw_from_quaternion(orientation)

        first_odom = not self.has_odom
        self.has_odom = True
        if first_odom:
            self.reset_motion_reference()
            self.get_logger().info('Odometry received; square reference locked.')

    def control_loop(self):
        now = time.monotonic()
        dt = min(now - self.last_tick, 0.2)
        self.last_tick = now

        if not self.active:
            self.publish_stop()
            return

        if not self.has_odom:
            self.publish_stop()
            if now - self.last_odom_wait_log > 2.0:
                self.get_logger().warn('Waiting for /odom before moving rover.')
                self.last_odom_wait_log = now
            return

        self.ensure_motion_reference()
        self.state_elapsed += dt

        if self.state == self.DRIVE:
            along_distance = self.segment_along_distance()
            remaining = self.side_distance - along_distance
            if remaining <= self.distance_tolerance:
                self.publish_stop()
                self.set_state(self.STOP_BEFORE_TURN)
                return

            command = Twist()
            command.linear.x = self.drive_speed_for(remaining)
            target_heading = self.target_heading()
            heading_error = self.normalize_angle(target_heading - self.yaw)
            cross_track_error = self.segment_cross_track_error()
            command.angular.z = self.clamp(
                self.heading_gain * heading_error
                - self.cross_track_gain * cross_track_error,
                -self.max_heading_correction,
                self.max_heading_correction,
            )
            self.cmd_pub.publish(command)
            return

        if self.state == self.STOP_BEFORE_TURN:
            self.publish_stop()
            if self.state_elapsed >= self.stop_time:
                self.turn_target_yaw = self.normalize_angle(
                    self.target_heading() + self.turn_angle
                )
                self.set_state(self.TURN)
            return

        if self.state == self.TURN:
            yaw_error = self.normalize_angle(self.turn_target_yaw - self.yaw)
            if abs(yaw_error) <= self.yaw_tolerance:
                self.publish_stop()
                self.set_state(self.STOP_AFTER_TURN)
                return

            command = Twist()
            turn_speed = self.clamp(
                self.turn_gain * yaw_error,
                -self.angular_speed,
                self.angular_speed,
            )
            if abs(turn_speed) < self.min_angular_speed:
                turn_speed = math.copysign(self.min_angular_speed, yaw_error)
            command.angular.z = turn_speed
            self.cmd_pub.publish(command)
            return

        if self.state == self.STOP_AFTER_TURN:
            self.publish_stop()
            if self.state_elapsed >= self.stop_time:
                self.finish_side()
                self.segment_start_x = self.x
                self.segment_start_y = self.y
                self.turn_target_yaw = None
                self.set_state(self.DRIVE)

    def finish_side(self):
        completed_side = self.side_index + 1
        self.publish_event(f'side_complete:{completed_side}')
        self.side_index = (self.side_index + 1) % 4

        if self.side_index == 0:
            self.square_count += 1
            self.get_logger().info(
                f'Square {self.square_count} complete; rover is back at start.'
            )
            self.publish_event('square_complete')
        else:
            self.get_logger().info(f'Starting square side {self.side_index + 1}/4.')
            self.publish_event(f'side_started:{self.side_index + 1}')

    def ensure_motion_reference(self):
        if not self.has_odom:
            return
        if self.square_start_yaw is None:
            self.square_start_yaw = self.yaw
        if self.segment_start_x is None or self.segment_start_y is None:
            self.segment_start_x = self.x
            self.segment_start_y = self.y

    def reset_motion_reference(self):
        if not self.has_odom:
            self.clear_motion_reference()
            return
        self.square_start_yaw = self.yaw
        self.segment_start_x = self.x
        self.segment_start_y = self.y
        self.turn_target_yaw = None

    def clear_motion_reference(self):
        self.square_start_yaw = None
        self.segment_start_x = None
        self.segment_start_y = None
        self.turn_target_yaw = None

    def segment_distance(self):
        if self.segment_start_x is None or self.segment_start_y is None:
            return 0.0
        return math.hypot(self.x - self.segment_start_x, self.y - self.segment_start_y)

    def segment_along_distance(self):
        if self.segment_start_x is None or self.segment_start_y is None:
            return 0.0
        dx = self.x - self.segment_start_x
        dy = self.y - self.segment_start_y
        heading = self.target_heading()
        return max(0.0, dx * math.cos(heading) + dy * math.sin(heading))

    def segment_cross_track_error(self):
        if self.segment_start_x is None or self.segment_start_y is None:
            return 0.0
        dx = self.x - self.segment_start_x
        dy = self.y - self.segment_start_y
        heading = self.target_heading()
        return dx * -math.sin(heading) + dy * math.cos(heading)

    def target_heading(self):
        return self.normalize_angle(
            self.square_start_yaw + self.side_index * self.turn_angle
        )

    def drive_speed_for(self, remaining):
        if remaining >= self.slow_down_distance:
            return self.linear_speed
        scaled_speed = self.linear_speed * max(remaining, 0.0) / self.slow_down_distance
        return self.clamp(scaled_speed, self.min_linear_speed, self.linear_speed)

    def set_state(self, state):
        self.state = state
        self.state_elapsed = 0.0

    def publish_stop(self):
        self.cmd_pub.publish(Twist())

    def publish_status(self):
        travelled = self.segment_along_distance()
        cross_track = self.segment_cross_track_error()
        remaining = max(self.side_distance - travelled, 0.0)
        status = String()
        status.data = (
            f'active={str(self.active).lower()} '
            f'state={self.state} '
            f'side={self.side_index + 1} '
            f'square_count={self.square_count} '
            f'odom={str(self.has_odom).lower()} '
            f'x={self.x:.3f} y={self.y:.3f} yaw={self.yaw:.3f} '
            f'travelled={travelled:.3f} cross_track={cross_track:.3f} '
            f'remaining={remaining:.3f}'
        )
        self.status_pub.publish(status)

    def publish_event(self, event):
        msg = String()
        msg.data = event
        self.event_pub.publish(msg)

    @staticmethod
    def yaw_from_quaternion(q):
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        return math.atan2(siny_cosp, cosy_cosp)

    @staticmethod
    def normalize_angle(angle):
        return math.atan2(math.sin(angle), math.cos(angle))

    @staticmethod
    def clamp(value, lower, upper):
        return max(lower, min(upper, value))


def main(args=None):
    rclpy.init(args=args)
    node = RoverSquareController()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            try:
                node.publish_stop()
            except Exception:  # noqa: BLE001
                pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
