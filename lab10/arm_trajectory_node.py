#!/usr/bin/env python3

import time

import rclpy
from builtin_interfaces.msg import Duration
from rclpy.node import Node
from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint


class ArmTrajectoryNode(Node):
    """Publish smooth quintic joint trajectories for the 3-DOF arm."""

    def __init__(self):
        super().__init__('arm_trajectory_node')

        self.declare_parameter('command_topic', '/rover_arm/arm_command')
        self.declare_parameter('status_topic', '/rover_arm/arm_status')
        self.declare_parameter(
            'trajectory_topic',
            '/arm/arm_controller/joint_trajectory',
        )
        self.declare_parameter(
            'joint_names',
            ['shoulder_yaw_joint', 'elbow_pitch_joint', 'wrist_pitch_joint'],
        )
        self.declare_parameter('home_positions', [0.0, 0.0, 0.0])
        self.declare_parameter('approach_positions', [-1.14, -1.25, 0.75])
        self.declare_parameter('touch_positions', [-1.14, -1.95, 0.75])
        self.declare_parameter('approach_duration', 2.0)
        self.declare_parameter('touch_duration', 2.0)
        self.declare_parameter('hold_duration', 0.8)
        self.declare_parameter('return_duration', 1.5)
        self.declare_parameter('home_duration', 1.0)
        self.declare_parameter('sample_rate', 50.0)

        self.command_topic = self.get_parameter('command_topic').value
        self.status_topic = self.get_parameter('status_topic').value
        self.trajectory_topic = self.get_parameter('trajectory_topic').value
        self.joint_names = list(self.get_parameter('joint_names').value)
        self.home_positions = self.positions_param('home_positions')
        self.approach_positions = self.positions_param('approach_positions')
        self.touch_positions = self.positions_param('touch_positions')
        self.approach_duration = float(
            self.get_parameter('approach_duration').value
        )
        self.touch_duration = float(self.get_parameter('touch_duration').value)
        self.hold_duration = float(self.get_parameter('hold_duration').value)
        self.return_duration = float(self.get_parameter('return_duration').value)
        self.home_duration = float(self.get_parameter('home_duration').value)
        self.sample_rate = float(self.get_parameter('sample_rate').value)

        self.trajectory_pub = self.create_publisher(
            JointTrajectory,
            self.trajectory_topic,
            10,
        )
        self.status_pub = self.create_publisher(String, self.status_topic, 10)
        self.create_subscription(String, self.command_topic, self.command_cb, 10)

        self.status = 'home'
        self.busy_until = 0.0
        self.current_positions = list(self.home_positions)
        self.initial_home_publishes = 0

        self.create_timer(0.1, self.status_timer)
        self.create_timer(1.0, self.publish_initial_home)

        self.get_logger().info('Arm trajectory node ready.')

    def positions_param(self, name):
        values = [float(value) for value in self.get_parameter(name).value]
        if len(values) != len(self.joint_names):
            raise ValueError(f'{name} must have {len(self.joint_names)} values')
        return values

    def command_cb(self, msg):
        command = msg.data.strip().lower()
        if command in ('touch', 'touch_top'):
            if self.status == 'busy':
                self.get_logger().warn('Touch command ignored because arm is busy.')
                return
            self.publish_touch_sequence()
            return

        if command == 'home':
            self.publish_home_trajectory()
            return

        self.get_logger().warn(f'Ignoring unknown arm command: {command}')

    def publish_touch_sequence(self):
        trajectory = JointTrajectory()
        trajectory.header.stamp = self.get_clock().now().to_msg()
        trajectory.joint_names = self.joint_names

        elapsed = 0.0
        elapsed = self.append_quintic_segment(
            trajectory,
            self.current_positions,
            self.approach_positions,
            self.approach_duration,
            elapsed,
        )
        elapsed = self.append_quintic_segment(
            trajectory,
            self.approach_positions,
            self.touch_positions,
            self.touch_duration,
            elapsed,
        )
        elapsed = self.append_hold_point(
            trajectory,
            self.touch_positions,
            self.hold_duration,
            elapsed,
        )
        elapsed = self.append_quintic_segment(
            trajectory,
            self.touch_positions,
            self.home_positions,
            self.return_duration,
            elapsed,
        )

        self.trajectory_pub.publish(trajectory)
        self.current_positions = list(self.home_positions)
        self.status = 'busy'
        self.busy_until = time.monotonic() + elapsed + 0.2
        self.get_logger().info(
            f'Published smooth touch trajectory lasting {elapsed:.2f} s.'
        )

    def publish_home_trajectory(self):
        trajectory = JointTrajectory()
        trajectory.header.stamp = self.get_clock().now().to_msg()
        trajectory.joint_names = self.joint_names
        duration = self.append_quintic_segment(
            trajectory,
            self.current_positions,
            self.home_positions,
            self.home_duration,
            0.0,
        )
        self.trajectory_pub.publish(trajectory)
        self.current_positions = list(self.home_positions)
        self.status = 'busy'
        self.busy_until = time.monotonic() + duration + 0.2
        self.get_logger().info('Published arm home trajectory.')

    def append_quintic_segment(self, trajectory, start, goal, duration, offset):
        if duration <= 0.0:
            return offset

        steps = max(2, int(duration * self.sample_rate))
        delta = [goal[i] - start[i] for i in range(len(self.joint_names))]

        for step in range(1, steps + 1):
            t = duration * step / steps
            u = t / duration
            blend = 10.0 * u**3 - 15.0 * u**4 + 6.0 * u**5
            blend_dot = (30.0 * u**2 - 60.0 * u**3 + 30.0 * u**4) / duration
            blend_ddot = (
                60.0 * u - 180.0 * u**2 + 120.0 * u**3
            ) / (duration * duration)

            point = JointTrajectoryPoint()
            point.positions = [
                start[i] + delta[i] * blend
                for i in range(len(self.joint_names))
            ]
            point.velocities = [
                delta[i] * blend_dot
                for i in range(len(self.joint_names))
            ]
            point.accelerations = [
                delta[i] * blend_ddot
                for i in range(len(self.joint_names))
            ]
            point.time_from_start = self.seconds_to_duration(offset + t)
            trajectory.points.append(point)

        return offset + duration

    def append_hold_point(self, trajectory, positions, duration, offset):
        if duration <= 0.0:
            return offset

        point = JointTrajectoryPoint()
        point.positions = [float(value) for value in positions]
        point.velocities = [0.0 for _ in self.joint_names]
        point.accelerations = [0.0 for _ in self.joint_names]
        point.time_from_start = self.seconds_to_duration(offset + duration)
        trajectory.points.append(point)
        return offset + duration

    def publish_initial_home(self):
        if self.initial_home_publishes >= 3 or self.status != 'home':
            return

        trajectory = JointTrajectory()
        trajectory.header.stamp = self.get_clock().now().to_msg()
        trajectory.joint_names = self.joint_names
        point = JointTrajectoryPoint()
        point.positions = list(self.home_positions)
        point.velocities = [0.0 for _ in self.joint_names]
        point.time_from_start = self.seconds_to_duration(1.0)
        trajectory.points.append(point)
        self.trajectory_pub.publish(trajectory)
        self.initial_home_publishes += 1

    def status_timer(self):
        if self.status == 'busy' and time.monotonic() >= self.busy_until:
            self.status = 'home'
            self.get_logger().info('Arm trajectory complete; arm is home.')

        msg = String()
        msg.data = self.status
        self.status_pub.publish(msg)

    @staticmethod
    def seconds_to_duration(seconds):
        whole_seconds = int(seconds)
        nanoseconds = int((seconds - whole_seconds) * 1_000_000_000)
        return Duration(sec=whole_seconds, nanosec=nanoseconds)


def main(args=None):
    rclpy.init(args=args)
    node = ArmTrajectoryNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
