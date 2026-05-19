#!/usr/bin/env python3

import sys
import time

import rclpy
from builtin_interfaces.msg import Duration
from controller_manager_msgs.srv import (
    ConfigureController,
    ListControllers,
    LoadController,
    SwitchController,
)
from rclpy.node import Node


class ControllerLoader(Node):
    """Idempotently ensure required controllers are active."""

    def __init__(self):
        super().__init__('controller_loader')

        self.declare_parameter('controller_manager', '/arm/controller_manager')
        self.declare_parameter(
            'controllers',
            ['joint_state_broadcaster', 'arm_controller'],
        )
        self.declare_parameter('service_timeout', 20.0)
        self.declare_parameter('switch_timeout', 5.0)

        manager = self.get_parameter('controller_manager').value.rstrip('/')
        self.controllers = list(self.get_parameter('controllers').value)
        self.service_timeout = float(self.get_parameter('service_timeout').value)
        self.switch_timeout = float(self.get_parameter('switch_timeout').value)

        self.list_client = self.create_client(
            ListControllers,
            f'{manager}/list_controllers',
        )
        self.load_client = self.create_client(
            LoadController,
            f'{manager}/load_controller',
        )
        self.configure_client = self.create_client(
            ConfigureController,
            f'{manager}/configure_controller',
        )
        self.switch_client = self.create_client(
            SwitchController,
            f'{manager}/switch_controller',
        )

    def run(self):
        self.wait_for_services()

        for controller_name in self.controllers:
            state_map = self.list_controller_states()
            current_state = state_map.get(controller_name)

            if current_state is None:
                self.get_logger().info(f'Loading controller {controller_name}.')
                self.load_controller(controller_name)
                state_map = self.list_controller_states()
                current_state = state_map.get(controller_name)

            if current_state == 'active':
                self.get_logger().info(
                    f'Controller {controller_name} is already active.'
                )
                continue

            if current_state == 'unconfigured':
                self.get_logger().info(
                    f'Configuring controller {controller_name}.'
                )
                self.configure_controller(controller_name)
                state_map = self.list_controller_states()
                current_state = state_map.get(controller_name)

            if current_state != 'active':
                self.get_logger().info(
                    f'Activating controller {controller_name} from state '
                    f'{current_state}.'
                )
                self.activate_controller(controller_name)
                state_map = self.list_controller_states()
                current_state = state_map.get(controller_name)

            if current_state != 'active':
                raise RuntimeError(
                    f'Controller {controller_name} did not reach active state '
                    f'(current state: {current_state}).'
                )

        self.get_logger().info('Required arm controllers are active.')

    def wait_for_services(self):
        deadline = time.monotonic() + self.service_timeout
        clients = [
            self.list_client,
            self.load_client,
            self.configure_client,
            self.switch_client,
        ]

        for client in clients:
            while not client.wait_for_service(timeout_sec=0.5):
                if time.monotonic() >= deadline:
                    raise RuntimeError(
                        f'Timed out waiting for service {client.srv_name}.'
                    )
                self.get_logger().info(
                    f'Waiting for {client.srv_name} to become available...'
                )

    def list_controller_states(self):
        response = self.call(self.list_client, ListControllers.Request())
        return {
            controller.name: controller.state
            for controller in response.controller
        }

    def load_controller(self, controller_name):
        request = LoadController.Request()
        request.name = controller_name
        response = self.call(self.load_client, request)
        if not response.ok:
            raise RuntimeError(f'Failed to load controller {controller_name}.')

    def configure_controller(self, controller_name):
        request = ConfigureController.Request()
        request.name = controller_name
        response = self.call(self.configure_client, request)
        if not response.ok:
            raise RuntimeError(
                f'Failed to configure controller {controller_name}.'
            )

    def activate_controller(self, controller_name):
        request = SwitchController.Request()
        request.activate_controllers = [controller_name]
        request.deactivate_controllers = []
        request.strictness = SwitchController.Request.BEST_EFFORT
        request.activate_asap = True
        request.timeout = Duration(sec=int(self.switch_timeout), nanosec=0)

        response = self.call(self.switch_client, request)
        if not response.ok:
            raise RuntimeError(
                f'Failed to activate controller {controller_name}: '
                f'{response.message}'
            )

    def call(self, client, request):
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=self.service_timeout)
        if not future.done():
            raise RuntimeError(f'Service call timed out: {client.srv_name}')
        exception = future.exception()
        if exception is not None:
            raise RuntimeError(
                f'Service call failed for {client.srv_name}: {exception}'
            ) from exception
        return future.result()


def main(args=None):
    rclpy.init(args=args)
    node = ControllerLoader()
    exit_code = 0

    try:
        node.run()
    except Exception as exc:  # noqa: BLE001
        exit_code = 1
        node.get_logger().error(str(exc))
    finally:
        node.destroy_node()
        rclpy.shutdown()

    sys.exit(exit_code)


if __name__ == '__main__':
    main()
