#!/usr/bin/env python3

import math

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray


class ArmCommandGuard(Node):
    def __init__(self):
        super().__init__('arm_command_guard')
        lower = self.declare_parameter('lower_limits', [0.0]).value
        upper = self.declare_parameter('upper_limits', [0.0]).value
        self.limits = list(zip(lower, upper))
        self.command_indices = self.declare_parameter(
            'command_indices', list(range(len(self.limits)))
        ).value
        if not self.command_indices or any(not 0 <= i < len(self.limits) for i in self.command_indices):
            raise ValueError('command_indices must map controller entries to valid public inputs')
        self.publisher = self.create_publisher(Float64MultiArray, 'arm_controller/limited_commands', 10)
        self.create_subscription(Float64MultiArray, 'arm_controller/commands', self.on_command, 10)

    def on_command(self, message):
        if len(message.data) != len(self.limits) or not all(map(math.isfinite, message.data)):
            self.get_logger().warning(
                f'Ignoring arm command: expected {len(self.limits)} finite positions',
                throttle_duration_sec=2.0,
            )
            return
        positions = [min(max(value, lower), upper)
                     for value, (lower, upper) in zip(message.data, self.limits)]
        # The entire grip reaches the controller atomically, even if one finger stalls on contact.
        self.publisher.publish(Float64MultiArray(
            data=[positions[index] for index in self.command_indices]
        ))


def main():
    rclpy.init()
    node = ArmCommandGuard()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
