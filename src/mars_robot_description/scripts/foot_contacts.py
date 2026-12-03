#!/usr/bin/env python3

from functools import partial

import signal

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.qos import qos_profile_sensor_data
from ros_gz_interfaces.msg import Contacts

from quadx_msgs.msg import RobotFootContact


class FootContacts(Node):
    def __init__(self):
        super().__init__('gazebo_foot_contacts')
        self.last_contact = [None] * 4
        self.publisher = self.create_publisher(RobotFootContact, 'foot_contact', 10)
        for index, leg in enumerate(('rf', 'lf', 'rh', 'lh')):
            self.create_subscription(
                Contacts, f'gazebo/foot_contacts/{leg}',
                partial(self.on_contacts, index), qos_profile_sensor_data,
            )
        self.create_timer(0.02, self.publish_contacts)

    def on_contacts(self, index, message):
        self.last_contact[index] = self.get_clock().now() if message.contacts else None

    def publish_contacts(self):
        now = self.get_clock().now()
        # Harmonic can leave the topic silent when a foot separates.
        contacts = [
            stamp is not None and 0 <= (now - stamp).nanoseconds < 50_000_000
            for stamp in self.last_contact
        ]
        self.publisher.publish(RobotFootContact(contacts=contacts))


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = FootContacts()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    stopping = False

    def stop(_signum, _frame):
        nonlocal stopping
        stopping = True

    # Finish the in-flight sensor callback before destroying its ROS entities.
    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    try:
        while not stopping and rclpy.ok():
            executor.spin_once(timeout_sec=0.1)
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
