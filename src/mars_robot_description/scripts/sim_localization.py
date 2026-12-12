#!/usr/bin/env python3
"""Publish demo-only map-to-odom localization from the Gazebo robot pose."""

import math
import subprocess

import rclpy
from rclpy.duration import Duration
from nav_msgs.msg import Odometry
from rclpy.node import Node
from tf2_ros import TransformBroadcaster
from geometry_msgs.msg import TransformStamped

from sample_grasp import entity_pose, snapshot


class SimLocalization(Node):
    def __init__(self):
        super().__init__('sim_localization')
        self.odom = None
        self.broadcast = TransformBroadcaster(self)
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.create_timer(.4, self.publish_transform)

    def on_odom(self, message):
        self.odom = message

    def publish_transform(self):
        if self.odom is None:
            return
        try:
            position, rotation = entity_pose(snapshot(), 'mars_escape')
        except (RuntimeError, OSError, subprocess.CalledProcessError) as error:
            self.get_logger().warn(f'Gazebo pose unavailable: {error}')
            return
        true_yaw = math.atan2(rotation[1, 0], rotation[0, 0])
        odom = self.odom.pose.pose
        odom_yaw = 2 * math.atan2(odom.orientation.z, odom.orientation.w)
        correction = true_yaw - odom_yaw
        cosine, sine = math.cos(correction), math.sin(correction)
        transform = TransformStamped()
        # A Gazebo CLI snapshot takes time; publish slightly into the future so
        # Nav2's faster control loop can transform its freshly stamped odometry.
        transform.header.stamp = (self.get_clock().now() + Duration(seconds=.6)).to_msg()
        transform.header.frame_id = 'map'
        transform.child_frame_id = 'odom'
        transform.transform.translation.x = float(position[0] - cosine * odom.position.x + sine * odom.position.y)
        transform.transform.translation.y = float(position[1] - sine * odom.position.x - cosine * odom.position.y)
        transform.transform.rotation.z = math.sin(correction / 2)
        transform.transform.rotation.w = math.cos(correction / 2)
        self.broadcast.sendTransform(transform)


def main():
    rclpy.init()
    node = SimLocalization()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
