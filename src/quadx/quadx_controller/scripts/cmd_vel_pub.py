#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from quadx_msgs.msg import RobotVelocity
import math

class RobotVelocityHandler(Node):
    def __init__(self):
        super().__init__('robot_velocity_handler')

        self.declare_parameter('verbose', False)
        self.verbose = self.get_parameter('verbose').get_parameter_value().bool_value
        if self.verbose:
            self.get_logger().info(f"Verbose mode: {self.verbose}")

        self.subscription = self.create_subscription(
            Twist, 
            'cmd_vel',
            self.robot_velocity_callback, 
            10)

        self.publisher_ = self.create_publisher(RobotVelocity, 'robot_velocity', 10)
        if self.verbose:
            self.get_logger().info("Node started: RobotVelocityHandler")

        # Timer variable for motion tracking
        self.motion_start_time = None
        self.last_command = None
        self.timeout = self.declare_parameter('cmd_vel_timeout', 0.0).value
        if self.timeout > 0:
            self.create_timer(self.timeout / 4, self.stop_on_timeout)

    def stop_on_timeout(self):
        if self.last_command is None:
            return
        elapsed = (self.get_clock().now() - self.last_command).nanoseconds / 1e9
        if elapsed >= self.timeout or elapsed < 0:
            self.robot_velocity_callback(Twist())
            self.last_command = None

    def robot_velocity_callback(self, msg: Twist):
        if not all(math.isfinite(v) for v in (msg.linear.x, msg.linear.y, msg.linear.z,
                                               msg.angular.x, msg.angular.y, msg.angular.z)):
            return
        self.last_command = self.get_clock().now()
        # Check if there's any non-zero velocity
        has_velocity = (msg.linear.x != 0 or msg.linear.y != 0 or 
                        msg.linear.z != 0 or 
                        msg.angular.x != 0 or msg.angular.y != 0 or msg.angular.z != 0)

        current_time = self.get_clock().now()

        # If non-zero velocity and timer not started - start it
        if has_velocity and self.motion_start_time is None:
            self.motion_start_time = current_time
            if self.verbose:
                self.get_logger().info(f"Motion started at time: {current_time.to_msg()}")

        # If no velocity (robot stopped) and timer was running - stop it
        if not has_velocity and self.motion_start_time is not None:
            elapsed = current_time - self.motion_start_time
            if self.verbose:
                self.get_logger().info(f"Motion stopped at time: {current_time.to_msg()}")
                self.get_logger().info(f"Elapsed motion time: {elapsed.nanoseconds / 1e9:.3f} seconds")
            self.motion_start_time = None
        if self.verbose:
            self.get_logger().info(
                f"Received Twist: linear=({msg.linear.x}, {msg.linear.y}, {msg.linear.z}), "
                f"angular=({msg.angular.x}, {msg.angular.y}, {msg.angular.z})"
            )

        new_msg = RobotVelocity()
        new_msg.robot_id = 1

        new_msg.cmd_vel.linear.x = self.multiply_and_limit(msg.linear.x, 0.035, -1.0, 1.0)
        new_msg.cmd_vel.linear.y = self.multiply_and_limit(msg.linear.y, 0.012, -1.0, 1.0)
        new_msg.cmd_vel.linear.z = msg.linear.z

        new_msg.cmd_vel.angular.x = msg.angular.x
        new_msg.cmd_vel.angular.y = msg.angular.y
        new_msg.cmd_vel.angular.z = self.multiply_and_limit(msg.angular.z, 0.5, -0.5, 0.5)

        self.publisher_.publish(new_msg)
        if self.verbose:
            self.get_logger().info(
                f"Published RobotVelocity: robot_id={new_msg.robot_id}, "
                f"linear=({new_msg.cmd_vel.linear.x}, {new_msg.cmd_vel.linear.y}, {new_msg.cmd_vel.linear.z}), "
                f"angular=({new_msg.cmd_vel.angular.x}, {new_msg.cmd_vel.angular.y}, {new_msg.cmd_vel.angular.z})"
            )
        
    def multiply_and_limit(self, value, scale_factor, min_limit, max_limit):
        # Handle positive and negative values separately
        if value > 0:
            adjusted_value = value * 0.035
            scaled_value = scale_factor * (1 - math.exp(-100 * adjusted_value))
        else:
            # For negative values, multiply by -0.035
            adjusted_value = (-value) * 0.035
            scaled_value = -scale_factor * (1 - math.exp(-100 * adjusted_value))
        
        return self.limit_value(scaled_value, min_limit, max_limit)

    def limit_value(self, value, min_limit, max_limit):
        if value > max_limit:
            return max_limit
        elif value < min_limit:
            return min_limit
        else:
            return value

    def limit(self, value, min_limit, max_limit):
        if value > max_limit:
            return max_limit
        elif value < min_limit:
            return min_limit
        else:
            return value

def main(args=None):
    rclpy.init(args=args)
    node = RobotVelocityHandler()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    node.destroy_node()
    rclpy.try_shutdown()

if __name__ == '__main__':
    main()