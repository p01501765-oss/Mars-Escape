#!/usr/bin/env python3
# Author: lnotspotl, abutalipovvv
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray  
from quadx_msgs.msg import RobotModeCommand, RobotVelocity  
from quadx_msgs.srv import RobotBehaviorCommand
from InverseKinematics import robot_IK
from RobotController import RobotController
import numpy as np
import time

USE_IMU = True
RATE = 60
STARTUP_DELAY = 3.0  # Seconds to wait before sending commands

class RobotControllerNode(Node):
    def __init__(self):
        super().__init__("Robot_Controller")

        # Startup delay - don't send commands immediately
        self.start_time = time.time()
        self.startup_complete = False
        self.get_logger().info(f"Controller starting - waiting {STARTUP_DELAY}s before sending commands...")

        # Declare parameters
        self.declare_parameter('verbose', False)
        self.verbose = self.get_parameter('verbose').get_parameter_value().bool_value
        if self.verbose:
            self.get_logger().info(f"Verbose mode: {self.verbose}")

        # Robot geometry
        body = [0.3762, 0.0935] # [torso length, half body width] 
        legs = [0.0, 0.0955, 0.213, 0.213] # [hip offset, hip-thigh link, thigh-knee link, knee-foot link]
        
        self.declare_parameter('robot_id', 1)
        self.robot_id = self.get_parameter('robot_id').get_parameter_value().integer_value

        
        self.robot = RobotController.Robot(self, body, legs, USE_IMU, self.robot_id)
        self.inverseKinematics = robot_IK.InverseKinematics(body, legs)

        
        self.joint_command_publisher = self.create_publisher(Float64MultiArray, "joint_group_controller/commands", 10)

        
        self.create_subscription(RobotModeCommand, "robot_mode", self.robot.mode_callback, 10)
        self.create_subscription(RobotVelocity, "robot_velocity", self.robot.velocity_callback, 10)

        
        self.timer = self.create_timer(1.0 / RATE, self.control_loop)

    def control_loop(self):
        # Wait for startup delay before sending any commands
        if not self.startup_complete:
            elapsed = time.time() - self.start_time
            if elapsed < STARTUP_DELAY:
                return  # Don't send commands yet
            else:
                self.startup_complete = True
                self.get_logger().info("Startup complete - now sending commands")

        if self.verbose:
            self.get_logger().info("Control loop triggered")
        
        leg_positions = self.robot.run() # desired leg positions
        
        
        self.robot.change_controller()

        dx = self.robot.state.body_local_position[0]
        dy = self.robot.state.body_local_position[1]
        dz = self.robot.state.body_local_position[2]

        roll = self.robot.state.body_local_orientation[0]
        pitch = self.robot.state.body_local_orientation[1]
        yaw = self.robot.state.body_local_orientation[2]

        try:
            
            joint_angles = self.inverseKinematics.inverse_kinematics(leg_positions, dx, dy, dz, roll, pitch, yaw)

            
            joint_command_msg = Float64MultiArray()
            joint_command_msg.data = joint_angles  
            self.joint_command_publisher.publish(joint_command_msg)
            if self.verbose:
                self.get_logger().info(f"Published joint angles: {joint_angles}")

        except Exception as e:
            self.get_logger().error(f"Error in control loop: {e}")

def main(args=None):
    rclpy.init(args=args)
    node = RobotControllerNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == "__main__":
    main()
