#!/usr/bin/env python3
# Author: lnotspotl, abutalipovvv
import numpy as np
import tf_transformations
from .StateCommand import State, Command, BehaviorState
from .RestController import RestController
from .TrotGaitController import TrotGaitController
from .CrawlGaitController import CrawlGaitController
from .StandController import StandController
from sensor_msgs.msg import Imu
from rclpy.qos import qos_profile_sensor_data
from quadx_msgs.msg import RobotModeCommand, RobotVelocity
from quadx_msgs.srv import RobotBehaviorCommand

class Robot:
    def __init__(self, node, body, legs, imu, robot_id):
        self.body = body
        self.legs = legs
        self.node = node  
        self.robot_id = robot_id  

        self.delta_x = self.body[0] * 0.5
        self.delta_y = self.body[1] * 0.5 + self.legs[1]
        self.x_shift_front = 0.02
        self.x_shift_back = -0.0
        self.default_height = 0.25

        self.trotGaitController = TrotGaitController(
            self.node, self.default_stance,
            stance_time=0.04, swing_time=0.18, time_step=0.02,
            use_imu=imu
        )

        self.crawlGaitController = CrawlGaitController(
            self.default_stance,
            stance_time=0.55, swing_time=0.45, time_step=0.02
        )

        self.standController = StandController(self.node, self.default_stance)  # Pass node
        self.restController = RestController(self.default_stance)
        self.currentController = self.restController

        self.state = State(self.default_height)
        self.state.foot_locations = self.default_stance
        self.command = Command(self.default_height)
        if self.node.declare_parameter('cmd_vel_default_gait', False).value:
            self.currentController = self.trotGaitController
        if imu:
            self.node.create_subscription(Imu, 'imu/data', self.imu_callback, qos_profile_sensor_data)

        # Integrated simulation starts in TROT, which holds stance at zero velocity.
        self.command.trot_event = self.currentController is self.trotGaitController
        self.command.rest_event = not self.command.trot_event
        self.command.crawl_event = False
        self.command.stand_event = False

        self.node.create_subscription(RobotModeCommand, 'robot_mode', self.mode_callback, 10)
        self.node.create_subscription(RobotVelocity, 'robot_velocity', self.velocity_callback, 10)

        self.behavior_service = self.node.create_service(
            RobotBehaviorCommand,
            'robot_behavior_command',
            self.handle_behavior_command
        )

    def mode_callback(self, msg):
        
        if msg.robot_id == self.robot_id:
            if self.node.verbose:
                self.node.get_logger().info(f"Received mode command: {msg.mode} for robot_id: {msg.robot_id}")
            if msg.mode == "REST":
                self.command.rest_event = True
                self.command.trot_event = False
                self.command.crawl_event = False
                self.command.stand_event = False
            elif msg.mode == "TROT":
                self.command.rest_event = False
                self.command.trot_event = True
                self.command.crawl_event = False
                self.command.stand_event = False
            elif msg.mode == "CRAWL":
                self.command.rest_event = False
                self.command.trot_event = False
                self.command.crawl_event = True
                self.command.stand_event = False
            elif msg.mode == "STAND":
                self.command.rest_event = False
                self.command.trot_event = False
                self.command.crawl_event = False
                self.command.stand_event = True
            
            self.change_controller()

    def imu_callback(self, msg):
        q = msg.orientation
        roll, pitch, _ = tf_transformations.euler_from_quaternion((q.x, q.y, q.z, q.w))
        self.state.imu_roll = roll
        self.state.imu_pitch = pitch

    def velocity_callback(self, msg):
        if msg.robot_id == self.robot_id:
            self.command.velocity = np.array([
                msg.cmd_vel.linear.x,
                msg.cmd_vel.linear.y,
                msg.cmd_vel.linear.z
            ])  # [x, y, z]
            
            self.command.yaw_rate = np.array([
                msg.cmd_vel.angular.x,
                msg.cmd_vel.angular.y,
                msg.cmd_vel.angular.z
            ])  # [roll, pitch, yaw]
            
            if self.node.verbose:
                self.node.get_logger().info(
                    f"Velocity command updated: linear={self.command.velocity}, angular={self.command.yaw_rate}"
                )

    def handle_behavior_command(self, request, response):
        command = request.command.lower()
        self.node.get_logger().info(f"Received behavior command: {command}")

        if command == 'sit':
            self.command.stand_event = True
            self.command.rest_event = False
            self.command.trot_event = False
            self.command.crawl_event = False

            self.change_controller()
            self.state.body_local_position[2] = -0.15

            response.success = True
            response.message = "Robot sat down."
        
        elif command == 'up':
            self.command.rest_event = True
            self.command.stand_event = False
            self.command.trot_event = False
            self.command.crawl_event = False

            self.change_controller()
            self.state.body_local_position[2] = 0.0

            response.success = True
            response.message = "Robot stood up."
        
        elif command == 'walk':
            
            self.command.rest_event = True
            self.command.trot_event = True
            self.command.stand_event = False
            self.command.crawl_event = False

            self.change_controller()
            self.state.body_local_position[2] = 0.0

            response.success = True
            response.message = "Robot started walking."
        
        else:
            response.success = False
            response.message = f"Unknown command: {command}"

        return response

    def change_controller(self):
        # Helper to reset state for clean controller transitions
        def reset_state_for_transition():
            """Reset state to default values for clean controller transition"""
            self.state.foot_locations = self.default_stance.copy()
            self.state.ticks = 0
            self.state.body_local_position = np.array([0.0, 0.0, 0.0])
            self.state.body_local_orientation = np.array([0.0, 0.0, 0.0])
            # Reset velocity commands to prevent continuous movement
            self.command.velocity = np.array([0.0, 0.0, 0.0])
            self.command.yaw_rate = np.array([0.0, 0.0, 0.0])

        if self.command.trot_event and self.command.rest_event:
            # 'walk' command: REST → TROT transition
            reset_state_for_transition()
            self.state.behavior_state = BehaviorState.TROT
            self.currentController = self.trotGaitController
            self.currentController.pid_controller.reset()
            self.command.rest_event = False
            self.command.trot_event = False
            self.node.get_logger().info("Switched to TROT controller (from walk command)")

        elif self.command.trot_event:
            # Allow direct transition to TROT from any state
            reset_state_for_transition()
            self.state.behavior_state = BehaviorState.TROT
            self.currentController = self.trotGaitController
            self.currentController.pid_controller.reset()
            self.command.trot_event = False
            self.node.get_logger().info("Switched to TROT controller")
        
        elif self.command.crawl_event:
            # Allow direct transition to CRAWL from any state
            reset_state_for_transition()
            self.state.behavior_state = BehaviorState.CRAWL
            self.currentController = self.crawlGaitController
            self.currentController.first_cycle = True
            self.command.crawl_event = False
            self.node.get_logger().info("Switched to CRAWL controller")
        
        elif self.command.stand_event:
            # Allow direct transition to STAND from any state
            reset_state_for_transition()
            self.state.behavior_state = BehaviorState.STAND
            self.currentController = self.standController
            self.state.body_local_position[2] = 0.005 
            self.command.stand_event = False
            self.node.get_logger().info("Switched to STAND controller")
        
        elif self.command.rest_event:
            reset_state_for_transition()
            self.state.behavior_state = BehaviorState.REST
            self.currentController = self.restController
            self.currentController.pid_controller.reset()
            self.command.rest_event = False
            self.node.get_logger().info("Switched to REST controller")


    def run(self):
        # Return data from the current controller
        return self.currentController.run(self.state, self.command)

    @property
    def default_stance(self):
        # FR, FL, RR, RL
        return np.array([
            [self.delta_x + self.x_shift_front, self.delta_x + self.x_shift_front, -self.delta_x + self.x_shift_back, -self.delta_x + self.x_shift_back],
            [-self.delta_y, self.delta_y, -self.delta_y, self.delta_y],
            [0, 0, 0, 0]
        ])

