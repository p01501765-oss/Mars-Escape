#!/usr/bin/env python3
# Author: lnotspotl, abutalipovvv
import rclpy
import numpy as np
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray, String
from std_srvs.srv import SetBool
from geometry_msgs.msg import Twist
from InverseKinematics import robot_IK
from RobotController import RobotController
from RobotController.StairGait import StairDescent, StairGait
from RoboticsUtilities.Transformations import rotx, roty, rotz, rotxyz
from quadx_msgs.msg import RobotFootContact

USE_IMU = True
RATE = 50  # Existing gait integration step is 0.02 s.
STARTUP_DELAY = 3.0  # Seconds to wait before sending commands

class RobotControllerNode(Node):
    def __init__(self):
        super().__init__("Robot_Controller")

        self.startup_delay = self.declare_parameter('startup_delay', STARTUP_DELAY).value
        self.start_time = self.get_clock().now()
        self.startup_complete = False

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
        # The xacro hip centers are at (+/-0.1934, +/-0.0465). Using the
        # nominal torso length adds 5.3 mm per foot each time we re-anchor.
        self.descent_ik = robot_IK.InverseKinematics([2 * .1934, 2 * .0465], legs)
        self.stair_gait = None
        self.stair_descent = None
        self.stair_feet = None
        self.stair_contacts = None
        self.stair_geometric_contacts = None
        self.stair_measured_x = None
        self.stair_measured_y = None
        self.stair_measured_z = None
        self.stair_fault_reported = False
        self.stair_fault_pub = self.create_publisher(String, '/stair/fault', 1)
        self.stair_pose_at = None
        self.stair_velocity_at = None
        self.stair_forward = False
        self.stair_me332 = self.declare_parameter('stair_me332', False).value
        self.stair_support_recovery = self.declare_parameter('stair_support_recovery', False).value
        self.stair_contact_planner = self.declare_parameter('stair_contact_planner', False).value
        self.stair_clearance = None
        self.stair_support_extension = np.zeros(4)
        self.stair_support_loss_at = None
        static_on_start = self.declare_parameter('stair_static_gait', False).value
        if static_on_start:
            start_x = self.declare_parameter('stair_start_x', -1.2).value
            start_y = self.declare_parameter('stair_start_y', 0.0).value
            if self.stair_me332:
                start_x, start_y = -1.35 - start_x, -3.76 - start_y
            edges = (0., .32, .64, 1.46, 1.78, 2.10) if self.stair_me332 else None
            self.stair_gait = StairGait(self.robot.default_stance, start_x, start_y, edges)
            self.stair_gait.limit_descent_reach = self.stair_support_recovery and self.stair_me332
        if static_on_start or self.stair_me332:
            self.create_subscription(RobotFootContact, 'stair_measured_contacts', self.on_stair_contact, 10)
            self.create_subscription(Twist, '/stair/base_pose', self.on_stair_pose, 10)
            if self.stair_me332:
                self.create_subscription(RobotFootContact, '/stair/geometric_contacts',
                                         self.on_stair_geometric_contacts, 10)
                self.create_subscription(Twist, '/stair/cmd_vel', self.on_stair_velocity, 10)
                if self.stair_support_recovery or self.stair_contact_planner:
                    self.create_subscription(Float64MultiArray, '/stair/foot_clearance',
                                             self.on_stair_clearance, 10)
                if self.stair_contact_planner:
                    self.create_subscription(Float64MultiArray, '/stair/feet', self.on_stair_feet, 10)
                self.create_service(SetBool, '/stair/active', self.set_stair_control)

        
        self.joint_command_publisher = self.create_publisher(
            Float64MultiArray, "joint_group_controller/commands", 10
        )
        self.timer = self.create_timer(1.0 / RATE, self.control_loop)

    def on_stair_contact(self, msg):
        if len(msg.contacts) == 4:
            self.stair_contacts = msg.contacts

    def on_stair_pose(self, msg):
        self.stair_pose_at = self.get_clock().now()
        self.stair_measured_x = msg.linear.x
        self.stair_measured_y = msg.linear.y
        if self.stair_me332:
            self.stair_measured_x = -1.35 - self.stair_measured_x
            self.stair_measured_y = -3.76 - self.stair_measured_y
        self.stair_measured_z = msg.linear.z
        self.stair_rotation = rotz(msg.angular.z) @ roty(msg.angular.y) @ rotx(msg.angular.x)

    def on_stair_velocity(self, msg):
        self.stair_velocity_at = self.get_clock().now()
        self.stair_forward = msg.linear.x > 0

    def on_stair_clearance(self, msg):
        if len(msg.data) == 4 and np.isfinite(msg.data).all():
            self.stair_clearance = (self.get_clock().now(), np.array(msg.data))

    def on_stair_feet(self, msg):
        if len(msg.data) == 12 and np.isfinite(msg.data).all():
            self.stair_feet = (self.get_clock().now(), np.array(msg.data).reshape(4, 3))

    def descent_feet(self, moving):
        if not self.stair_contact_planner or self.stair_feet is None:
            return None
        now = self.get_clock().now()
        stamp, feet = self.stair_feet
        if (now - stamp).nanoseconds > 300_000_000:
            return None
        if (self.stair_descent is None and moving and self.stair_gait.tick == 0
                and self.stair_measured_x >= self.stair_gait.descent_start - .46):
            heights = np.asarray(self.stair_gait.LEVELS)[np.searchsorted(self.stair_gait.EDGES, feet[:, 0])]
            if np.max(np.abs(feet[:, 2] - heights)) < .009:
                body = (self.stair_measured_x, self.stair_measured_y, self.stair_measured_z)
                self.stair_descent = StairDescent(self.stair_gait.EDGES, feet, body, self.descent_ik)
                self.get_logger().info('STAIR DESCENT: starting from four measured contacts')
        return feet

    def update_stair_support(self, moving):
        """Pause a descent swing while an intended support foot is airborne."""
        gait = self.stair_gait
        now = self.get_clock().now()
        if (not self.stair_support_recovery or not self.stair_me332 or
                self.stair_measured_x is None or not gait.near_descent(self.stair_measured_x)):
            self.stair_support_extension[:] = 0.
            self.stair_support_loss_at = None
            return moving
        if not moving or gait.fault:
            return False
        if self.stair_clearance is None or (now - self.stair_clearance[0]).nanoseconds > 600_000_000:
            return False
        _, clearance = self.stair_clearance
        supports = [leg for leg in range(4) if leg != gait.next_leg]
        self.stair_support_extension = np.clip(
            self.stair_support_extension + np.where(clearance > .006, .005, 0.), 0., .095)
        if gait.swing_leg is not None:
            self.stair_support_extension[gait.swing_leg] = 0.
        critical = gait.tick >= gait.shift_ticks and any(clearance[leg] > .023 for leg in supports)
        if critical:
            if self.stair_support_loss_at is None:
                self.stair_support_loss_at = now
                self.get_logger().info('STAIR SUPPORT: holding swing until stance feet reach the tread')
            elif (now - self.stair_support_loss_at).nanoseconds > 3_000_000_000:
                gaps = [round(float(value), 3) for value in clearance]
                gait.fault = f'STAIR SUPPORT: could not restore stance contacts; clearances {gaps} m'
            return False
        self.stair_support_loss_at = None
        return moving

    def set_stair_control(self, request, response):
        now = self.get_clock().now()
        if self.stair_pose_at is None or (now - self.stair_pose_at).nanoseconds > 1_000_000_000:
            response.message = 'Stair handoff requires fresh Gazebo pose'
            return response
        x, y, z = self.stair_measured_x, self.stair_measured_y, self.stair_measured_z
        if request.data and self.stair_gait is None:
            if not (-.68 <= x <= -.32 and abs(y) <= .14 and z < .34):
                response.message = 'Robot must be stopped on the entrance floor'
                return response
            if np.linalg.norm(self.robot.command.velocity) > .001 or np.linalg.norm(self.robot.command.yaw_rate) > .01:
                response.message = 'Navigation must release its velocity command before handoff'
                return response
            self.stair_gait = StairGait(self.robot.default_stance, x, y, (0., .32, .64, 1.46, 1.78, 2.10))
            self.stair_gait.limit_descent_reach = self.stair_support_recovery
            self.stair_fault_reported = False
            self.stair_velocity_at = None
            self.stair_support_extension[:] = 0.
            self.stair_support_loss_at = None
        elif not request.data and self.stair_gait is not None:
            if x < 2.32 or z >= .34 or abs(self.robot.state.imu_roll) > .25:
                response.message = 'Navigation can resume after the robot returns upright to the exit floor'
                return response
            self.stair_gait = None
            self.stair_descent = None
            self.robot.command.velocity[:] = 0.
            self.robot.command.yaw_rate[:] = 0.
            self.robot.state.ticks = 0
        response.success = True
        response.message = 'Stair controller active' if request.data else 'Navigation controller active'
        return response

    def on_stair_geometric_contacts(self, msg):
        if len(msg.contacts) == 4:
            self.stair_geometric_contacts = (self.get_clock().now(), msg.contacts)

    def control_loop(self):
        # Wait for startup delay before sending any commands
        if not self.startup_complete:
            elapsed = (self.get_clock().now() - self.start_time).nanoseconds / 1e9
            if elapsed < self.startup_delay:
                return  # Don't send commands yet
            else:
                self.startup_complete = True
                self.get_logger().info("Startup complete - now sending commands")

        if self.verbose:
            self.get_logger().info("Control loop triggered")
        
        if self.stair_gait is None:
            self.robot.change_controller()
            leg_positions = self.robot.run()
        else:
            contacts = self.stair_contacts
            if self.stair_geometric_contacts is not None:
                stamp, geometric = self.stair_geometric_contacts
                if (self.get_clock().now() - stamp).nanoseconds < 700_000_000:
                    contacts = [sensed or near_floor for sensed, near_floor in
                                zip(contacts or [False] * 4, geometric)]
            moving = self.robot.command.velocity[0] > 0
            if self.stair_me332:
                now = self.get_clock().now()
                moving = (self.stair_forward and self.stair_velocity_at is not None
                          and (now - self.stair_velocity_at).nanoseconds < 500_000_000
                          and self.stair_pose_at is not None
                          and (now - self.stair_pose_at).nanoseconds < 1_000_000_000)
            feet = self.descent_feet(moving)
            if self.stair_descent is None:
                moving = self.update_stair_support(moving)
                leg_positions = self.stair_gait.step(
                    moving, contacts, self.stair_measured_x, self.stair_measured_y)
                fault = self.stair_gait.fault
            else:
                body = np.array([self.stair_measured_x, self.stair_measured_y, self.stair_measured_z])
                previous_tick, swing = self.stair_descent.tick, self.stair_descent.leg
                leg_positions = self.stair_descent.step(moving, feet, body, self.stair_rotation)
                if previous_tick == self.stair_descent.SHIFT_TICKS and self.stair_descent.tick == previous_tick + 1:
                    target = self.stair_descent.target
                    self.get_logger().info(f'STAIR SWING: foot {swing}, body {body.round(3).tolist()}, '
                                           f'target {target.round(3).tolist()}')
                if previous_tick and self.stair_descent.tick == 0:
                    leg = ('FR', 'FL', 'RR', 'RL')[swing]
                    self.get_logger().info(f'STAIR TOUCHDOWN: {leg} at {feet[swing].round(3).tolist()}')
                fault = self.stair_descent.fault
            if fault and not self.stair_fault_reported:
                self.get_logger().error(fault)
                self.stair_fault_pub.publish(String(data=fault))
                self.stair_fault_reported = True

        dx = self.robot.state.body_local_position[0]
        dy = self.robot.state.body_local_position[1]
        dz = self.robot.state.body_local_position[2]

        roll = self.robot.state.body_local_orientation[0]
        pitch = self.robot.state.body_local_orientation[1]
        yaw = self.robot.state.body_local_orientation[2]
        drop_leg = None
        if self.stair_descent is not None and self.stair_descent.tick > self.stair_descent.SHIFT_TICKS:
            drop_leg = self.stair_descent.leg
        if (self.stair_gait is not None and self.stair_descent is None and self.stair_measured_x is not None
                and (self.stair_me332 or self.stair_gait.near_descent(self.stair_measured_x))):
            leg = self.stair_gait.swing_leg
            if self.stair_gait.near_descent(self.stair_measured_x):
                # Shorten the high-side support legs and lengthen the low side.
                for support in range(4):
                    if support != leg:
                        correction = .8 * self.robot.state.imu_roll * leg_positions[1, support]
                        leg_positions[2, support] += np.clip(correction, -.04, .04)
                        leg_positions[2, support] -= self.stair_support_extension[support]
            if leg is not None:
                max_roll = .50 if self.stair_gait.near_descent(self.stair_measured_x) else .20
                tilt = rotxyz(
                    float(np.clip(self.robot.state.imu_roll, -max_roll, max_roll)),
                    float(np.clip(self.robot.state.imu_pitch, -.20, .20)), 0.)
                target = leg_positions[:, leg].copy()
                drop_edge = self.stair_gait.drop_edge
                if drop_edge is not None:
                    drop_leg = leg
                    target[0] = min(target[0], drop_edge + self.stair_gait.DROP_EDGE_CLEARANCE
                                    - self.stair_measured_x)
                # Stair heights describe the contact surface, so the desired
                # foot center is one 20 mm foot radius above that surface.
                target[2] = self.stair_gait.feet[leg, 2] + .02 - self.stair_measured_z
                leg_positions[:, leg] = tilt.T @ target

        try:
            
            ik = self.descent_ik if self.stair_descent is not None else self.inverseKinematics
            joint_angles = ik.inverse_kinematics(
                leg_positions, dx, dy, dz, roll, pitch, yaw, limit_knee_for=drop_leg)

            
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
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

if __name__ == "__main__":
    main()
