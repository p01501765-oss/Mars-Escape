#!/usr/bin/env python3
# Author: mike4192 https://github.com/mike4192/spotMicro, lnotspotl, abutalipovvv

import numpy as np
import rclpy
from rclpy.node import Node
from RoboticsUtilities.Transformations import rotxyz, rotz
from .GaitController import GaitController
from .PIDController import PID_controller
from geometry_msgs.msg import Twist
from quadx_msgs.msg import RobotFootContact


# RobotVelocity uses the joystick-compatible scale. Convert it to physical
# ground speed before integrating a planted foot in the body frame.
FLAT_VELOCITY_SCALE = 10.0


class TrotGaitController(GaitController):
    def __init__(self, node, default_stance, stance_time, swing_time, time_step, use_imu):
        self.node = node  
        self.use_imu = use_imu
        self.use_button = True
        self.autoRest = True
        self.trotNeeded = True
        self.stair_terrain_feedback = node.declare_parameter('stair_terrain_feedback', False).value
        self.stair_base_pose = None
        self._swing_start_world_z = np.zeros(4)
        self._swing_active = np.zeros(4, dtype=bool)
        self._support_ground_z = np.zeros(4)
        if self.stair_terrain_feedback:
            node.create_subscription(Twist, '/stair/base_pose', self._stair_pose_callback, 10)
        
        
        self.stair_single_leg = node.declare_parameter('stair_single_leg', False).value
        self.flat_trot = not (self.stair_single_leg or self.stair_terrain_feedback)
        self.swing_start = np.zeros((3, 4))
        if self.stair_single_leg:
            # Keep three supporting feet during each stair swing.
            contact_phases = np.array([[0, 1, 1, 1],
                                       [1, 1, 0, 1],
                                       [1, 1, 1, 0],
                                       [1, 0, 1, 1]])
        elif self.stair_terrain_feedback:
            contact_phases = np.array([[1, 1, 1, 0],
                                       [1, 0, 1, 1],
                                       [1, 0, 1, 1],
                                       [1, 1, 1, 0]])
        else:
            # Each row is a phase in FR, FL, RR, RL order. The scheduler
            # stores legs in rows, so transpose the table at its boundary.
            contact_phases = np.array([[1, 1, 1, 1],
                                       [1, 0, 0, 1],
                                       [1, 1, 1, 1],
                                       [0, 1, 1, 0]]).T

        z_error_constant = 0.02  # This constant determines how fast we move
                                 # toward the goal in the z direction
        z_leg_lift = node.declare_parameter('trot_step_height', 0.14).value
        stride_scale = node.declare_parameter('trot_stride_scale', 1.0).value

        super().__init__(stance_time, swing_time, time_step, contact_phases, default_stance)
        
        self.velocity_pub = self.node.create_publisher(Twist, "controller_velocity", 10)

        self.foot_contact_pub = self.node.create_publisher(RobotFootContact, "foot_contact", 10)

        self.max_x_velocity = 0.035  # [m/s]
        self.max_y_velocity = 0.012  # [m/s]
        self.max_yaw_rate = 0.5  # [rad/s]

        self.swingController = TrotSwingController(
            self.stance_ticks,
            self.swing_ticks,
            self.time_step,
            self.phase_length,
            z_leg_lift,
            self.default_stance,
            stride_scale
        )

        self.stanceController = TrotStanceController(
            self.phase_length,
            self.stance_ticks,
            self.swing_ticks,
            self.time_step,
            z_error_constant
        )

        # TODO: tune kp, ki and kd
        #                                     kp    ki    kd
        self.pid_controller = PID_controller(0.15, 0.02, 0.002)

    def _stair_pose_callback(self, msg):
        self.stair_base_pose = (msg.linear.x, msg.linear.y, msg.linear.z)

    @staticmethod
    def _course_height(world_x):
        if world_x < 0.0 or world_x >= 3.5:
            return 0.0
        if world_x < 0.5 or world_x >= 3.0:
            return 0.1
        if world_x < 1.0 or world_x >= 2.5:
            return 0.2
        return 0.3

    def updateStateCommand(self, msg, state, command):
        command.velocity[0] = msg.axes[4] * self.max_x_velocity
        command.velocity[1] = msg.axes[3] * self.max_y_velocity
        command.yaw_rate[2] = msg.axes[0] * self.max_yaw_rate

        
        velocity_msg = Twist()
        velocity_msg.linear.x = command.velocity[0]
        velocity_msg.linear.y = command.velocity[1]
        velocity_msg.angular.z = command.yaw_rate[2]
        self.velocity_pub.publish(velocity_msg)

        velocity_msg_raw = Twist()
        velocity_msg_raw.linear.x = msg.axes[4] * 0.5  
        velocity_msg_raw.linear.y = msg.axes[3] * 0.5  
        velocity_msg_raw.angular.z = msg.axes[0]
        self.velocity_pub.publish(velocity_msg_raw)

        if self.use_button:
            if msg.buttons[7]:
                self.use_imu = not self.use_imu
                self.use_button = False
                self.get_logger().info(f"Trot Gait Controller - Use roll/pitch compensation: {self.use_imu}")

            elif msg.buttons[6]:
                self.autoRest = not self.autoRest
                if not self.autoRest:
                    self.trotNeeded = True
                self.use_button = False
                self.get_logger().info(f"Trot Gait Controller - Use autorest: {self.autoRest}")
            
        if not self.use_button:
            if not (msg.buttons[6] or msg.buttons[7]):
                self.use_button = True

    def step(self, state, command):
        if self.autoRest:
            if command.velocity[0] == 0 and command.velocity[1] == 0 and np.all(command.yaw_rate == 0):
                if state.ticks % (2 * self.phase_length) == 0:
                    self.trotNeeded = False
            else:
                self.trotNeeded = True

        if self.trotNeeded:
            contact_modes = self.contacts(state.ticks)

            foot_contact_msg = RobotFootContact()
            foot_contact_msg.contacts = [bool(mode) for mode in contact_modes.tolist()]
            self.foot_contact_pub.publish(foot_contact_msg)

            new_foot_locations = np.zeros((3, 4))
            for leg_index in range(4):
                contact_mode = contact_modes[leg_index]
                if self.flat_trot:
                    new_location = self.flat_foot_location(leg_index, contact_mode, state, command)
                elif contact_mode == 1:
                    new_location = self.stanceController.next_foot_location(leg_index, state, command)
                else:
                    swing_proportion = float(self.subphase_ticks(state.ticks)) / float(self.swing_ticks)
                    landing_override = None
                    if self.stair_terrain_feedback and self.stair_base_pose is not None:
                        base_x = self.stair_base_pose[0]
                        planned_x = base_x + self.swingController.raibert_touchdown_location(
                            leg_index, command)[0]
                        for edge in (0.0, 0.5, 1.0, 2.5, 3.0, 3.5):
                            if edge - 0.10 <= planned_x < edge + 0.10:
                                landing_override = edge + 0.12 - base_x
                                break
                    new_location = self.swingController.next_foot_location(
                        swing_proportion, leg_index, state, command, landing_override)

                if self.stair_terrain_feedback and self.stair_base_pose is not None:
                    base_x, _, base_z = self.stair_base_pose
                    foot_x = base_x + new_location[0]
                    if contact_mode == 0:
                        if not self._swing_active[leg_index]:
                            self._swing_start_world_z[leg_index] = (
                                state.foot_locations[2, leg_index] + base_z)
                            self._swing_active[leg_index] = True
                        landing_x = base_x + (landing_override if landing_override is not None
                                                else self.swingController.raibert_touchdown_location(
                                                    leg_index, command)[0])
                        ground_z = self._course_height(landing_x)
                        lift = self.swingController.swing_height(swing_proportion)
                        new_location[2] = (
                            (1 - swing_proportion) * self._swing_start_world_z[leg_index]
                            + swing_proportion * ground_z - base_z + lift)
                    else:
                        if self._swing_active[leg_index]:
                            self._support_ground_z[leg_index] = self._course_height(foot_x)
                            self._swing_active[leg_index] = False
                        target_z = self._support_ground_z[leg_index] - base_z
                        new_location[2] = state.foot_locations[2, leg_index] + np.clip(
                            target_z - state.foot_locations[2, leg_index], -0.008, 0.008)

                new_foot_locations[:, leg_index] = new_location

            # Compensation for roll and pitch
            if self.use_imu and not self.flat_trot:
                compensation = self.pid_controller.run(state.imu_roll, state.imu_pitch)
                roll_compensation = -compensation[0]
                pitch_compensation = -compensation[1]

                rot = rotxyz(roll_compensation, pitch_compensation, 0)
                new_foot_locations = np.matmul(rot, new_foot_locations)

            state.ticks += 1
            return new_foot_locations
        else:
            state.ticks = 0
            temp = self.default_stance.copy()
            temp[2] = [command.robot_height] * 4

            foot_contact_msg = RobotFootContact()
            foot_contact_msg.contacts = [True, True, True, True]  # [FR, FL, RR, RL]
            self.foot_contact_pub.publish(foot_contact_msg)
            
            return temp

    def flat_foot_location(self, leg, planted, state, command):
        dt = self.time_step
        yaw = command.yaw_rate[2]
        scale = self.swingController.stride_scale
        if scale > 1.:
            # Keep the nominal stance for tight turns and lateral alignment.
            straight = np.clip(1. - abs(yaw) / .25, 0., 1.)
            scale = 1. + (scale - 1.) * straight
        velocity = command.velocity * FLAT_VELOCITY_SCALE * scale
        current = state.foot_locations[:, leg]
        if planted:
            foot = rotz(-yaw * dt) @ current
            foot[:2] -= velocity[:2] * dt
            foot[2] = command.robot_height
            return foot

        tick = self.subphase_ticks(state.ticks)
        if tick == 0:
            self.swing_start[:, leg] = current
        phase = (tick + 1) / self.swing_ticks
        blend = phase * phase * (3.0 - 2.0 * phase)
        half_stance = (self.phase_length - self.swing_ticks) * dt / 2.0
        landing = rotz(yaw * half_stance) @ self.default_stance[:, leg]
        landing[:2] += velocity[:2] * half_stance
        foot = self.swing_start[:, leg] + blend * (landing - self.swing_start[:, leg])
        lift = 16.0 * phase**2 * (1.0 - phase)**2
        foot[2] = command.robot_height + self.swingController.z_leg_lift * lift
        return foot

    def run(self, state, command):
        state.foot_locations = self.step(state, command)
        state.robot_height = command.robot_height

        if self.flat_trot and self.use_imu and self.trotNeeded:
            # Apply body attitude to the command only. The stored trajectory
            # remains level so compensation cannot accumulate each tick.
            roll, pitch = np.clip(.35 * np.array([state.imu_roll, state.imu_pitch]), -.12, .12)
            return rotxyz(roll, pitch, 0.0).T @ state.foot_locations
        return state.foot_locations

class TrotSwingController:
    def __init__(self, stance_ticks, swing_ticks, time_step, phase_length, z_leg_lift, default_stance,
                 stride_scale):
        self.stance_ticks = stance_ticks
        self.swing_ticks = swing_ticks
        self.time_step = time_step
        self.phase_length = phase_length
        self.z_leg_lift = z_leg_lift
        self.default_stance = default_stance
        self.stride_scale = stride_scale

    def raibert_touchdown_location(self, leg_index, command):
        scale_factor = self.stride_scale
        delta_pos_2d = command.velocity * self.phase_length * self.time_step * scale_factor
        delta_pos = np.array([delta_pos_2d[0], delta_pos_2d[1], 0])

        theta = self.stance_ticks * self.time_step * command.yaw_rate[2]
        rotation = rotz(theta)

        return np.matmul(rotation, self.default_stance[:, leg_index]) + delta_pos

    def swing_height(self, swing_phase):
        scale_factor = 1.0  
        if swing_phase < 0.5:
            swing_height_ = (swing_phase / 0.5) * self.z_leg_lift * scale_factor
        else:
            swing_height_ = self.z_leg_lift * (1 - (swing_phase - 0.5) / 0.5) * scale_factor
        return swing_height_

    def next_foot_location(self, swing_prop, leg_index, state, command, landing_x=None):
        assert 0 <= swing_prop <= 1
        foot_location = state.foot_locations[:, leg_index]
        swing_height_ = self.swing_height(swing_prop)
        touchdown_location = self.raibert_touchdown_location(leg_index, command)
        if landing_x is not None:
            touchdown_location[0] = landing_x

        time_left = self.time_step * self.swing_ticks * (1.0 - swing_prop)
        velocity = (touchdown_location - foot_location) / float(time_left) * np.array([1, 1, 0])

        delta_foot_location = velocity * self.time_step
        z_vector = np.array([0, 0, swing_height_ + command.robot_height])
        return foot_location * np.array([1, 1, 0]) + z_vector + delta_foot_location

class TrotStanceController:
    def __init__(self, phase_length, stance_ticks, swing_ticks, time_step, z_error_constant):
        self.phase_length = phase_length
        self.stance_ticks = stance_ticks
        self.swing_ticks = swing_ticks
        self.time_step = time_step
        self.z_error_constant = z_error_constant

    def position_delta(self, leg_index, state, command):
        z = state.foot_locations[2, leg_index]

        step_dist_x = command.velocity[0] * (float(self.phase_length) / self.swing_ticks)
        step_dist_y = command.velocity[1] * (float(self.phase_length) / self.swing_ticks)

        
        velocity = np.array([
            -(step_dist_x / 4) / (float(self.time_step) * self.stance_ticks),
            -(step_dist_y / 4) / (float(self.time_step) * self.stance_ticks),
            1.0 / self.z_error_constant * (state.robot_height - z)
        ])

        delta_pos = velocity * self.time_step
        delta_ori = rotxyz(
            -command.yaw_rate[0] * self.time_step,  # Roll
            -command.yaw_rate[1] * self.time_step,  # Pitch
            -command.yaw_rate[2] * self.time_step   # Yaw
        )
        return (delta_pos, delta_ori)

    def next_foot_location(self, leg_index, state, command):
        foot_location = state.foot_locations[:, leg_index]
        (delta_pos, delta_ori) = self.position_delta(leg_index, state, command)
        next_foot_location = np.matmul(delta_ori, foot_location) + delta_pos
        return next_foot_location
