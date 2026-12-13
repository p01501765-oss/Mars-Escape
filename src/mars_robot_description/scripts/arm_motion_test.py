#!/usr/bin/env python3
"""Exercise the Mars V4.1 arm in a clear, stationary Gazebo scene."""

import argparse
import math
from pathlib import Path
from time import monotonic
from xml.etree import ElementTree

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from controller_manager.controller_manager_services import ServiceNotFoundError, list_controllers
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray, String

COMMAND_TOPIC = '/arm_controller/commands'
LIMITED_TOPIC = '/arm_controller/limited_commands'
FINGER = 'finger_joint_1'
FOLLOWERS = ('finger_joint_2', 'finger_joint_3')
AXES = {
    'base_joint': (0.0, 0.0, 1.0),
    'shoulder_joint': (0.0, 1.0, 0.0),
    'elbow_joint': (0.0, 1.0, 0.0),
    'wrist_joint': (0.0, 1.0, 0.0),
    FINGER: (0.0, 1.0, 0.0),
}
START_TOLERANCE = 0.025
TARGET_TOLERANCE = 0.012
FEEDBACK_TIMEOUT = 0.8
STEP_TIMEOUT = 4.0
MAX_STEP = 0.025
STEP_DWELL = 0.18


def configured_joint_order():
    path = Path(get_package_share_directory('mars_robot_description')) / 'config/mars_robot_control.yaml'
    with path.open() as config:
        names = tuple(yaml.safe_load(config)['/**']['arm_controller']['ros__parameters']['joints'])
    # The simulated position controller also accepts internally driven mimic joints.
    names = tuple(name for name in names if name not in FOLLOWERS)
    if len(names) != len(AXES) or set(names) != set(AXES):
        raise ValueError(f'Unsupported arm_controller joint list: {names}')
    return names


def read_limits(description, names):
    model = ElementTree.fromstring(description)
    if model.get('name') != 'mars_escape':
        raise ValueError('Expected the Mars Escape simulation robot_description')
    limits = {}
    for name in (*names, *FOLLOWERS):
        joint = model.find(f"./joint[@name='{name}']")
        if joint is None or joint.get('type') != 'revolute':
            raise ValueError(f'Missing revolute joint {name} in robot_description')
        axis = tuple(map(float, joint.find('axis').attrib['xyz'].split()))
        if axis != AXES.get(name, AXES[FINGER]):
            raise ValueError(f'{name} has unexpected axis {axis}; review the test poses')
        if name in FOLLOWERS:
            mimic = joint.find('mimic')
            if (mimic is None or mimic.get('joint') != FINGER
                    or float(mimic.get('multiplier', '1')) != 1.0
                    or float(mimic.get('offset', '0')) != 0.0):
                raise ValueError(f'{name} must match {FINGER} with a 1:1 mimic')
        limit = joint.find('limit')
        bounds = (float(limit.attrib['lower']), float(limit.attrib['upper']))
        if not all(map(math.isfinite, bounds)) or bounds[0] >= bounds[1]:
            raise ValueError(f'{name} has invalid position bounds {bounds}')
        limits[name] = bounds
    return limits


class ArmMotionTest(Node):
    def __init__(self, names):
        super().__init__('arm_motion_test')
        self.names = names
        self.description = None
        self.feedback = {}
        self.feedback_at = None
        self.feedback_count = 0
        self.limits = {}
        self.publisher = self.create_publisher(Float64MultiArray, COMMAND_TOPIC, 10)
        self.create_subscription(
            String, '/robot_description', self.on_description,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self.create_subscription(
            JointState, '/joint_states', self.on_feedback,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT),
        )

    def on_description(self, message):
        self.description = message.data

    def on_feedback(self, message):
        if len(message.name) != len(message.position):
            return
        positions = dict(zip(message.name, message.position))
        # Humble gz_ros2_control may export follower state with a _mimic suffix.
        positions.update({
            name: positions[f'{name}_mimic']
            for name in FOLLOWERS if f'{name}_mimic' in positions
        })
        self.feedback = positions
        self.feedback_at = monotonic()
        self.feedback_count += 1

    def feedback_errors(self, target, tolerance):
        errors = []
        for name, expected in target.items():
            actual = self.feedback.get(name)
            if actual is None:
                errors.append(f'{name}: missing from /joint_states')
            elif not math.isfinite(actual) or abs(actual - expected) > tolerance:
                errors.append(f'{name}: measured {actual:.4f}, expected {expected:.4f} rad')
        return errors

    def command_data(self, target):
        if len(target) != len(self.names) or set(target) != set(self.names):
            raise ValueError(f'Command must contain exactly these joints: {self.names}')
        values = dict(target, **dict.fromkeys(FOLLOWERS, target[FINGER]))
        for name, value in values.items():
            low, high = self.limits[name]
            if not math.isfinite(value) or not low <= value <= high:
                raise ValueError(f'{name}: {value} outside finite URDF range [{low}, {high}] rad')
        return [target[name] for name in self.names]

    def wait_target(self, target, previous_count, dwell, tolerance=TARGET_TOLERANCE):
        expected = dict(target, **dict.fromkeys(FOLLOWERS, target[FINGER]))
        started = monotonic()
        settled_since = None
        while rclpy.ok() and monotonic() - started < STEP_TIMEOUT:
            rclpy.spin_once(self, timeout_sec=0.05)
            now = monotonic()
            if self.feedback_at is None or now - self.feedback_at > FEEDBACK_TIMEOUT:
                raise RuntimeError('/joint_states stopped updating; check Gazebo pause and broadcaster')
            if self.feedback_count > previous_count and not self.feedback_errors(expected, tolerance):
                if settled_since is None:
                    settled_since = self.feedback_at
                if self.feedback_at - settled_since >= dwell:
                    return
            else:
                settled_since = None
        errors = self.feedback_errors(expected, tolerance)
        raise RuntimeError('Target did not settle: ' + ('; '.join(errors) or 'no sustained fresh feedback'))

    def check_command_path(self):
        recipients = {
            (endpoint.node_name, endpoint.node_namespace)
            for endpoint in self.get_subscriptions_info_by_topic(COMMAND_TOPIC)
        }
        if recipients != {('arm_command_guard', '/')}:
            raise RuntimeError(f'Expected only /arm_command_guard on {COMMAND_TOPIC}; got {recipients}')
        downstream = self.get_subscriptions_info_by_topic(LIMITED_TOPIC)
        if [(item.node_name, item.node_namespace) for item in downstream] != [('arm_controller', '/')]:
            raise RuntimeError(f'Expected one /arm_controller subscriber on {LIMITED_TOPIC}')
        if self.count_publishers(COMMAND_TOPIC) != 1:
            raise RuntimeError(f'Another publisher is using {COMMAND_TOPIC}; stop it before testing')

    def prepare(self, neutral, *, loaded=False):
        response = list_controllers(self, '/controller_manager', service_timeout=8.0, call_timeout=3.0)
        states = {controller.name: controller.state for controller in response.controller}
        for name in ('arm_controller', 'joint_state_broadcaster'):
            if states.get(name) != 'active':
                raise RuntimeError(f'{name} must be active; current state: {states.get(name, "missing")}')

        deadline = monotonic() + 5.0
        last_error = 'Waiting for /robot_description and /joint_states'
        while rclpy.ok() and monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.description is None or self.feedback_at is None:
                continue
            if monotonic() - self.feedback_at > FEEDBACK_TIMEOUT:
                last_error = '/joint_states is stale; check Gazebo pause and broadcaster'
                continue
            try:
                self.check_command_path()
            except RuntimeError as error:
                last_error = str(error)
                continue
            self.limits = read_limits(self.description, self.names)
            expected = dict(neutral, **dict.fromkeys(FOLLOWERS, neutral[FINGER]))
            if loaded:
                # Contact can stop the three fingers at different angles.
                for joint in (FINGER, *FOLLOWERS):
                    value = self.feedback.get(joint, math.nan)
                    low, high = self.limits[joint]
                    if not low <= value <= high:
                        raise RuntimeError(f'Invalid loaded feedback {joint}: {value}')
                    expected[joint] = value
            errors = self.feedback_errors(expected, START_TOLERANCE)
            if errors:
                raise RuntimeError('Start near the verified neutral pose with fingers open: ' + '; '.join(errors))
            return
        raise RuntimeError(last_error)

    def move(self, start, target):
        distance = max(abs(target[name] - start[name]) for name in self.names)
        steps = max(1, math.ceil(distance / MAX_STEP))
        for step in range(1, steps + 1):
            self.check_command_path()
            if monotonic() - self.feedback_at > FEEDBACK_TIMEOUT:
                raise RuntimeError('/joint_states became stale before command')
            intermediate = {
                name: start[name] + (target[name] - start[name]) * step / steps
                for name in self.names
            }
            data = self.command_data(intermediate)
            previous_count = self.feedback_count
            self.publisher.publish(Float64MultiArray(data=data))
            self.wait_target(intermediate, previous_count, 0.35 if step == steps else STEP_DWELL)

    def run_test(self):
        neutral = dict.fromkeys(self.names, 0.0)
        poses = [
            ('A: verify neutral pose', neutral),
            ('B: yaw J1 left', dict(neutral, base_joint=0.12)),
            ('C: lift at J2', dict(neutral, shoulder_joint=-0.12)),
            ('D: lift at J3', dict(neutral, elbow_joint=-0.12)),
            ('E: lift at J4', dict(neutral, wrist_joint=-0.12)),
            ('F: close fingers slowly', dict(neutral, finger_joint_1=0.15)),
            ('G: open fingers slowly', neutral),
            ('H: verify return to neutral', neutral),
        ]
        self.prepare(neutral)
        for _, target in poses:
            self.command_data(target)
        self.get_logger().info('Command order: ' + ', '.join(self.names))
        last = neutral
        for index, (label, target) in enumerate(poses):
            self.get_logger().info(label)
            return_between_axes = 1 <= index <= 4
            try:
                self.move(last, target)
                if return_between_axes:
                    self.move(target, neutral)
            except (RuntimeError, ValueError) as error:
                raise RuntimeError(f'{label}: {error}') from error
            last = neutral if return_between_axes else target
            self.get_logger().info(f'{label} passed')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        '--confirm-clear', action='store_true',
        help='Confirm Go2 is standing still, the arm is near neutral, and its surroundings are clear.',
    )
    args = parser.parse_args(rclpy.utilities.remove_ros_args()[1:])
    if not args.confirm_clear:
        parser.error('Inspect the Gazebo scene and stop Go2 before using --confirm-clear')

    node = None
    try:
        rclpy.init()
        node = ArmMotionTest(configured_joint_order())
        node.run_test()
        return 0
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        print('Test interrupted. No further position targets will be sent.', flush=True)
        return 130
    except (RuntimeError, ValueError, ServiceNotFoundError, OSError, KeyError, AttributeError,
            ElementTree.ParseError, yaml.YAMLError) as error:
        print(f'Arm test failed: {error}', flush=True)
        return 1
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
