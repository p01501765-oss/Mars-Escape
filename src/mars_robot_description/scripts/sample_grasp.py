#!/usr/bin/env python3
"""Lift the reference cylinder in the stationary Mars V4.1 Gazebo scene."""

import argparse
import math
import os
from pathlib import Path
import re
import subprocess
from tempfile import TemporaryDirectory
from time import monotonic
from xml.etree import ElementTree

import numpy as np
import rclpy
import tf_transformations
from std_msgs.msg import Float64MultiArray

import arm_motion_test as arm

SAMPLE = 'mars_grasp_sample'
XY = np.array([0.111054166, 0.254047277])
WRIST_TO_PAD = 0.1605
OPEN = 0.005
GRIP = 0.15
GRIP_HEIGHT = 0.043
LIFT_HEIGHT = 0.080
NOMINAL = np.array([1.03436369, 0.20915823, 0.98962083, 0.36959677])
JOINTS = tuple(name for name in arm.AXES if name != arm.FINGER)

CYLINDER = '''<sdf version="1.9"><model name="mars_grasp_sample">
  <link name="cylinder">
    <inertial><mass>0.015</mass><inertia><ixx>0.00000442</ixx>
      <iyy>0.00000442</iyy><izz>0.00000127</izz></inertia></inertial>
    <collision name="body"><geometry><cylinder><radius>0.013</radius>
      <length>0.055</length></cylinder></geometry></collision>
    <visual name="orange"><geometry><cylinder><radius>0.013</radius>
      <length>0.055</length></cylinder></geometry>
      <material><ambient>1 0.18 0.025 1</ambient><diffuse>1 0.21 0.03 1</diffuse></material>
    </visual>
  </link>
</model></sdf>'''


def snapshot():
    return subprocess.check_output(
        ['gz', 'topic', '-e', '-t', '/world/default/pose/info', '-n', '1'],
        text=True, timeout=8, stderr=subprocess.STDOUT,
    )


def entity_pose(message, name):
    token = f'name: "{name}"'
    if token not in message:
        raise RuntimeError(f'Gazebo pose missing for {name}; check GZ_PARTITION and simulation')
    body = message.split(token, 1)[1].split('\npose {', 1)[0]
    xyz, quat = body.split('orientation', 1)

    def read_field(text, key, default=0.0):
        field = re.search(rf'\b{key}: ([+\-0-9.eE]+)', text)
        return float(field[1]) if field else default

    return (
        np.array([read_field(xyz, key) for key in 'xyz']),
        tf_transformations.quaternion_matrix(
            [read_field(quat, key, float(key == 'w')) for key in 'xyzw']
        )[:3, :3],
    )


def spawn_sample():
    with TemporaryDirectory(prefix='mars-grasp-') as directory:
        path = Path(directory) / 'sample.sdf'
        path.write_text(CYLINDER)
        subprocess.run(
            ['ros2', 'run', 'ros_gz_sim', 'create', '-world', 'default',
             '-file', str(path), '-name', SAMPLE, '-x', str(XY[0]), '-y', str(XY[1]), '-z', '0.028'],
            check=True, timeout=15,
        )


def solve(local_point, pitch):
    x, y, height = local_point - [-.04, 0., .1975]
    yaw = math.atan2(y, x)
    radius = math.hypot(x, y) - WRIST_TO_PAD * math.cos(pitch)
    down = -height - WRIST_TO_PAD * math.sin(pitch)
    length = .22
    elbow = math.acos((radius**2 + down**2) / (2 * length**2) - 1)
    shoulder = math.atan2(down, radius) - elbow / 2
    return np.array([yaw, shoulder, elbow, pitch - shoulder - elbow])


class SampleGrasp(arm.ArmMotionTest):
    def __init__(self):
        super().__init__(arm.configured_joint_order())
        self.last = np.zeros(4)

    def wait(self, duration):
        deadline = monotonic() + duration
        while monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=.04)

    def move_checked(self, goal, finger, gripping=False):
        delta = max(abs(goal - self.last))
        for q in np.linspace(self.last, goal, max(2, math.ceil(delta / .018) + 1))[1:]:
            self.check_command_path()
            target = dict(zip(JOINTS, q))
            target[arm.FINGER] = finger
            # Get a new sample after Gazebo queries, which run in wall time.
            self.wait(.06)
            count = self.feedback_count
            if monotonic() - self.feedback_at > arm.FEEDBACK_TIMEOUT:
                raise RuntimeError('/joint_states is stale before grasp command')
            self.publisher.publish(Float64MultiArray(data=self.command_data(target)))
            if gripping:
                arm_target = {name: target[name] for name in JOINTS}
                self.wait_loaded(arm_target, count)
            else:
                self.wait_target(target, count, .13, tolerance=.0025)
        self.last = np.array(goal)

    def wait_loaded(self, arm_target, previous_count):
        # Contact can stop a finger before its free-space target. The arm must still settle.
        deadline = monotonic() + arm.STEP_TIMEOUT
        settled = None
        errors = []
        while monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=.04)
            if monotonic() - self.feedback_at > arm.FEEDBACK_TIMEOUT:
                raise RuntimeError('/joint_states stopped during loaded motion')
            errors = self.feedback_errors(arm_target, .004)
            fingers = [self.feedback.get(name, math.nan) for name in (arm.FINGER, *arm.FOLLOWERS)]
            if self.feedback_count > previous_count and not errors and all(map(math.isfinite, fingers)):
                if settled is None:
                    settled = self.feedback_at
                if self.feedback_at - settled >= .15:
                    return
            else:
                settled = None
        raise RuntimeError('Loaded motion did not settle: ' + ('; '.join(errors) or 'finger feedback missing'))

    def target_world(self, point, pitch, finger, gripping=False):
        base, world_from_base = entity_pose(snapshot(), 'mars_escape')
        goal = solve(world_from_base.T @ (point - base), pitch)
        if max(abs(goal - self.last)) > .25:
            raise RuntimeError('Unexpected pose correction; check Go2 stance and restart the test')
        self.move_checked(goal, finger, gripping)

    def run(self):
        self.prepare(dict.fromkeys(self.names, 0.))
        model = ElementTree.fromstring(self.description)
        for name, expected in {
            'mars_arm_mount_joint': (-.04, 0, .0575),
            'base_joint': (0, 0, .045),
            'shoulder_joint': (0, 0, .095),
            'elbow_joint': (.22, 0, 0),
            'wrist_joint': (.22, 0, 0),
            'gripper_mount_joint': (.08, 0, 0),
        }.items():
            values = np.fromstring(model.find(f"./joint[@name='{name}']/origin").get('xyz'), sep=' ')
            if not np.allclose(values, expected):
                raise RuntimeError(f'{name} differs from the screened V4.1 grasp geometry')

        if f'name: "{SAMPLE}"' in snapshot():
            raise RuntimeError('A sample already exists; use a fresh simulation for repeatable results')
        spawn_sample()
        self.wait(.6)
        initial, _ = entity_pose(snapshot(), SAMPLE)
        pitch = sum(NOMINAL[1:])
        hover = np.array([math.cos(NOMINAL[0]), math.sin(NOMINAL[0]), 0.])
        shoulder, elbow = NOMINAL[1:3]
        radial = .22 * (math.cos(shoulder) + math.cos(shoulder + elbow)) + WRIST_TO_PAD * math.cos(pitch)
        hover *= radial
        hover += [-.04, 0., .1975]
        hover[2] -= .22 * (math.sin(shoulder) + math.sin(shoulder + elbow)) + WRIST_TO_PAD * math.sin(pitch)
        hover[2] += .08

        self.get_logger().info('Turn at full height, then move to the screened hover pose')
        self.move_checked(np.array([NOMINAL[0], 0., 0., 0.]), OPEN)
        self.move_checked(solve(hover, pitch), OPEN)
        self.get_logger().info('Align to the sample in Gazebo world coordinates and descend')
        for z in np.linspace(.115, GRIP_HEIGHT, 10):
            self.target_world(np.array([*initial[:2], z]), pitch, OPEN)

        scene = snapshot()
        sample, _ = entity_pose(scene, SAMPLE)
        base, base_rot = entity_pose(scene, 'mars_escape')
        wrist, wrist_rot = entity_pose(scene, 'wrist_link')
        pad = base + base_rot @ (wrist + wrist_rot[:, 0] * WRIST_TO_PAD)
        if np.linalg.norm(initial - sample) > .004 or np.linalg.norm(pad[:2] - sample[:2]) > .004:
            raise RuntimeError(f'Sample shifted or gripper is off-centre: sample {sample}, pad {pad}')

        self.get_logger().info('Close the three fingers and lift without attaching the sample')
        for finger in np.linspace(.025, GRIP, 6):
            self.move_checked(self.last, finger, True)

        for height in np.linspace(.008, LIFT_HEIGHT, 10):
            self.target_world(np.array([*initial[:2], GRIP_HEIGHT + height]), pitch, GRIP, True)
        self.wait(2.0)
        raised, _ = entity_pose(snapshot(), SAMPLE)
        lift = raised[2] - initial[2]
        offset = float(np.linalg.norm(raised[:2] - initial[:2]))
        if lift < .05 or offset > .018:
            raise RuntimeError(f'Sample failed the hold test: lift {lift:.3f} m, horizontal drift {offset:.3f} m')
        self.get_logger().info(
            f'PASS: sample held {lift:.3f} m above its initial height after 2 s '
            f'(horizontal drift {offset:.3f} m)'
        )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--confirm-clear', action='store_true', help='Confirm a clear, stationary Gazebo scene')
    args = parser.parse_args(rclpy.utilities.remove_ros_args()[1:])
    if not args.confirm_clear or not os.environ.get('GZ_PARTITION'):
        parser.error('Confirm the scene and set GZ_PARTITION from the simulation launch log')
    node = None
    try:
        rclpy.init()
        node = SampleGrasp()
        node.run()
        return 0
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        return 130
    except (RuntimeError, ValueError, OSError, arm.ServiceNotFoundError, subprocess.SubprocessError) as error:
        print(f'Grasp test stopped: {error}', flush=True)
        return 1
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
