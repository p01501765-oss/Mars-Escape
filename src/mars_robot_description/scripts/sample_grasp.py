#!/usr/bin/env python3
"""Pick and place the reference cylinder in the stationary Mars V4.1 Gazebo scene."""

import argparse
import math
import os
from pathlib import Path
import re
import subprocess
from tempfile import TemporaryDirectory
from time import monotonic, sleep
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
COURSE_BALL_RADIUS = .015
COURSE_TOOL_PITCH = 1.55
COURSE_BALL_GRIP = .15
ME332_GOAL = np.array([-6., -6.])
ME332_GOAL_RADIUS = .40
ME332_GOAL_SURFACE_Z = .021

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
    for attempt in range(3):
        try:
            return subprocess.check_output(
                ['gz', 'topic', '-e', '-t', '/world/default/pose/info', '-n', '1'],
                text=True, timeout=8, stderr=subprocess.STDOUT,
            )
        except (subprocess.CalledProcessError, subprocess.TimeoutExpired):
            if attempt == 2:
                raise
            sleep(.2)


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


class LivePose:
    """Read pose and contact geometry from one Gazebo frame without CLI polling."""

    TOPIC = '/world/default/pose/info'

    def __init__(self):
        from gz.msgs10.pose_v_pb2 import Pose_V
        from gz.transport13 import Node
        self.node = Node()
        self.latest = None
        self.node.subscribe(Pose_V, self.TOPIC, self.receive)

    def receive(self, message):
        self.latest = (monotonic(), {pose.name: pose for pose in message.pose})

    def read(self):
        deadline = monotonic() + 2.0
        while monotonic() < deadline:
            latest = self.latest
            if latest is not None and monotonic() - latest[0] < .35 and 'mars_escape' in latest[1]:
                return latest[1]
            sleep(.02)
        raise RuntimeError('No recent pose frame on Gazebo transport')

    @staticmethod
    def pose(scene, name):
        pose = scene[name]
        p, q = pose.position, pose.orientation
        return (np.array([p.x, p.y, p.z]),
                tf_transformations.quaternion_matrix([q.x, q.y, q.z, q.w])[:3, :3])

    def close(self):
        self.node.unsubscribe(self.TOPIC)


class SampleGrasp(arm.ArmMotionTest):
    def __init__(self):
        super().__init__(arm.configured_joint_order())
        self.stream = None
        self.last = np.zeros(4)
        self.unloaded_tolerance = .0025
        self.loaded_tolerance = .004

    def live_pose(self, name):
        if self.stream is None:
            self.stream = LivePose()
        return self.stream.pose(self.stream.read(), name)

    def destroy_node(self):
        if self.stream is not None:
            self.stream.close()
            self.stream = None
        return super().destroy_node()

    def wait(self, duration):
        deadline = monotonic() + duration
        while monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=.04)

    def move_checked(self, goal, finger, gripping=False):
        # Smoothstep profile, paced by fresh joint feedback. Only settle at
        # the endpoint, never dwell on an intermediate free-space sample.
        distance = max(abs(goal - self.last))
        # 100 Hz joint states, peak command rates 1.2/1.4 rad/s (URDF limit 1.5).
        steps = max(1, math.ceil(1.5 * distance / (.012 if gripping else .014)))
        for index in range(1, steps + 1):
            if index == 1 or index % 20 == 0:
                self.check_command_path()
            t = index / steps
            q = self.last + (goal - self.last) * (t*t*(3.-2.*t))
            target = dict(zip(JOINTS, q))
            target[arm.FINGER] = finger
            count = self.feedback_count
            if self.feedback_at is None or monotonic() - self.feedback_at > arm.FEEDBACK_TIMEOUT:
                self.wait(.05)
                if self.feedback_at is None or monotonic() - self.feedback_at > arm.FEEDBACK_TIMEOUT:
                    raise RuntimeError('Stale arm feedback')
                count = self.feedback_count
            self.publisher.publish(Float64MultiArray(data=self.command_data(target)))
            arm_target = {name: target[name] for name in JOINTS}
            if index < steps:
                deadline = monotonic() + arm.STEP_TIMEOUT
                while True:
                    rclpy.spin_once(self, timeout_sec=.04)
                    if monotonic() - self.feedback_at > arm.FEEDBACK_TIMEOUT or monotonic() > deadline:
                        raise RuntimeError('Arm tracking timeout')
                    if self.feedback_count > count and not self.feedback_errors(arm_target, .045):
                        break
            elif gripping:
                self.wait_loaded(arm_target, count)
            else:
                self.wait_target(target, count, .09, tolerance=self.unloaded_tolerance)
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
            errors = self.feedback_errors(arm_target, self.loaded_tolerance)
            fingers = [self.feedback.get(name, math.nan) for name in (arm.FINGER, *arm.FOLLOWERS)]
            if self.feedback_count > previous_count and not errors and all(map(math.isfinite, fingers)):
                if settled is None:
                    settled = self.feedback_at
                if self.feedback_at - settled >= .10:
                    return
            else:
                settled = None
        raise RuntimeError('Loaded motion did not settle: ' + ('; '.join(errors) or 'finger feedback missing'))

    def target_world(self, point, pitch, finger, gripping=False):
        base, world_from_base = self.live_pose('mars_escape')
        goal = solve(world_from_base.T @ (point - base), pitch)
        # The maze arrival may be several centimetres from the nominal origin.
        # Interpolate that correction while still rejecting gross pose errors.
        if max(abs(goal - self.last)) > .45:
            raise RuntimeError('Unexpected pose correction; check Go2 stance and restart the test')
        self.move_checked(goal, finger, gripping)

    def pick_course_ball(self, color, surface_z=0.):
        from target_detection import TargetDetector, point_on_sample_plane

        self.prepare(dict.fromkeys(self.names, 0.))
        self.unloaded_tolerance = .010
        self.loaded_tolerance = .010
        camera = TargetDetector(color)
        try:
            deadline = monotonic() + 10.
            while camera.result is None and monotonic() < deadline:
                rclpy.spin_once(camera, timeout_sec=.2)
            if camera.result is None:
                raise RuntimeError(f'Entrance camera did not detect a {color} ball')
            pixel = camera.result
        finally:
            camera.destroy_node()
        scene = snapshot()
        base, rotation = entity_pose(scene, 'mars_escape')
        ball_z = surface_z + COURSE_BALL_RADIUS
        local = np.array(point_on_sample_plane(*pixel, base[2], ball_z, -.40))
        point = base + rotation @ local
        point[2] = ball_z
        name = f'me332_stair_marker_{color}'
        initial, _ = entity_pose(scene, name)
        if np.linalg.norm(initial[:2] - point[:2]) > .020 or abs(initial[2] - ball_z) > .010:
            raise RuntimeError(f'Camera projection does not match the selected ball: {point}')

        pitch = COURSE_TOOL_PITCH
        hover = point.copy()
        hover[2] += .075
        try:
            goal = solve(rotation.T @ (hover - base), pitch)
            solve(rotation.T @ (point - base), pitch)
        except ValueError as error:
            raise RuntimeError('Ball is outside of the tool workspace from this stance') from error
        self.get_logger().info(f'Vision target {color}: {point.round(3).tolist()}')
        # Raise and shorten the arm before rotating near the maze wall.
        self.move_checked(np.array([0., -1.0, -.25, .15]), OPEN)
        self.move_checked(np.array([goal[0], -1.0, -.25, .15]), OPEN)
        self.get_logger().info('Arm turned above the base; bending elbow before lowering')
        self.move_checked(np.array([goal[0], -1.0, 1.50, .20]), OPEN)
        self.move_checked(goal, OPEN)
        self.get_logger().info('Hover reached; lowering toward the detected ball')
        for z in np.linspace(hover[2], point[2], 14)[1:]:
            self.target_world(np.array([*point[:2], z]), pitch, OPEN)
        # Near the floor the finger contacts can deflect the first lift command.
        self.loaded_tolerance = .020
        for finger in np.linspace(.025, COURSE_BALL_GRIP, 7):
            self.move_checked(self.last, finger, True)
        for height in np.linspace(.005, .065, 13):
            if height >= .025:
                self.loaded_tolerance = .010
            self.target_world(point + [0., 0., height], pitch, COURSE_BALL_GRIP, True)
        self.wait(2.)
        raised, _ = entity_pose(snapshot(), name)
        lift = raised[2] - initial[2]
        if lift < .04:
            raise RuntimeError(f'Physical lift not confirmed: {color} moved up {lift:.3f} m')
        self.get_logger().info(f'PHYSICAL PICK PASS: {color} lifted {lift:.3f} m after 2 s')

    def place_course_ball_at_goal(self, color, *, resume=True, move_across_goal=False):
        name = f'me332_stair_marker_{color}'
        scene = snapshot()
        base, rotation = entity_pose(scene, 'mars_escape')
        if (np.linalg.norm(base[:2] - ME332_GOAL) > .25 or not .21 < base[2] < .34
                or rotation[0, 0] > -.95 or rotation[2, 2] < .98):
            raise RuntimeError('Placement needs a level robot facing west near the ME332 goal')
        held, _ = entity_pose(scene, name)
        wrist, wrist_rotation = entity_pose(scene, 'wrist_link')
        pad = base + rotation @ (wrist + wrist_rotation[:, 0] * WRIST_TO_PAD)
        if held[2] < .045 or np.linalg.norm(held - pad) > .035:
            raise RuntimeError(f'{color} ball is not held at the gripper: ball {held}, pad {pad}')

        if resume:
            deadline = monotonic() + 10.0
            while not all(j in self.feedback for j in self.names):
                if monotonic() >= deadline:
                    missing = [j for j in self.names if j not in self.feedback]
                    raise RuntimeError(f'Missing arm joint feedback before placement: {missing}')
                rclpy.spin_once(self, timeout_sec=.05)
            measured = {name: self.feedback[name] for name in self.names}
            self.prepare(measured, loaded=True)
            self.last = np.array([self.feedback[joint] for joint in JOINTS])
        self.unloaded_tolerance = .010
        # Release is verified by the ball pose, with a little allowance for
        # contact and joint deflection during the slow downward motion.
        self.loaded_tolerance = .020
        # If the arm is already over the goal area, lower directly. This avoids
        # an unnecessary horizontal move while carrying a round sample.
        target = (held.copy() if not move_across_goal and np.linalg.norm(held[:2] - ME332_GOAL) <= .36
                  else base + rotation @ [.17, -.24, 0.])
        settled_z = ME332_GOAL_SURFACE_Z + COURSE_BALL_RADIUS
        target[2] = settled_z + .0005
        if np.linalg.norm(target[:2] - ME332_GOAL) > ME332_GOAL_RADIUS - .035:
            raise RuntimeError(f'Placement point is outside the ME332 goal region: {target}')
        pitch = COURSE_TOOL_PITCH
        # A sphere can ride above the nominal finger-pad center. Measure that
        # offset while holding it and allow a short, bounded release to the floor.
        tool_target = target - (held - pad)
        tool_target[2] = max(ME332_GOAL_SURFACE_Z + .012, tool_target[2])
        hover = np.array([*tool_target[:2], max(pad[2], .075)])
        # Validate reach before moving a held sample.
        solve(rotation.T @ (hover - base), pitch)
        solve(rotation.T @ (tool_target - base), pitch)
        self.get_logger().info(f'GOAL PLACE: lowering {color} ball toward {target.round(3).tolist()}')
        if np.linalg.norm(hover - pad) > .005:
            for point in np.linspace(pad, hover, 10)[1:]:
                self.target_world(point, pitch, COURSE_BALL_GRIP, True)
        for z in np.linspace(hover[2], tool_target[2], 15)[1:]:
            self.target_world(np.array([*tool_target[:2], z]), pitch, COURSE_BALL_GRIP, True)
            ball, _ = self.live_pose(name)
            if ball[2] <= settled_z + .001:
                break
        ball, _ = entity_pose(snapshot(), name)
        if ball[2] > settled_z + .025 or np.linalg.norm(ball[:2] - target[:2]) > .035:
            raise RuntimeError(f'Ball did not reach the goal marker before release: {ball}')
        self.get_logger().info(f'GOAL RELEASE: ball bottom {(ball[2] - settled_z):.3f} m above marker')
        for finger in np.linspace(COURSE_BALL_GRIP, OPEN, 24)[1:]:
            self.move_checked(self.last, finger, True)
            self.wait(.08)
        self.wait(.4)
        released, _ = entity_pose(snapshot(), name)
        scene = snapshot()
        current_wrist, current_wrist_rotation = entity_pose(scene, 'wrist_link')
        current_pad = base + rotation @ (current_wrist + current_wrist_rotation[:, 0] * WRIST_TO_PAD)
        for z in np.linspace(current_pad[2], hover[2], 12)[1:]:
            self.target_world(np.array([*tool_target[:2], z]), pitch, OPEN)
        self.wait(2.)
        final, _ = entity_pose(snapshot(), name)
        drift = float(np.linalg.norm(final - released))
        error = float(np.linalg.norm(final[:2] - target[:2]))
        if abs(final[2] - settled_z) > .008 or drift > .015 or error > .035:
            raise RuntimeError(f'Goal placement did not settle: {final}, drift {drift:.3f} m')
        self.get_logger().info(
            f'GOAL PLACE PASS: {color} at {final.round(3).tolist()}, '
            f'placement error {error:.3f} m, post-release drift {drift:.3f} m')

    def run(self, *, use_existing_sample=False):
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

        exists = f'name: "{SAMPLE}"' in snapshot()
        if use_existing_sample:
            if not exists:
                raise RuntimeError('Reference sample is missing from the Gazebo scene')
        else:
            if exists:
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

        self.get_logger().info('Lower the held sample to its original position')
        for height in np.linspace(LIFT_HEIGHT, 0.0, 11)[1:]:
            self.target_world(np.array([*initial[:2], GRIP_HEIGHT + height]), pitch, GRIP, True)
            landed, _ = entity_pose(snapshot(), SAMPLE)
            if landed[2] <= initial[2] + .004:
                break
        self.wait(.5)
        landed, _ = entity_pose(snapshot(), SAMPLE)
        if abs(landed[2] - initial[2]) > .012 or np.linalg.norm(landed[:2] - initial[:2]) > .018:
            raise RuntimeError(f'Sample did not return to the ground target: initial {initial}, now {landed}')

        self.get_logger().info('Open the gripper, verify placement, and retract')
        for finger in np.linspace(GRIP, OPEN, 7)[1:]:
            # Ground contact can move the fingers past an intermediate release target.
            self.move_checked(self.last, finger, True)
        self.wait(2.0)
        finger_errors = self.feedback_errors(
            {name: OPEN for name in (arm.FINGER, *arm.FOLLOWERS)}, .025
        )
        if finger_errors:
            raise RuntimeError('Gripper did not open after release: ' + '; '.join(finger_errors))
        placed, _ = entity_pose(snapshot(), SAMPLE)
        place_error = float(np.linalg.norm(placed[:2] - initial[:2]))
        height_error = float(abs(placed[2] - initial[2]))
        if height_error > .012 or place_error > .018:
            raise RuntimeError(
                f'Sample moved after release: height error {height_error:.3f} m, '
                f'horizontal error {place_error:.3f} m'
            )
        for z in np.linspace(GRIP_HEIGHT, .115, 10)[1:]:
            self.target_world(np.array([*initial[:2], z]), pitch, OPEN)
        self.move_checked(solve(hover, pitch), OPEN)
        self.move_checked(np.array([NOMINAL[0], 0., 0., 0.]), OPEN)
        self.move_checked(np.zeros(4), OPEN)
        self.get_logger().info(
            f'PASS: sample placed and arm retracted; height error {height_error:.3f} m, '
            f'horizontal error {place_error:.3f} m'
        )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--confirm-clear', action='store_true', help='Confirm a clear, stationary Gazebo scene')
    parser.add_argument('--use-existing-sample', action='store_true',
                        help='Use the reference cylinder already present in Gazebo')
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--course-color', choices=('red', 'green', 'blue'),
                        help='Physically lift the selected bonus course ball')
    mode.add_argument('--place-at-goal', choices=('red', 'green', 'blue'),
                      help='Release the held bonus ball at the official goal')
    parser.add_argument('--place-after-pick-at-goal', action='store_true',
                        help='Run an isolated pick and release cycle at the goal')
    parser.add_argument('--ball-surface-z', type=float, default=0.0,
                        help='Known support height in meters for a course ball')
    args = parser.parse_args(rclpy.utilities.remove_ros_args()[1:])
    if not args.confirm_clear or not os.environ.get('GZ_PARTITION'):
        parser.error('Confirm the scene and set GZ_PARTITION from the simulation launch log')
    if args.place_after_pick_at_goal and not args.course_color:
        parser.error('--place-after-pick-at-goal requires --course-color')
    if not 0. <= args.ball_surface_z <= .10 or (args.ball_surface_z and not args.course_color):
        parser.error('--ball-surface-z requires a course-color and a support height of 0 to 0.10 m')
    node = None
    try:
        rclpy.init()
        node = SampleGrasp()
        if args.place_at_goal:
            node.place_course_ball_at_goal(args.place_at_goal)
        elif args.course_color:
            node.pick_course_ball(args.course_color, args.ball_surface_z)
            if args.place_after_pick_at_goal:
                node.place_course_ball_at_goal(args.course_color, resume=False,
                                              move_across_goal=args.ball_surface_z > 0)
        else:
            node.run(use_existing_sample=args.use_existing_sample)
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
