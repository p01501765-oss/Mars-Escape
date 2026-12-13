#!/usr/bin/env python3
"""Drive the simulated Go2 over three 10 cm steps up and down."""

import argparse
import csv
import math
import os
import threading
from time import monotonic, sleep

from geometry_msgs.msg import Twist
from std_msgs.msg import Float64MultiArray, String
from std_srvs.srv import SetBool
import rclpy
from quadx_msgs.msg import RobotFootContact, RobotModeCommand
import numpy as np

from sample_grasp import LivePose, JOINTS, SampleGrasp, entity_pose, snapshot

ARM_STOW = np.array([0., -1.0, -1.95, 1.25])


def stow_arm():
    arm = SampleGrasp()
    try:
        arm.prepare(dict.fromkeys(arm.names, 0.))
        arm.last = np.array([arm.feedback[name] for name in JOINTS])
        arm.move_checked(ARM_STOW, .005)
        arm.get_logger().info('ARM STOW: folded posture confirmed by joint feedback')
    finally:
        arm.destroy_node()


def official_foot_positions(scene, base, rotation, lookup=entity_pose):
    """Return the bottom of each foot sphere in the stair frame."""
    points = []
    for leg in ('rf', 'lf', 'rh', 'lh'):
        knee, lower_rotation = lookup(scene, f'{leg}_lower_leg_link')
        local_foot = knee + lower_rotation @ [0., 0., -.213]
        x, y, z = base + rotation @ local_foot
        points.append((-1.35 - x, -3.76 - y, z - .02))
    return np.array(points)


def official_foot_clearance(points):
    clearance = []
    for course_x, y, z in points:
        surface = 0.
        if 0 <= course_x < 2.10 and abs(y) < .425:
            index = int(np.searchsorted((.32, .64, 1.46, 1.78), course_x, side='right'))
            surface = (.10, .20, .30, .20, .10)[index]
        clearance.append(float(z - surface))
    return clearance


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--confirm-course', action='store_true')
    parser.add_argument('--me332', action='store_true', help='Use the official maze stair section')
    parser.add_argument('--carry', choices=('red', 'green', 'blue'),
                        help='Verify the folded, loaded arm and preserve its grip during handoff')
    parser.add_argument('--descent-only', action='store_true', help='Start on the official plateau')
    parser.add_argument('--handoff', action='store_true', help='Switch between Nav2 and the official stair controller')
    parser.add_argument('--csv', default='')
    parser.add_argument('--feet-csv', default='', help='Record official stair foot positions and clearance')
    parser.add_argument('--live-pose', action='store_true',
                        help='Use Gazebo Transport 13 Python bindings for continuous feedback')
    parser.add_argument('--timeout', type=float, default=900)
    parser.add_argument('--speed', type=float, default=.25,
                        help='Normalized forward speed sent on /cmd_vel (0 < speed <= 1)')
    parser.add_argument('--course-correction', action='store_true',
                        help='Correct lateral drift using measured Gazebo pose')
    parser.add_argument('--gait', choices=('TROT', 'CRAWL'), default='TROT')
    args = parser.parse_args(rclpy.utilities.remove_ros_args()[1:])
    if not 0 < args.speed <= 1:
        parser.error('--speed must be in (0, 1]')
    if not args.confirm_course or not os.environ.get('GZ_PARTITION'):
        parser.error('Confirm the stair world and set its GZ_PARTITION')
    scene = snapshot()
    entities = (
        ('me332_stair_1', 'me332_stair_5', 'me332_stair_marker_red',
         'me332_stair_marker_green', 'me332_stair_marker_blue') if args.me332 else
        ('stair_tread_1', 'stair_tread_6', 'pre_stair_red_ball',
         'pre_stair_green_ball', 'pre_stair_blue_ball')
    )
    for name in entities:
        if f'name: "{name}"' not in scene:
            parser.error(f'Missing course entity: {name}')
    start, start_rotation = entity_pose(scene, 'mars_escape')
    if args.carry and not (args.handoff and args.live_pose and args.me332):
        parser.error('--carry requires --handoff --live-pose --me332')
    if args.descent_only and not args.me332:
        parser.error('--descent-only requires --me332')
    if args.live_pose and not args.me332:
        parser.error('--live-pose requires --me332')
    if args.handoff and (not args.me332 or args.descent_only):
        parser.error('--handoff requires the official course entrance')
    expected_x, expected_y = (-.85, -3.76) if args.me332 else (-1.2, 0.)
    if args.descent_only:
        expected_x = -2.32
    if abs(start[0] - expected_x) > .15 or abs(start[1] - expected_y) > .1:
        parser.error(f'Expected robot start near ({expected_x}, {expected_y}), got {start}')
    if args.me332 and start_rotation[0, 0] > -.98:
        parser.error('The official stair run must start facing west')

    rclpy.init()
    if args.me332:
        try:
            if args.carry:
                arm = SampleGrasp()
                try:
                    deadline = monotonic() + 8.
                    while not all(j in arm.feedback for j in JOINTS) and monotonic() < deadline:
                        arm.wait(.15)
                    angles = np.array([arm.feedback[name] for name in JOINTS])
                    if np.max(np.abs(angles - ARM_STOW)) > .025:
                        raise RuntimeError(f'Loaded arm is not stowed: {angles}')
                finally:
                    arm.destroy_node()
            else:
                stow_arm()
        except (RuntimeError, KeyError) as error:
            print(f'Arm stow failed: {error}', flush=True)
            rclpy.try_shutdown()
            return 1
    node = rclpy.create_node('mars_stair_demo')
    faults = []
    node.create_subscription(String, '/stair/fault', lambda msg: faults.append(msg.data), 1)
    command_topic = '/stair/cmd_vel' if args.me332 else '/cmd_vel'
    publisher = node.create_publisher(Twist, command_topic, 10)
    pose_publisher = node.create_publisher(Twist, '/stair/base_pose', 10)
    geometric_contacts = node.create_publisher(RobotFootContact, '/stair/geometric_contacts', 10)
    foot_clearance = node.create_publisher(Float64MultiArray, '/stair/foot_clearance', 10)
    foot_positions = node.create_publisher(Float64MultiArray, '/stair/feet', 10)
    mode_publisher = node.create_publisher(RobotModeCommand, '/robot_mode', 10)
    if args.gait == 'CRAWL':
        mode = RobotModeCommand()
        mode.robot_id = 1
        mode.mode = 'CRAWL'
        mode_publisher.publish(mode)
        sleep(.3)
    def handoff(active):
        client = node.create_client(SetBool, '/stair/active')
        try:
            if not client.wait_for_service(timeout_sec=3.0):
                raise RuntimeError('Stair handoff service unavailable')
            pose = Twist()
            position, _ = entity_pose(snapshot(), 'mars_escape')
            pose.linear.x, pose.linear.y, pose.linear.z = map(float, position)
            for _ in range(4):
                pose_publisher.publish(pose)
                sleep(.05)
            result = client.call_async(SetBool.Request(data=active))
            rclpy.spin_until_future_complete(node, result, timeout_sec=3.0)
            if not result.done() or not result.result().success:
                message = result.result().message if result.done() else 'service timed out'
                raise RuntimeError(f'Stair handoff rejected: {message}')
            node.get_logger().info(result.result().message)
        finally:
            node.destroy_client(client)

    if args.handoff:
        try:
            handoff(True)
        except RuntimeError as error:
            print(error, flush=True)
            node.destroy_node()
            rclpy.try_shutdown()
            return 1
    node.get_logger().info(f'Starting stair traversal using {command_topic}')
    stop = threading.Event()
    last_sample = [monotonic()]
    lane_error = [0.0, 0.0]

    def send_velocity():
        while not stop.is_set() and rclpy.ok():
            command = Twist()
            if monotonic() - last_sample[0] < 3:
                command.linear.x = args.speed
                if args.course_correction:
                    y, yaw = lane_error
                    command.linear.y = max(-.35, min(.35, -2.0 * y))
                    command.angular.z = max(-.4, min(.4, -1.5 * y - .8 * yaw))
            publisher.publish(command)
            stop.wait(.1)
        for _ in range(8):
            if not rclpy.ok():
                break
            publisher.publish(Twist())
            sleep(.1)

    thread = threading.Thread(target=send_velocity, daemon=True)
    thread.start()
    records = []
    foot_records = []
    highest = start[2]
    max_descent_roll = 0.
    stage = 0
    last_progress = (monotonic(), -1.35 - start[0] if args.me332 else start[0])
    deadline = monotonic() + args.timeout
    thresholds = [(0.15, 'UP 1'), (.65, 'UP 2'), (1.15, 'UP 3'),
                  (2.15, 'TOP'), (2.8, 'DOWN 1'), (3.3, 'DOWN 2'),
                  (3.85, 'DOWN 3')]
    if args.me332:
        thresholds = [(.12, 'UP 1'), (.44, 'UP 2'), (.76, 'UP 3'),
                      (1.15, 'TOP'), (1.62, 'DOWN 1'), (1.94, 'DOWN 2'),
                      (2.42, 'DOWN 3')]
    if args.descent_only:
        thresholds = thresholds[-3:]
    stream = None
    try:
        if args.live_pose:
            try:
                stream = LivePose()
            except ImportError as error:
                raise RuntimeError('Gazebo Transport 13 Python bindings are required for --live-pose') from error
        read_pose = stream.read if stream else snapshot
        lookup = stream.pose if stream else entity_pose
        while monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.)
            if faults:
                raise RuntimeError(f'Controller stopped: {faults[0]}')
            scene = read_pose()
            position, rotation = lookup(scene, 'mars_escape')
            if args.carry:
                from sample_grasp import WRIST_TO_PAD
                wrist, axes = lookup(scene, 'wrist_link')
                ball, _ = lookup(scene, 'me332_stair_marker_' + args.carry)
                pad = position + rotation @ (wrist + axes[:, 0] * WRIST_TO_PAD)
                if np.linalg.norm(ball - pad) > .035 or ball[2] < .04:
                    raise RuntimeError('Carried ball left the gripper')
            last_sample[0] = monotonic()
            x, y, z = map(float, position)
            base_pose = Twist()
            base_pose.linear.x, base_pose.linear.y, base_pose.linear.z = x, y, z
            roll = math.atan2(rotation[2, 1], rotation[2, 2])
            pitch = math.atan2(-rotation[2, 0], math.hypot(rotation[2, 1], rotation[2, 2]))
            yaw = math.atan2(rotation[1, 0], rotation[0, 0])
            base_pose.angular.x = roll
            base_pose.angular.y = pitch
            base_pose.angular.z = (math.atan2(-rotation[1, 0], -rotation[0, 0]) if args.me332 else yaw)
            pose_publisher.publish(base_pose)
            if args.me332:
                feet = official_foot_positions(scene, position, rotation, lookup)
                clearance = official_foot_clearance(feet)
                geometric_contacts.publish(RobotFootContact(contacts=[abs(z) <= .004 for z in clearance]))
                foot_clearance.publish(Float64MultiArray(data=clearance))
                foot_positions.publish(Float64MultiArray(data=feet.ravel().tolist()))
                if args.feet_csv:
                    foot_records.append((len(records), *feet.ravel()))
            records.append((x, y, z, roll, pitch))
            if args.me332:
                x, y = -1.35 - x, -3.76 - y
                yaw = math.atan2(-rotation[1, 0], -rotation[0, 0])
                if x >= .96:
                    max_descent_roll = max(max_descent_roll, abs(roll))
            lane_error[:] = [y, yaw]
            highest = max(highest, z)
            if abs(y) > .45 or abs(roll) > .85 or abs(pitch) > .85:
                raise RuntimeError(f'Robot left safe corridor or tipped: {(x, y, z, roll, pitch)}')
            while stage < len(thresholds) and x >= thresholds[stage][0]:
                node.get_logger().info(f'{thresholds[stage][1]}: x={x:.3f}, base z={z:.3f}')
                stage += 1
            if x - last_progress[1] > .08:
                last_progress = (monotonic(), x)
            elif monotonic() - last_progress[0] > 60:
                raise RuntimeError(f'Robot stuck near x={x:.3f}, base z={z:.3f}')
            grounded = not args.me332 or (z < .30 and np.all(feet[:, 0] > 2.12) and np.max(np.abs(feet[:, 2])) < .006)
            if args.handoff and grounded:
                # Four feet can momentarily touch while still compressed after
                # the last rear drop. Require a front recovery step before trot.
                grounded = (z < .275 and feet[:2, 0].max() - feet[2:, 0].max() > .24
                            and abs(roll) < .10 and abs(pitch) < .10)
            if x >= thresholds[-1][0] and grounded:
                if not args.descent_only and highest < start[2] + .22:
                    raise RuntimeError(f'Robot never reached the top: highest z={highest:.3f}')
                expected_ground_z = start[2] - (.30 if args.descent_only else 0.)
                if abs(z - expected_ground_z) > .08:
                    raise RuntimeError(f'Robot did not descend: final z={z:.3f}')
                if args.me332 and max_descent_roll > .25:
                    raise RuntimeError(f'Descent roll exceeded 0.25 rad: {max_descent_roll:.3f}')
                if args.handoff:
                    stop.set()
                    thread.join(timeout=3)
                    handoff(False)
                node.get_logger().info(
                    f'STAIR PASS: {"3 down" if args.descent_only else "3 up and 3 down"}; '
                    f'start z={start[2]:.3f}, peak z={highest:.3f}, '
                    f'finish x={x:.3f}, z={z:.3f}, descent max |roll|={max_descent_roll:.3f}'
                )
                return 0
            sleep(.035 if stream else .2)
        raise RuntimeError(f'Stair traversal timed out near x={records[-1][0]:.3f}')
    except (RuntimeError, KeyboardInterrupt) as error:
        print(f'Stair test failed: {error}', flush=True)
        return 1
    finally:
        stop.set()
        thread.join(timeout=3)
        if stream:
            stream.close()
        node.destroy_node()
        rclpy.try_shutdown()
        if args.csv:
            with open(args.csv, 'w', newline='') as file:
                writer = csv.writer(file)
                writer.writerow(('x', 'y', 'z', 'roll', 'pitch'))
                writer.writerows(records)
        if args.feet_csv and args.me332:
            with open(args.feet_csv, 'w', newline='') as file:
                writer = csv.writer(file)
                writer.writerow(('sample', *(f'{leg}_{axis}' for leg in ('rf', 'lf', 'rh', 'lh')
                                             for axis in 'xyz')))
                writer.writerows(foot_records)


if __name__ == '__main__':
    raise SystemExit(main())
