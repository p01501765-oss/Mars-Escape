#!/usr/bin/env python3
"""Closed-loop bonus mission in the ME332 Gazebo simulation."""
import argparse
import csv
import math
import os
from pathlib import Path
import subprocess
import sys
from time import monotonic, sleep

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from run_stair_demo import LivePose, ARM_STOW
from sample_grasp import SampleGrasp, COURSE_BALL_GRIP, JOINTS, WRIST_TO_PAD

PICK_X = {'blue': -.85, 'green': -.98, 'red': -1.11}


def align(stream, node, x, y, yaw=math.pi, tolerance=.006, limit=45, load=None):
    pub = node.create_publisher(Twist, '/cmd_vel', 1)
    deadline = monotonic() + limit
    stable = None
    try:
        sleep(.5)
        while monotonic() < deadline:
            if load:
                check_ball(stream, *load)
            base, rot = stream.pose(stream.read(), 'mars_escape')
            dx, dy = rot[:2, :2].T @ ([x, y] - base[:2])
            error = yaw - math.atan2(rot[1, 0], rot[0, 0])
            angle = math.atan2(math.sin(error), math.cos(error))
            if math.hypot(dx, dy) > .50 or rot[2, 2] < .95:
                raise RuntimeError(f'Outside alignment range: {base}')
            cmd = Twist()
            if abs(angle) < .018 and math.hypot(dx, dy) < tolerance:
                stable = stable or monotonic()
                if monotonic() - stable > .65:
                    print('ALIGNED', base.round(4), round(angle, 4), flush=True)
                    return
            else:
                stable = None
                cmd.linear.x = float(np.clip(1.4 * dx, -.12, .12))
                cmd.linear.y = float(np.clip(3.5 * dy, -.25, .25))
                cmd.angular.z = float(np.clip(1.2 * angle, -.25, .25))
            pub.publish(cmd)
            sleep(.05)
        raise RuntimeError(f'Alignment timeout at {base}, error {dx}, {dy}, {angle}')
    finally:
        for _ in range(5):
            pub.publish(Twist())
            sleep(.05)
        node.destroy_publisher(pub)

def check_ball(stream, color, writer=None):
    scene = stream.read()
    base, rotation = stream.pose(scene, 'mars_escape')
    if rotation[2, 2] < .80:
        raise RuntimeError(f'Excessive tilt during transport: {base}')
    wrist, axes = stream.pose(scene, 'wrist_link')
    pad = base + rotation @ (wrist + axes[:, 0] * WRIST_TO_PAD)
    ball, _ = stream.pose(scene, 'me332_stair_marker_' + color)
    gap = float(np.linalg.norm(ball - pad))
    if writer is not None:
        writer.writerow((monotonic(), *base, *ball, *pad, gap))
    if gap > .035 or ball[2] < .04:
        raise RuntimeError(f'Lost ball: {ball}, pad {pad}, distance {gap:.4f}')
    return gap


def resume_arm():
    arm = SampleGrasp()
    deadline = monotonic() + 8.
    while not all(j in arm.feedback for j in arm.names) and monotonic() < deadline:
        arm.wait(.15)
    if not all(j in arm.feedback for j in arm.names):
        arm.destroy_node()
        raise RuntimeError('Missing arm feedback before loaded motion')
    arm.prepare({name: arm.feedback[name] for name in arm.names}, loaded=True)
    arm.last = np.array([arm.feedback[j] for j in JOINTS])
    arm.loaded_tolerance = .012
    return arm


def transport_arm(stream, color, reverse=False):
    check_ball(stream, color)
    arm = resume_arm()
    try:
        from sample_grasp import solve, COURSE_TOOL_PITCH
        low = solve(np.array([.09, -.19, -.19]), COURSE_TOOL_PITCH)
        yaw = low[0] if reverse else arm.last[0]
        poses = [np.array([yaw, -1., 1.5, .2]), np.array([yaw, -1., -.25, .15]),
                 np.array([0., -1., -.25, .15]), ARM_STOW]
        for q in ([*poses[-2::-1], low] if reverse else poses):
            arm.move_checked(q, COURSE_BALL_GRIP, True)
            print('CARRY pose', q.round(3), 'ball offset', round(check_ball(stream, color), 4), flush=True)
    finally:
        arm.destroy_node()

def execute(script, *args, stream=None, writer=None, color='blue'):
    cmd = [sys.executable, str(Path(__file__).with_name(script + '.py')), *map(str, args)]
    with subprocess.Popen(cmd) as proc:
        try:
            while proc.poll() is None:
                if stream:
                    try:
                        check_ball(stream, color, writer)
                    except RuntimeError:
                        # Let the stair runner finish logging its own contact fault.
                        if script == "run_stair_demo":
                            proc.wait(timeout=6.)
                        raise
                sleep(.12)
            if proc.returncode:
                raise RuntimeError(f'{script} exited with status {proc.returncode}')
        finally:
            if proc.poll() is None:
                import signal
                proc.send_signal(signal.SIGINT)
                try:
                    proc.wait(timeout=10.)
                except subprocess.TimeoutExpired:
                    proc.kill()


def physics_step(ms):
    result = subprocess.run(['gz', 'service', '-s', '/world/default/set_physics',
                             '--reqtype', 'gz.msgs.Physics', '--reptype', 'gz.msgs.Boolean',
                             '--timeout', '4000', '--req', f'max_step_size: {ms / 1000} real_time_factor: 1.0'],
                            capture_output=True, text=True, timeout=10, check=True)
    if 'data: true' not in result.stdout:
        raise RuntimeError(f'Physics setting failed: {result.stdout}')
    print(f'Gazebo physics step {ms} ms', flush=True)


def run_chain(out, start, fast, color, pick_only=False):
    stream = LivePose()
    node = rclpy.create_node('me332_chain')
    try:
        if start == 'start':
            execute('run_me332_navigation', '--destination', 'stairs', '--timeout', 450,
                    '--csv', out / 'approach.csv')
            align(stream, node, PICK_X[color], -3.55)
            execute('sample_grasp', '--confirm-clear', '--course-color', color)
            if pick_only:
                check_ball(stream, color)
                return
            transport_arm(stream, color)
            align(stream, node, -.745, -3.75, load=(color,))
        with (out / (start + '_carry.csv')).open('w', newline='', buffering=1) as file:
            writer = csv.writer(file)
            writer.writerow(['wall_s', 'x', 'y', 'z', 'ball_x', 'ball_y', 'ball_z',
                             'pad_x', 'pad_y', 'pad_z', 'offset_m'])
            check_ball(stream, color, writer)
            if fast:
                physics_step(2)
            if start in ('start', 'stairs'):
                execute('run_stair_demo', '--confirm-course', '--me332', '--live-pose',
                        '--handoff', '--carry', color, '--timeout', 900, '--csv', out / 'stairs.csv',
                        '--feet-csv', out / 'feet.csv', stream=stream, writer=writer, color=color)
            if start in ('start', 'stairs', 'exit'):
                # Clear the bottom edge before letting Nav2 steer through the bend.
                align(stream, node, -3.79, -3.76, tolerance=.045, load=(color, writer))
                check_ball(stream, color, writer)
            if start != 'goal':
                execute('run_me332_navigation', '--from-stair-exit', '--timeout', 600,
                        '--csv', out / 'exit.csv', stream=stream, writer=writer, color=color)
            align(stream, node, -6., -6., tolerance=.025, load=(color, writer))
            check_ball(stream, color, writer)
        if fast:
            physics_step(1)
        transport_arm(stream, color, reverse=True)
        execute('sample_grasp', '--confirm-clear', '--place-at-goal', color)
        print('ME332 stage complete from', start, flush=True)
    finally:
        stream.close()
        node.destroy_node()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--color', choices=tuple(PICK_X), default='blue')
    parser.add_argument('--pick-only', action='store_true')
    parser.add_argument('--fast', action='store_true', help='Use 2 ms steps during transport, then restore 1 ms')
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--resume', choices=('start', 'stairs', 'exit', 'goal'), default='start')
    args = parser.parse_args()
    if not os.environ.get('GZ_PARTITION'):
        parser.error('Set GZ_PARTITION to the bonus simulation partition')
    if args.pick_only and args.resume != 'start':
        parser.error('--pick-only requires the start pose')
    args.out.mkdir(exist_ok=True, parents=True)
    rclpy.init()
    try:
        run_chain(args.out, args.resume, args.fast, args.color, args.pick_only)
    except BaseException:
        if args.fast:
            physics_step(1)
        raise
    finally:
        rclpy.try_shutdown()
