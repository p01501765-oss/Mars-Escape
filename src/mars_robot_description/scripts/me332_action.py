#!/usr/bin/env python3
"""Dispatch an interpreted action only to the local ME332 Gazebo simulation."""
import argparse
from datetime import datetime
import os
from pathlib import Path
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from quadx_msgs.srv import RobotBehaviorCommand

from run_me332_chain import PICK_X, LivePose, execute


def behavior(node, command):
    client = node.create_client(RobotBehaviorCommand, '/robot_behavior_command')
    try:
        if not client.wait_for_service(timeout_sec=4):
            raise RuntimeError('Robot behavior service unavailable')
        future = client.call_async(RobotBehaviorCommand.Request(command=command))
        rclpy.spin_until_future_complete(node, future, timeout_sec=4.)
        if not future.done() or not future.result().success:
            raise RuntimeError(f'Behavior rejected: {command}')
    finally:
        node.destroy_client(client)


def short_action(action, node, stream):
    def pose():
        return stream.pose(stream.read(), 'mars_escape')
    pub = node.create_publisher(Twist, '/cmd_vel', 1)
    try:
        deadline = time.monotonic() + 4.
        while not pub.get_subscription_count():
            if time.monotonic() > deadline:
                raise RuntimeError('No cmd_vel subscriber')
            time.sleep(.1)
        start, rot = pose()
        if action == 'stop':
            for _ in range(6):
                pub.publish(Twist())
                time.sleep(.05)
            return
        if rot[2, 2] < .97 or start[2] > .33:
            raise RuntimeError('Short actions require a level, stationary base on the floor')
        if action in ('sit', 'up'):
            behavior(node, action)
            time.sleep(2.)
            end, _ = pose()
            ok = end[2] < .21 if action == 'sit' else .23 < end[2] < .32
        else:
            direction = 1. if action == 'come' else -1.
            behavior(node, 'walk')
            cmd = Twist()
            cmd.linear.x = direction * .15
            until = time.monotonic() + 10.
            while time.monotonic() < until:
                point, heading = pose()
                if heading[2, 2] < .95:
                    raise RuntimeError('Excessive tilt')
                if direction * (point-start) @ rot[:, 0] >= .30:
                    break
                pub.publish(cmd)
                time.sleep(.05)
            for _ in range(8):
                pub.publish(Twist())
                time.sleep(.05)
            time.sleep(.6)
            end, _ = pose()
            ok = .24 < direction * (end-start) @ rot[:, 0] < .46
        print(action, 'before', start.round(3), 'after', end.round(3), flush=True)
        if not ok:
            raise RuntimeError('Action not confirmed in Gazebo')
    finally:
        pub.publish(Twist())
        node.destroy_publisher(pub)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    choices = ['come', 'away', 'sit', 'up', 'stop', 'goal']
    choices.extend(f'{verb}_{c}' for verb in ('pick', 'deliver') for c in PICK_X)
    parser.add_argument('action', choices=choices)
    parser.add_argument('--out', type=Path, default=Path.home() / 'me332_runs')
    args = parser.parse_args()
    if not os.getenv('GZ_PARTITION', '').startswith('mars_escape_'):
        parser.error('Set GZ_PARTITION from the simulation launch log')
    out = args.out / datetime.now().strftime('%Y%m%d_%H%M%S_%f')
    rclpy.init()
    node = rclpy.create_node('me332_interaction')
    stream = LivePose()
    try:
        stream.pose(stream.read(), 'mars_escape')
        if args.action == 'goal':
            out.mkdir(parents=True)
            execute('run_me332_navigation', '--csv', out / 'goal.csv', '--timeout', 600)
        elif '_' in args.action:
            verb, color = args.action.split('_')
            extra = ['--pick-only'] if verb == 'pick' else ['--fast']
            execute('run_me332_chain', '--out', out, '--color', color, *extra)
        else:
            short_action(args.action, node, stream)
        print('ACTION PASS', args.action)
    finally:
        stream.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
