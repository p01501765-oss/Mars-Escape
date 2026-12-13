#!/usr/bin/env python3
"""Run the planar navigation check in the supplied ME332 Gazebo maze."""
import argparse
import csv
import math
import os
import subprocess
from time import monotonic

import rclpy
from lifecycle_msgs.srv import GetState
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult

from run_mission_demo import pose_message
from sample_grasp import entity_pose, snapshot


def wait_for_navigation(navigator, seconds):
    deadline = monotonic() + seconds
    for name in ('map_server', 'planner_server', 'controller_server', 'bt_navigator'):
        client = navigator.create_client(GetState, f'/{name}/get_state')
        try:
            while monotonic() < deadline and rclpy.ok():
                if not client.wait_for_service(timeout_sec=.5):
                    continue
                future = client.call_async(GetState.Request())
                rclpy.spin_until_future_complete(navigator, future, timeout_sec=.5)
                if future.done() and future.result().current_state.label == 'active':
                    break
                if not future.done():
                    client.remove_pending_request(future)
                rclpy.spin_once(navigator, timeout_sec=.15)
            else:
                raise RuntimeError(f'Nav2 startup timed out waiting for {name} to become active')
        finally:
            navigator.destroy_client(client)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--destination', choices=('goal', 'stairs'), default='goal')
    parser.add_argument('--from-stair-exit', action='store_true',
                        help='Resume at the official bonus stair exit on level ground')
    parser.add_argument('--amcl-route', action='store_true',
                        help='Enter the south aisle before turning toward the goal')
    parser.add_argument('--csv', required=True)
    parser.add_argument('--timeout', type=float, default=400.)
    parser.add_argument('--startup-timeout', type=float, default=60.)
    args = parser.parse_args()
    if args.from_stair_exit and args.destination != 'goal':
        parser.error('--from-stair-exit requires --destination goal')
    if not all(math.isfinite(t) and t > 0 for t in (args.timeout, args.startup_timeout)):
        parser.error('Timeouts must be finite and positive')
    if not os.environ.get('GZ_PARTITION'):
        parser.error('Export GZ_PARTITION from the simulation launch log')
    scene = snapshot()
    required_models = ['start_marker', 'goal_marker', 'maze_walls']
    if args.destination == 'stairs' or args.from_stair_exit:
        required_models.append('me332_stair_1')
    for name in required_models:
        if f'name: "{name}"' not in scene:
            parser.error(f'Missing official scene model {name}')
    start, orientation = entity_pose(scene, 'mars_escape')
    if args.from_stair_exit:
        if not (-4.02 < start[0] < -3.66 and abs(start[1] + 3.76) < .20 and start[2] < .34):
            parser.error(f'Expected robot on the official stair exit floor, got {start}')
    elif math.hypot(*start[:2]) > .25:
        parser.error(f'Expected robot near the official start, got {start}')
    x, y, yaw = (-6., -6., math.pi) if args.destination == 'goal' else (-.85, -3.76, math.pi)
    route = [(x, y, yaw)]
    if args.destination == 'stairs':
        route.insert(0, (0., -3.60, math.pi))
    if args.destination == 'goal':
        # Establish clearance on the west side of the projecting wall
        # before turning south into the lower aisle.
        route = [(0., -3.60, math.pi), (-1.00, -3.62, -math.pi / 2),
                 (-1.02, -4.72, -math.pi / 2), (-.13, -5.99, math.pi), *route]
        if args.amcl_route:
            route[3] = (-.12, -5.70, -math.pi / 2)
        if args.from_stair_exit:
            # Clear the narrow exit before aligning east with the lower aisle.
            route = [(-3.22, -4.68, 0.), *route[2:]]
    rclpy.init()
    navigator = BasicNavigator()
    try:
        wait_for_navigation(navigator, args.startup_timeout)
        destination = pose_message(navigator, x, y, yaw)
        initial_yaw = math.atan2(orientation[1, 0], orientation[0, 0])
        initial = pose_message(navigator, *start[:2], initial_yaw)
        plan = navigator.getPath(initial, destination, use_start=True)
        if plan is None or not plan.poses:
            raise RuntimeError('Nav2 did not find a route')
        print(f'PLAN: {len(plan.poses)} poses to ({x:.2f}, {y:.2f})', flush=True)
        deadline = monotonic() + args.timeout
        sample_at = 0.
        with open(args.csv, 'w', newline='') as output:
            writer = csv.writer(output)
            writer.writerow(('elapsed_s', 'x', 'y', 'z'))
            origin = monotonic()
            for index, waypoint in enumerate(route, 1):
                print(f'WAYPOINT {index}/{len(route)}: {waypoint[:2]}', flush=True)
                navigator.goToPose(pose_message(navigator, *waypoint))
                while not navigator.isTaskComplete():
                    now = monotonic()
                    if now > deadline:
                        raise RuntimeError('Navigation timed out')
                    if now >= sample_at:
                        measured, _ = entity_pose(snapshot(), 'mars_escape')
                        writer.writerow((now-origin, *measured))
                        output.flush()
                        sample_at = now + 1.0
                if navigator.getResult() != TaskResult.SUCCEEDED:
                    position, _ = entity_pose(snapshot(), 'mars_escape')
                    raise RuntimeError(f'Waypoint {index} failed at {position}')
            final, _ = entity_pose(snapshot(), 'mars_escape')
            writer.writerow((monotonic()-origin, *final))
        if math.hypot(final[0]-x, final[1]-y) > .30:
            raise RuntimeError(f'Navigation result {navigator.getResult()}, Gazebo position {final}')
        print(f'NAV PASS: {args.destination} reached at x={final[0]:.3f}, y={final[1]:.3f}', flush=True)
        return 0
    except (RuntimeError, subprocess.SubprocessError, KeyboardInterrupt) as error:
        navigator.cancelTask()
        print(f'NAV FAIL: {error}', flush=True)
        return 1
    finally:
        navigator.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
