#!/usr/bin/env python3
"""Navigate to the known reference sample, then pick and place it in Gazebo."""

import argparse
import math
import os
import subprocess
from time import monotonic, sleep

import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult

import sample_grasp
import target_detection


def pose_message(navigator, x, y, yaw):
    pose = PoseStamped()
    pose.header.frame_id = 'map'
    pose.header.stamp = navigator.get_clock().now().to_msg()
    pose.pose.position.x = x
    pose.pose.position.y = y
    pose.pose.orientation.z = math.sin(yaw / 2)
    pose.pose.orientation.w = math.cos(yaw / 2)
    return pose


def refine_heading():
    """Use measured Gazebo heading to settle the grasp alignment after Nav2."""
    node = rclpy.create_node('mars_grasp_heading_refiner')
    publisher = node.create_publisher(Twist, '/cmd_vel', 10)
    try:
        deadline = monotonic() + 25
        while monotonic() < deadline:
            position, rotation = sample_grasp.entity_pose(sample_grasp.snapshot(), 'mars_escape')
            yaw = math.atan2(rotation[1, 0], rotation[0, 0])
            if abs(yaw) <= .025:
                for _ in range(8):
                    publisher.publish(Twist())
                    sleep(.1)
                _, settled_rotation = sample_grasp.entity_pose(sample_grasp.snapshot(), 'mars_escape')
                if abs(math.atan2(settled_rotation[1, 0], settled_rotation[0, 0])) <= .055:
                    return
            command = Twist()
            command.angular.z = max(-.25, min(.25, -yaw))
            publisher.publish(command)
            rclpy.spin_once(node, timeout_sec=.1)
        raise RuntimeError('Heading correction did not converge')
    finally:
        for _ in range(5):
            publisher.publish(Twist())
            sleep(.1)
        node.destroy_node()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--confirm-clear', action='store_true',
                        help='Confirm the prepared demo world and robot start pose')
    parser.add_argument('--timeout', type=float, default=180.0)
    parser.add_argument('--maze', action='store_true', help='Run the 4x4 maze route')
    args = parser.parse_args(rclpy.utilities.remove_ros_args()[1:])
    if not args.confirm_clear or not os.environ.get('GZ_PARTITION'):
        parser.error('Confirm the demo scene and set GZ_PARTITION from the launch log')
    if not math.isfinite(args.timeout) or args.timeout <= 0:
        parser.error('--timeout must be a positive finite number')

    if f'name: "{sample_grasp.SAMPLE}"' in sample_grasp.snapshot():
        parser.error('Start a fresh Gazebo session; the reference sample already exists')
    sample_grasp.spawn_sample()
    sleep(1.0)
    start, _ = sample_grasp.entity_pose(sample_grasp.snapshot(), 'mars_escape')
    expected_x = -3.6 if args.maze else -.8
    if abs(start[0] - expected_x) > .25 or abs(start[1]) > .15:
        parser.error(f'Expected the start near ({expected_x}, 0), got {start}')

    navigator = None
    arm = None
    try:
        rclpy.init()
        navigator = BasicNavigator()
        navigator.waitUntilNav2Active(localizer='map_server')
        navigator.get_logger().info('MISSION: navigating from start to the reference sample')
        route = ([(-3.6, 1.2), (-2.4, 1.2), (-2.4, 2.4), (-1.2, 2.4),
                  (-1.2, 1.2), (-1.2, 0.0), (0.0, 0.0)] if args.maze else [(0.0, 0.0)])
        deadline = monotonic() + args.timeout
        for index, (x, y) in enumerate(route):
            if index + 1 < len(route):
                following = route[index + 1]
                yaw_goal = math.atan2(following[1] - y, following[0] - x)
            else:
                yaw_goal = 0.0
            navigator.get_logger().info(
                f'MAZE WAYPOINT {index + 1}/{len(route)}: ({x:.2f}, {y:.2f}), yaw={yaw_goal:.2f}'
            )
            navigator.goToPose(pose_message(navigator, x, y, yaw_goal))
            while not navigator.isTaskComplete():
                if monotonic() >= deadline:
                    navigator.cancelTask()
                    raise RuntimeError(f'Navigation timed out at waypoint {index + 1}')
            if navigator.getResult() != TaskResult.SUCCEEDED:
                raise RuntimeError(f'Navigation failed at waypoint {index + 1}: {navigator.getResult()}')
        refine_heading()
        arrived, rotation = sample_grasp.entity_pose(sample_grasp.snapshot(), 'mars_escape')
        yaw = math.atan2(rotation[1, 0], rotation[0, 0])
        navigator.get_logger().info(
            f'Navigation result: base x={arrived[0]:.3f}, y={arrived[1]:.3f}, yaw={yaw:.3f}'
        )
        if math.hypot(arrived[0], arrived[1]) > .045 or abs(yaw) > .08:
            raise RuntimeError('Actual Gazebo base pose is outside the screened grasp approach')
        navigator.destroy_node()
        navigator = None

        sample_position, _ = sample_grasp.entity_pose(sample_grasp.snapshot(), sample_grasp.SAMPLE)
        sample_shift = float(math.hypot(*(sample_position[:2] - sample_grasp.XY)))
        if sample_shift > .012:
            raise RuntimeError(f'Target was displaced during navigation by {sample_shift:.3f} m')
        print(f'TARGET STATIONARY: displacement {sample_shift:.3f} m', flush=True)
        target_detection.detect()

        arm = sample_grasp.SampleGrasp()
        arm.get_logger().info('MISSION: navigation complete; starting pick and place')
        arm.run(use_existing_sample=True)
        arm.get_logger().info('MISSION PASS: autonomous navigation and pick/place completed')
        return 0
    except (RuntimeError, ValueError, OSError, subprocess.SubprocessError, KeyboardInterrupt) as error:
        print(f'Mission failed: {error}', flush=True)
        return 1
    finally:
        if arm is not None:
            arm.destroy_node()
        if navigator is not None:
            navigator.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
