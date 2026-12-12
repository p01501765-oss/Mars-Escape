#!/usr/bin/env python3
"""Check the simulation's ROS graph and bring its controllers to active."""

import argparse
from time import monotonic

import rclpy
from controller_manager.controller_manager_services import (
    ServiceNotFoundError,
    list_controllers,
    service_caller,
)
from controller_manager_msgs.srv import ConfigureController, LoadController, SwitchController
from rclpy.duration import Duration

MANAGER = '/controller_manager'


def check_graph(node):
    # Give DDS time to discover an older launch before advertising our clock.
    deadline = monotonic() + 4.0
    while rclpy.ok() and monotonic() < deadline:
        conflicts = []
        for topic in ('/clock', '/joint_states'):
            for endpoint in node.get_publishers_info_by_topic(topic):
                owner = f'{endpoint.node_namespace.rstrip("/")}/{endpoint.node_name}'
                conflicts.append(f'{topic} publisher {owner}')
        services = dict(node.get_service_names_and_types())
        if f'{MANAGER}/list_controllers' in services:
            conflicts.append(f'{MANAGER}/list_controllers service')
        if ('robot_state_publisher', '/') in node.get_node_names_and_namespaces():
            conflicts.append('/robot_state_publisher node')
        if conflicts:
            raise RuntimeError(
                f'ROS domain already in use ({", ".join(sorted(set(conflicts)))}). '
                'Stop the previous launch or use a different ROS_DOMAIN_ID in all simulation terminals.'
            )
        rclpy.spin_once(node, timeout_sec=0.1)


def activate(node, expected_types):
    def snapshot(wait=5.0):
        response = list_controllers(node, MANAGER, service_timeout=wait)
        return {controller.name: controller for controller in response.controller}

    def transition(service, request_type, request, timeout=10.0):
        # A timed-out transition may still have taken effect on the server.
        return service_caller(
            node, f'{MANAGER}/{service}', request_type, request,
            service_timeout=5.0, call_timeout=timeout, max_attempts=1,
        )

    def check_type(name, controller):
        if controller.type != expected_types[name]:
            raise RuntimeError(
                f'{name} has type {controller.type}; expected {expected_types[name]}'
            )

    controllers = snapshot(wait=60.0)
    graph_deadline = monotonic() + 5.0
    while monotonic() < graph_deadline:
        manager_count = node.get_node_names_and_namespaces().count(('controller_manager', '/'))
        if manager_count == 1:
            break
        rclpy.spin_once(node, timeout_sec=.1)
    else:
        raise RuntimeError(f'Expected exactly one {MANAGER} in this ROS domain; found {manager_count}')

    pending = []
    for name in expected_types:
        if name not in controllers:
            response = transition('load_controller', LoadController, LoadController.Request(name=name))
            controllers = snapshot()
            if not response.ok and name not in controllers:
                raise RuntimeError(f'{MANAGER} rejected load of {name}; check Gazebo plugin logs')

        controller = controllers[name]
        check_type(name, controller)
        if controller.state == 'unconfigured':
            response = transition(
                'configure_controller', ConfigureController, ConfigureController.Request(name=name)
            )
            controllers = snapshot()
            controller = controllers[name]
            if not response.ok and controller.state not in ('active', 'inactive'):
                raise RuntimeError(
                    f'{MANAGER} rejected configure for {name}; state is {controller.state}. '
                    'Check the controller plugin diagnostic in the Gazebo server log.'
                )
        if controller.state == 'inactive':
            pending.append(name)
        elif controller.state != 'active':
            raise RuntimeError(f'{name} is {controller.state}; expected inactive or active')

    if pending:
        request = SwitchController.Request(
            activate_controllers=pending, strictness=SwitchController.Request.STRICT,
            activate_asap=True, timeout=Duration(seconds=30).to_msg(),
        )
        response = transition('switch_controller', SwitchController, request, timeout=35.0)
        if not response.ok:
            controllers = snapshot()
            states = ', '.join(f'{name}={controllers[name].state}' for name in pending)
            raise RuntimeError(
                f'{MANAGER} rejected group activation ({states}); check Gazebo hardware interface logs'
            )

    controllers = snapshot()
    for name in expected_types:
        state = controllers[name].state
        if state != 'active':
            raise RuntimeError(f'{name} is {state} after activation')
        node.get_logger().info(f'{name}: active')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--check-graph', action='store_true')
    parser.add_argument('controllers', nargs='*', metavar='NAME=TYPE')
    args = parser.parse_args(rclpy.utilities.remove_ros_args()[1:])
    if not args.check_graph and not args.controllers:
        parser.error('provide the controller names and types')
    rclpy.init()
    node = rclpy.create_node('mars_graph_check' if args.check_graph else 'mars_start_controllers')
    try:
        if args.check_graph:
            check_graph(node)
        else:
            activate(node, dict(item.split('=', 1) for item in args.controllers))
        return 0
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        return 0
    except (RuntimeError, KeyError, ValueError, ServiceNotFoundError) as error:
        node.get_logger().error(str(error))
        return 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
