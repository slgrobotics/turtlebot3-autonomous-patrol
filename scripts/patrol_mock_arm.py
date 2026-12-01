#!/usr/bin/env python3
"""
Simulate named arm operations for patrol and MCP tests.

Build and source turtlebot3_autonomous_patrol, then run from any directory:

    ros2 run turtlebot3_autonomous_patrol patrol_mock_arm.py --duration-s 2

The server accepts stow, wave_hello, and point_forward at
/mock_arm/execute_named_operation. Set their durations with --duration-s,
--wave-duration-s, and --point-duration-s. Use --outcome abort or reject
to test failure. The mock reports progress and publishes no motion commands.
"""

import argparse
from datetime import datetime
import math
import sys
import threading
import time

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.utilities import remove_ros_args

from turtlebot3_autonomous_patrol.action import MockArmOperation


class MockArm(Node):
    def __init__(self, options):
        super().__init__('patrol_mock_arm')
        self.options = options
        self.durations = {
            'stow': options.duration_s,
            'wave_hello': options.wave_duration_s,
            'point_forward': options.point_duration_s,
        }
        self.busy = False
        self.lock = threading.Lock()
        self.server = ActionServer(
            self, MockArmOperation, options.action_name,
            execute_callback=self.execute,
            goal_callback=self.accept_goal,
            cancel_callback=lambda _: CancelResponse.ACCEPT,
            callback_group=ReentrantCallbackGroup(),
        )

    def trace(self, message):
        now = datetime.now().astimezone()
        timestamp = f'{now:%Y-%m-%d} {now.hour % 12 or 12}:{now:%M:%S %p %Z}'
        self.get_logger().info(f'{timestamp} {message}')

    def accept_goal(self, goal):
        with self.lock:
            if goal.operation not in self.durations or self.busy or self.options.outcome == 'reject':
                self.trace(f'Rejected operation {goal.operation!r}')
                return GoalResponse.REJECT
            self.busy = True
            return GoalResponse.ACCEPT

    def execute(self, goal):
        operation = goal.request.operation
        duration = self.durations[operation]
        start = time.monotonic()
        next_feedback = 0.0
        self.trace(f'Started mock {operation}')
        try:
            while self.context.ok():
                elapsed = time.monotonic() - start
                if goal.is_cancel_requested:
                    goal.canceled()
                    self.trace(f'Mock {operation} canceled')
                    return MockArmOperation.Result(success=False, message=f'Mock {operation} canceled')
                if elapsed >= duration:
                    if self.options.outcome == 'abort':
                        goal.abort()
                        self.trace(f'Mock {operation} failed')
                        return MockArmOperation.Result(success=False, message=f'Mock {operation} failed')
                    goal.succeed()
                    self.trace(f'Mock {operation} completed')
                    return MockArmOperation.Result(success=True, message=f'Mock {operation} completed')
                if elapsed >= next_feedback:
                    goal.publish_feedback(MockArmOperation.Feedback(elapsed_s=elapsed))
                    next_feedback = elapsed + 0.5
                time.sleep(min(0.05, duration - elapsed))
            return MockArmOperation.Result(success=False, message='Mock arm shutting down')
        finally:
            with self.lock:
                self.busy = False


def main():
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--action-name', default='/mock_arm/execute_named_operation')
    parser.add_argument('--duration-s', type=float, default=2.0, help='Stow duration in seconds')
    parser.add_argument('--wave-duration-s', type=float, default=2.0)
    parser.add_argument('--point-duration-s', type=float, default=1.5)
    parser.add_argument('--outcome', choices=('success', 'abort', 'reject'), default='success')
    options = parser.parse_args(remove_ros_args(sys.argv)[1:])
    for key in ('duration_s', 'wave_duration_s', 'point_duration_s'):
        value = getattr(options, key)
        if not math.isfinite(value) or value < 0:
            parser.error(f'--{key.replace("_", "-")} must be a finite nonnegative number')

    rclpy.init(args=sys.argv)
    node = MockArm(options)
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    node.trace(
        f'CLI arguments: action_name={options.action_name!r}, '
        f'duration_s={options.duration_s}, wave_duration_s={options.wave_duration_s}, '
        f'point_duration_s={options.point_duration_s}, outcome={options.outcome!r}')
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()
        executor.shutdown()
        node.destroy_node()


if __name__ == '__main__':
    main()
