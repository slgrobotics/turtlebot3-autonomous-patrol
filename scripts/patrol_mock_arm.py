#!/usr/bin/env python3
"""
Simulate a named arm stow action for patrol preparation tests.

Build and source turtlebot3_autonomous_patrol, then run from any directory:

    ros2 run turtlebot3_autonomous_patrol patrol_mock_arm.py --duration-s 2

The server accepts "stow" at /mock_arm/execute_named_operation and reports
success after the configured delay. Use --outcome abort to test a failed
stow, --outcome reject to reject the goal, or increase --duration-s to test
client timeout and cancellation. The mock publishes no motion commands.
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
            if goal.operation != 'stow' or self.busy or self.options.outcome == 'reject':
                self.trace(f'Rejected operation {goal.operation!r}')
                return GoalResponse.REJECT
            self.busy = True
            return GoalResponse.ACCEPT

    def execute(self, goal):
        start = time.monotonic()
        next_feedback = 0.0
        self.trace('Started mock stow')
        try:
            while self.context.ok():
                elapsed = time.monotonic() - start
                if goal.is_cancel_requested:
                    goal.canceled()
                    self.trace('Mock stow canceled')
                    return MockArmOperation.Result(success=False, message='Mock stow canceled')
                if elapsed >= self.options.duration_s:
                    if self.options.outcome == 'abort':
                        goal.abort()
                        self.trace('Mock stow failed')
                        return MockArmOperation.Result(success=False, message='Mock stow failed')
                    goal.succeed()
                    self.trace('Mock stow completed')
                    return MockArmOperation.Result(success=True, message='Mock stow completed')
                if elapsed >= next_feedback:
                    goal.publish_feedback(MockArmOperation.Feedback(elapsed_s=elapsed))
                    next_feedback = elapsed + 0.5
                time.sleep(min(0.05, self.options.duration_s - elapsed))
            return MockArmOperation.Result(success=False, message='Mock arm shutting down')
        finally:
            with self.lock:
                self.busy = False


def main():
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--action-name', default='/mock_arm/execute_named_operation')
    parser.add_argument('--duration-s', type=float, default=2.0)
    parser.add_argument('--outcome', choices=('success', 'abort', 'reject'), default='success')
    options = parser.parse_args(remove_ros_args(sys.argv)[1:])
    if not math.isfinite(options.duration_s) or options.duration_s < 0:
        parser.error('--duration-s must be a finite nonnegative number')

    rclpy.init(args=sys.argv)
    node = MockArm(options)
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    node.trace(
        f'CLI arguments: action_name={options.action_name!r}, '
        f'duration_s={options.duration_s}, outcome={options.outcome!r}')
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
