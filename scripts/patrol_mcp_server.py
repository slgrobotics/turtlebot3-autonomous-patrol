#!/usr/bin/env python3
"""
Expose Patrol Commander's ROS status and restart action as MCP stdio tools.

Install the MCP Python SDK (mcp>=1.20,<2) and source the ROS workspace.
Configure the MCP client to launch this command on Seggy's ROS domain:

    ros2 run turtlebot3_autonomous_patrol patrol_mcp_server.py

Alternatively, use the Python interpreter from a virtual environment that
can import rclpy and the generated patrol interfaces. The MCP client owns
stdin and stdout. Startup settings and diagnostics appear on stderr.
A restart request can cause Seggy to move. The commander owns the handoff.
"""

import argparse
import asyncio
from contextlib import asynccontextmanager
import math
import os
from queue import Empty, SimpleQueue
import sys
import threading
import time

from action_msgs.msg import GoalStatus
from mcp.server.fastmcp import Context, FastMCP
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rosidl_runtime_py.convert import message_to_ordereddict
from sensor_msgs.msg import BatteryState

from turtlebot3_autonomous_patrol.action import RestartPatrol
from turtlebot3_autonomous_patrol.msg import PatrolStatus


class PatrolBridge:
    def __init__(self, options):
        self.options = options
        self.node = rclpy.create_node('patrol_mcp_server')
        self.status = None
        self.lock = threading.Lock()
        self.subscription = self.node.create_subscription(
            PatrolStatus, options.status_topic, self.receive_status,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.restart = ActionClient(self.node, RestartPatrol, options.restart_action)
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)
        self.thread = threading.Thread(target=self.executor.spin, name='patrol-mcp-ros')
        self.thread.start()

    def receive_status(self, message, info):
        snapshot = message_to_ordereddict(message)
        source_ns = info["source_timestamp"]
        transport_age = max(0.0, (time.time_ns() - source_ns) / 1e9) if source_ns > 0 else 0.0
        with self.lock:
            self.status = snapshot, time.monotonic() - transport_age

    def get_status(self):
        with self.lock:
            captured = self.status
        if captured is None:
            return {'available': False, 'reason': 'No commander status received'}
        snapshot, received_at = captured
        age = time.monotonic() - received_at
        result = dict(snapshot, available=True, status_age_s=round(age, 3),
                      status_fresh=age < self.options.status_stale_s)
        if result['battery_received']:
            result['battery_sample_age_s'] = round(result['battery_sample_age_s'] + age, 3)
            result['battery_fresh'] &= result['battery_sample_age_s'] < 10
            result['battery_status'] = {
                BatteryState.POWER_SUPPLY_STATUS_UNKNOWN: 'unknown',
                BatteryState.POWER_SUPPLY_STATUS_CHARGING: 'charging',
                BatteryState.POWER_SUPPLY_STATUS_DISCHARGING: 'discharging',
                BatteryState.POWER_SUPPLY_STATUS_NOT_CHARGING: 'not_charging',
                BatteryState.POWER_SUPPLY_STATUS_FULL: 'full',
            }.get(result['power_supply_status'], 'unknown')
        else:
            result['battery_sample_age_s'] = None
            result['battery_status'] = None
            result['charge_required'] = None
        result['soc_percent'] = result['soc_percent'] if result['soc_valid'] else None
        result['task_eta_s'] = result['task_eta_s'] if result['task_eta_valid'] else None
        result['task_percent_complete'] = (result['task_percent_complete']
                                           if result['task_percent_complete_valid'] else None)
        return result

    def close(self):
        self.executor.shutdown()
        self.thread.join()
        self.node.destroy_node()


def cancel_if_accepted(response):
    if not response.cancelled() and response.exception() is None:
        handle = response.result()
        if handle.accepted:
            return handle.cancel_goal_async()
    return None


def serve(options):
    @asynccontextmanager
    async def lifespan(_server):
        rclpy.init(args=[])
        bridge = None
        try:
            bridge = PatrolBridge(options)
            yield bridge
        finally:
            if bridge is not None:
                bridge.close()
            rclpy.try_shutdown()

    server = FastMCP('Seggy Patrol', lifespan=lifespan)

    @server.tool()
    def get_patrol_status(ctx: Context) -> dict:
        """Read the commander snapshot, including battery, route, task, and docking state."""
        return ctx.request_context.lifespan_context.get_status()

    @server.tool()
    async def restart_patrol_at_stop(stop_id: str, ctx: Context, timeout_s: float = 300) -> dict:
        """Request a patrol restart by stop ID. Success means Nav2 accepted, before arrival."""
        stop_id = stop_id.strip()
        if not stop_id:
            raise ValueError('stop_id must not be blank')
        if not math.isfinite(timeout_s) or not 1 <= timeout_s <= 3600:
            raise ValueError('timeout_s must be between 1 and 3600 seconds')

        bridge = ctx.request_context.lifespan_context
        if not bridge.restart.server_is_ready():
            return {'stop_id': stop_id, 'outcome': 'unavailable'}
        stages = SimpleQueue()
        progress = 0
        last_stage = None

        async def wait_for(response):
            nonlocal progress, last_stage
            while True:
                try:
                    while True:
                        last_stage = stages.get_nowait()
                        progress += 1
                        await ctx.report_progress(progress, message=last_stage)
                except Empty:
                    pass
                if response.done():
                    return response.result()
                await asyncio.sleep(0.1)

        response = bridge.restart.send_goal_async(
            RestartPatrol.Goal(stop_id=stop_id),
            feedback_callback=lambda message: stages.put(message.feedback.stage))
        try:
            async with asyncio.timeout(timeout_s):
                handle = await wait_for(response)
                if not handle.accepted:
                    return {'stop_id': stop_id, 'outcome': 'rejected'}
                result = await wait_for(handle.get_result_async())
        except TimeoutError:
            cancellation = 'requested_if_goal_is_accepted'
            if response.done():
                cancel = cancel_if_accepted(response)
                cancellation = 'no_accepted_goal'
                if cancel is not None:
                    try:
                        async with asyncio.timeout(2):
                            reply = await wait_for(cancel)
                        cancellation = 'accepted' if reply.goals_canceling else 'not_confirmed'
                    except TimeoutError:
                        cancellation = 'not_confirmed'
            else:
                response.add_done_callback(cancel_if_accepted)
            return {'stop_id': stop_id, 'outcome': 'timed_out',
                    'cancellation': cancellation, 'last_stage': last_stage}
        except asyncio.CancelledError:
            response.add_done_callback(cancel_if_accepted)
            raise

        outcome = {
            GoalStatus.STATUS_SUCCEEDED: 'nav2_goal_accepted',
            GoalStatus.STATUS_ABORTED: 'aborted',
            GoalStatus.STATUS_CANCELED: 'canceled',
        }.get(result.status, 'unknown')
        return {'stop_id': stop_id, 'outcome': outcome, 'last_stage': last_stage,
                'message': result.result.message}

    server.run(transport='stdio')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--status-topic', default='/patrol/status')
    parser.add_argument('--restart-action', default='/patrol/restart_at_stop')
    parser.add_argument('--status-stale-s', type=float, default=3.0)
    options = parser.parse_args()
    if not math.isfinite(options.status_stale_s) or options.status_stale_s <= 0:
        parser.error('--status-stale-s must be a finite positive number')
    print(f'Patrol MCP configuration: status_topic={options.status_topic!r}, '
          f'restart_action={options.restart_action!r}, status_stale_s={options.status_stale_s}',
          file=sys.stderr, flush=True)
    os.environ["RCUTILS_LOGGING_USE_STDOUT"] = "0"
    serve(options)


if __name__ == '__main__':
    main()
