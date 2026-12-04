#!/usr/bin/env python3
"""
Expose Patrol Commander status, handoff, and configured tasks over MCP.

Install the MCP Python SDK (mcp>=1.20,<2) and source the ROS workspace.
Configure the MCP client to launch this command on Seggy's ROS domain:

    ros2 run turtlebot3_autonomous_patrol patrol_mcp_server.py

For Streamable HTTP on port 9001 at /mcp:

    ros2 run turtlebot3_autonomous_patrol patrol_mcp_server.py --transport streamable-http

HTTP listens on all IPv4 interfaces by default and has no built-in authentication.
Alternatively, use the Python interpreter from a virtual environment that
can import rclpy and the generated patrol interfaces. In stdio mode the MCP
client owns stdin and stdout. Startup settings and diagnostics appear on stderr.
A restart request can cause Seggy to move. The commander owns the handoff.
"""

import argparse
import asyncio
from contextlib import asynccontextmanager
import json
import math
import os
from queue import Empty, SimpleQueue
import sys
import threading
import time

from action_msgs.msg import GoalStatus
from geographiclib.geodesic import Geodesic
from geometry_msgs.msg import PoseStamped
from mcp import types
from mcp.server import Server
from mcp.server.stdio import stdio_server
from nav2_msgs.action import ComputePathThroughPoses
import yaml
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from robot_localization.srv import FromLL, ToLL
from rosidl_runtime_py.convert import message_to_ordereddict
from sensor_msgs.msg import BatteryState
from tf2_ros import Buffer, TransformException, TransformListener

from turtlebot3_autonomous_patrol.action import PatrolCommand, RestartPatrol
from turtlebot3_autonomous_patrol.msg import PatrolStatus
from turtlebot3_autonomous_patrol.srv import ListPatrolStops, ListPatrolTools


def command_name(command):
    return {'pause': 'pause_patrol', 'resume': 'resume_patrol'}.get(command, command)


def describe_last_command(command):
    if not command['command']:
        return None
    result = {
        'command': command_name(command['command']),
        'outcome': command['outcome'],
        'message': command['message'],
        'finished_at': command['finished_at'],
    }
    for key in ('tool', 'stop_id', 'resume_mode', 'dock_id'):
        if command[key]:
            result[key] = command[key]
    if command['has_target_pose']:
        result['target_pose'] = {
            'frame_id': 'map',
            'x_map_frame_m': command['target_x'],
            'y_map_frame_m': command['target_y'],
        }
        if command['has_target_yaw']:
            result['target_pose']['yaw_map_frame_deg'] = command['target_yaw_deg']
    return result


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
        # Patrol navigation and dock selection use ComputePathToPose's separate goal queue.
        self.plan = ActionClient(self.node, ComputePathThroughPoses, '/compute_path_through_poses')
        self.planning_lock = asyncio.Lock()
        self.transforms = Buffer()
        self.transform_listener = TransformListener(self.transforms, self.node)
        self.command = ActionClient(self.node, PatrolCommand, '/patrol/command')
        self.from_ll = self.node.create_client(FromLL, '/fromLL')
        self.to_ll = self.node.create_client(ToLL, '/toLL')
        self.catalogue = self.node.create_client(ListPatrolTools, '/patrol/list_tools')
        self.stop_details = self.node.create_client(ListPatrolStops, '/patrol/list_stops')
        self.tools = {}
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
        pause = snapshot['pause_context']
        result['pause_context'] = (
            dict(pause, command=command_name(pause['command']),
                 continue_stop_id=pause['continue_stop_id'] or None)
            if result['route_paused'] else None)
        result['last_command'] = describe_last_command(snapshot['last_command'])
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


def input_schema(properties=None, required=()):
    return {'type': 'object', 'properties': properties or {}, 'required': list(required),
            'additionalProperties': False}


TIMEOUT = {'type': 'number', 'minimum': 1, 'maximum': 3600, 'default': 300}
EXTERNAL_FINISHED = {
    'type': 'boolean', 'default': False,
    'description': 'Confirm all motion requested through other servers has stopped.',
}

NAV_POSE = {
    'x_map_frame_m': {'type': 'number', 'description': 'Map X coordinate in meters.'},
    'y_map_frame_m': {'type': 'number', 'description': 'Map Y coordinate in meters.'},
    'latitude': {'type': 'number', 'minimum': -90, 'maximum': 90,
                 'description': 'Latitude in decimal degrees.'},
    'longitude': {'type': 'number', 'minimum': -180, 'maximum': 180,
                  'description': 'Longitude in decimal degrees.'},
    'yaw_map_frame_deg': {
        'type': 'number', 'description': 'Degrees counterclockwise from map +X.'},
    'yaw_true_north_deg': {
        'type': 'number', 'description': 'Degrees clockwise from true north.'},
}


def nav_input_schema(**extra):
    return {
        **input_schema({**NAV_POSE, **extra}),
        'oneOf': [
            {'required': ['x_map_frame_m', 'y_map_frame_m'], 'not': {'anyOf': [
                {'required': ['latitude']}, {'required': ['longitude']}]}},
            {'required': ['latitude', 'longitude'], 'not': {'anyOf': [
                {'required': ['x_map_frame_m']}, {'required': ['y_map_frame_m']}]}},
        ],
        'not': {'required': ['yaw_map_frame_deg', 'yaw_true_north_deg']},
    }


BUILT_INS = (
    types.Tool(name='get_patrol_status', description='Read the current patrol and battery status.',
               inputSchema=input_schema(), annotations=types.ToolAnnotations(readOnlyHint=True)),
    types.Tool(name='list_patrol_stops', description='List patrol stops in route order with available waypoint details.',
               inputSchema=input_schema(), annotations=types.ToolAnnotations(readOnlyHint=True)),
    types.Tool(name='restart_patrol_at_stop',
               description='Interrupt the running patrol and redirect it. Success means Nav2 accepted.',
               inputSchema=input_schema({
                   'stop_id': {'type': 'string', 'minLength': 1}, 'timeout_s': TIMEOUT}, ['stop_id'])),
    types.Tool(name='pause_patrol',
               description='Pause and wait for Patrol Commander to grant external motion control.',
               inputSchema=input_schema({'timeout_s': TIMEOUT})),
    types.Tool(name='plan_nav_route',
               description='Preview a path to map XY or GPS coordinates without moving. '
                           'With no heading input, use the current map heading.',
               inputSchema=nav_input_schema(timeout_s={**TIMEOUT, 'default': 10}),
               annotations=types.ToolAnnotations(readOnlyHint=True)),
    types.Tool(name='list_charging_docks',
               description='List configured charging docks and their staging poses.',
               inputSchema=input_schema(), annotations=types.ToolAnnotations(readOnlyHint=True)),
    types.Tool(name='dock_and_charge',
               description='Charge at a selected dock, then resume patrol or stay docked.',
               inputSchema=input_schema({
                   'dock_id': {'type': 'string', 'minLength': 1},
                   'target_percent': {'type': 'number', 'exclusiveMinimum': 0, 'maximum': 100},
                   'after_charge': {'enum': ['resume_patrol', 'stay_docked'], 'default': 'resume_patrol'},
                   'timeout_s': {'type': 'number', 'minimum': 1, 'maximum': 14400, 'default': 1800},
                   'external_motion_finished': EXTERNAL_FINISHED,
               }, ['dock_id'])),
    types.Tool(name='set_nav_goal',
               description='Navigate to map XY or GPS coordinates while patrol is paused. '
                           'With no heading input, use the current map heading. Success means arrival.',
               inputSchema=nav_input_schema(timeout_s=TIMEOUT,
                                            external_motion_finished=EXTERNAL_FINISHED)),
    types.Tool(name='resume_patrol',
               description='Hand control back to Patrol Commander. Use at_stop to select a specific waypoint.',
               inputSchema=input_schema({
                   'mode': {'enum': ['continue', 'commander_choice', 'at_stop'], 'default': 'continue'},
                   'stop_id': {'type': 'string'}, 'external_motion_finished': EXTERNAL_FINISHED,
                   'timeout_s': TIMEOUT})),
)


async def wait_ros(future):
    while not future.done():
        await asyncio.sleep(0.05)
    return future.result()


async def read_catalogue(bridge):
    try:
        async with asyncio.timeout(3):
            while not bridge.catalogue.service_is_ready():
                await asyncio.sleep(0.1)
            response = await wait_ros(bridge.catalogue.call_async(ListPatrolTools.Request()))
    except TimeoutError:
        bridge.tools = {}
        return [], 'Patrol catalogue service unavailable', {}
    entries = (yaml.safe_load(response.catalogue_yaml) or {}).get('mcp', [])
    reserved = {tool.name for tool in BUILT_INS}
    bridge.tools = {entry['tool']: entry for entry in entries
                    if entry['tool'] not in reserved}
    return list(response.stop_ids), response.diagnostic, json.loads(response.docks_json or "{}")


def exposed_tool(entry):
    # Patrol Commander owns the meaning of fixed values. Do not advertise them as inputs.
    parameters = {key: metadata for key, metadata in entry['parameters'].items()
                  if 'value' not in metadata}
    required = [key for key in entry.get('required', []) if key in parameters]
    parameters['external_motion_finished'] = EXTERNAL_FINISHED
    return types.Tool(name=entry['tool'], description=entry['description'],
                      inputSchema=input_schema(parameters, required))


class GeographicConversionError(RuntimeError):
    pass


async def convert_position(client, request, name):
    future = None
    try:
        async with asyncio.timeout(3):
            while not client.service_is_ready():
                await asyncio.sleep(0.1)
            future = client.call_async(request)
            return await wait_ros(future)
    except TimeoutError as error:
        reason = 'service unavailable' if future is None else 'request timed out'
        raise GeographicConversionError(f'{name} {reason}') from error
    finally:
        if future is not None and not future.done():
            client.remove_pending_request(future)


async def map_point(bridge, latitude, longitude, altitude=0.0):
    request = FromLL.Request()
    request.ll_point.latitude = latitude
    request.ll_point.longitude = longitude
    request.ll_point.altitude = altitude
    point = (await convert_position(bridge.from_ll, request, '/fromLL')).map_point
    if not all(math.isfinite(value) for value in (point.x, point.y)):
        raise GeographicConversionError('/fromLL returned invalid map coordinates')
    return point


async def geographic_point(bridge, x, y):
    request = ToLL.Request()
    request.map_point.x, request.map_point.y = x, y
    point = (await convert_position(bridge.to_ll, request, '/toLL')).ll_point
    if not (-90 <= point.latitude <= 90 and -180 <= point.longitude <= 180
            and math.isfinite(point.altitude)):
        raise GeographicConversionError('/toLL returned invalid geographic coordinates')
    return point


async def add_true_north_yaw(bridge, stop):
    if stop.get('yaw_true_north_deg') is not None:
        return
    stop['yaw_true_north_deg'] = None
    goal = stop.get('goal_xy')
    heading = stop.get('yaw_map_frame_deg')
    if goal is None or heading is None:
        return

    x, y = goal['x_map_frame_m'], goal['y_map_frame_m']
    yaw = math.radians(heading)
    try:
        origin, ahead = await asyncio.gather(
            geographic_point(bridge, x, y),
            geographic_point(bridge, x + math.cos(yaw), y + math.sin(yaw)))
        bearing = Geodesic.WGS84.Inverse(origin.latitude, origin.longitude,
                                        ahead.latitude, ahead.longitude)
        if not 0.1 <= bearing['s12'] <= 10.0:
            raise GeographicConversionError('/toLL returned inconsistent positions for a one-meter offset')
        stop['yaw_true_north_deg'] = bearing['azi1'] % 360.0
    except GeographicConversionError as error:
        stop['yaw_diagnostic'] = str(error)


async def nav_arguments(bridge, arguments):
    coordinates = {key: float(arguments[key]) for key in NAV_POSE if key in arguments}
    if not all(math.isfinite(value) for value in coordinates.values()):
        raise ValueError('Navigation coordinates and heading must be finite')

    gps_target = 'latitude' in coordinates
    true_yaw = coordinates.get('yaw_true_north_deg')
    altitude = 0.0
    if gps_target:
        latitude, longitude = coordinates['latitude'], coordinates['longitude']
        origin = await map_point(bridge, latitude, longitude)
        pose = {'x_map_frame_m': origin.x, 'y_map_frame_m': origin.y}
    else:
        pose = {key: coordinates[key] for key in ('x_map_frame_m', 'y_map_frame_m')}
        if true_yaw is not None:
            location = await geographic_point(bridge, pose['x_map_frame_m'], pose['y_map_frame_m'])
            latitude, longitude, altitude = location.latitude, location.longitude, location.altitude
            origin = await map_point(bridge, latitude, longitude, altitude)

    if true_yaw is not None or (gps_target and origin.x == origin.y == 0):
        # A short geodesic gives the direction at the target in the current map.
        # Probe a zero reply as well because FromLL has no success field.
        bearing = true_yaw if true_yaw is not None else 90.0
        ahead = Geodesic.WGS84.Direct(latitude, longitude, bearing, 1.0)
        reference = await map_point(bridge, ahead['lat2'], ahead['lon2'], altitude)
        dx, dy = reference.x - origin.x, reference.y - origin.y
        if not 0.1 <= math.hypot(dx, dy) <= 10.0:
            raise GeographicConversionError('/fromLL returned inconsistent positions for a one-meter offset')
    if true_yaw is not None:
        pose['yaw_map_frame_deg'] = math.degrees(math.atan2(dy, dx))
    elif 'yaw_map_frame_deg' in coordinates:
        pose['yaw_map_frame_deg'] = coordinates['yaw_map_frame_deg']
    return pose


async def plan_nav_route(bridge, arguments):
    try:
        pose = await nav_arguments(bridge, arguments)
    except GeographicConversionError as error:
        return {'outcome': 'gps_conversion_failed', 'reachable': None, 'message': str(error)}
    if not bridge.plan.server_is_ready():
        return {'outcome': 'planner_unavailable', 'reachable': None}

    target = PoseStamped()
    target.header.frame_id = 'map'
    target.pose.position.x = pose['x_map_frame_m']
    target.pose.position.y = pose['y_map_frame_m']
    if 'yaw_map_frame_deg' in pose:
        half_yaw = math.radians(pose['yaw_map_frame_deg']) / 2
        target.pose.orientation.z = math.sin(half_yaw)
        target.pose.orientation.w = math.cos(half_yaw)
    else:
        try:
            transform = bridge.transforms.lookup_transform('map', 'base_footprint', Time())
        except TransformException:
            return {'outcome': 'current_map_heading_unavailable', 'reachable': None}
        target.pose.orientation = transform.transform.rotation

    goal = ComputePathThroughPoses.Goal()
    goal.goals.header.frame_id = 'map'
    goal.goals.goals = [target]
    if bridge.planning_lock.locked():
        return {'outcome': 'planner_busy', 'reachable': None}
    async with bridge.planning_lock:
        return await compute_path(bridge.plan, goal, arguments.get('timeout_s', 10))


async def compute_path(client, goal, timeout):
    response = client.send_goal_async(goal)
    try:
        async with asyncio.timeout(timeout):
            handle = await wait_ros(response)
            if not handle.accepted:
                return {'outcome': 'planner_rejected', 'reachable': None}
            result = await wait_ros(handle.get_result_async())
    except TimeoutError:
        response.add_done_callback(cancel_if_accepted)
        return {'outcome': 'timed_out', 'reachable': None}
    except asyncio.CancelledError:
        response.add_done_callback(cancel_if_accepted)
        raise

    data = result.result
    if (result.status == GoalStatus.STATUS_SUCCEEDED and data.error_code == data.NONE
            and data.last_reached_index == data.ALL_GOALS and data.path.poses):
        positions = [point.pose.position for point in data.path.poses]
        length = sum(math.hypot(b.x - a.x, b.y - a.y) for a, b in zip(positions, positions[1:]))
        return {'outcome': 'path_found', 'reachable': True, 'path_length_m': length,
                'pose_count': len(positions)}
    outcomes = {
        data.NO_VALID_PATH: 'no_path', data.START_OUTSIDE_MAP: 'start_outside_map',
        data.GOAL_OUTSIDE_MAP: 'goal_outside_map', data.START_OCCUPIED: 'start_occupied',
        data.GOAL_OCCUPIED: 'goal_occupied',
    }
    outcome = outcomes.get(data.error_code)
    if outcome is None:
        outcome = 'timed_out' if data.error_code == data.TIMEOUT else 'planning_failed'
        reachable = None
    else:
        reachable = False
    return {'outcome': outcome, 'reachable': reachable, 'error_code': data.error_code,
            'message': data.error_msg}


async def call_action(client, goal, ctx, timeout, success_outcome):
    if not client.server_is_ready():
        return {'outcome': 'unavailable'}
    updates = SimpleQueue()
    progress = 0
    latest_stage = None

    async def wait_for(response):
        nonlocal progress, latest_stage
        while True:
            try:
                while True:
                    update = updates.get_nowait()
                    latest_stage = update.stage
                    progress += 1
                    token = ctx.meta.progressToken if ctx.meta else None
                    if token is not None:
                        event = getattr(update, 'task_event_json', '')
                        message = json.loads(event).get('log', latest_stage) if event else latest_stage
                        await ctx.session.send_progress_notification(token, progress, message=message)
            except Empty:
                pass
            if response.done():
                return response.result()
            await asyncio.sleep(0.1)

    response = client.send_goal_async(goal, feedback_callback=lambda message: updates.put(message.feedback))
    try:
        async with asyncio.timeout(timeout):
            handle = await wait_for(response)
            if not handle.accepted:
                return {'outcome': 'rejected'}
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
        return {'outcome': 'timed_out', 'cancellation': cancellation, 'last_stage': latest_stage}
    except asyncio.CancelledError:
        response.add_done_callback(cancel_if_accepted)
        raise

    outcome = {
        GoalStatus.STATUS_SUCCEEDED: success_outcome,
        GoalStatus.STATUS_ABORTED: 'aborted',
        GoalStatus.STATUS_CANCELED: 'canceled',
    }.get(result.status, 'unknown')
    event = getattr(result.result, 'task_event_json', '')
    report = {'outcome': outcome, 'last_stage': latest_stage, 'message': result.result.message}
    if event:
        report['task_event'] = json.loads(event)
    return report


@asynccontextmanager
async def ros_bridge(options):
    # Uvicorn owns process signals in HTTP mode.
    handlers = (SignalHandlerOptions.NO if options.transport == 'streamable-http'
                else SignalHandlerOptions.ALL)
    rclpy.init(args=[], signal_handler_options=handlers)
    bridge = None
    try:
        bridge = PatrolBridge(options)
        yield bridge
    finally:
        if bridge is not None:
            bridge.close()
        rclpy.try_shutdown()


def make_server(bridge, server_name):
    server = Server(server_name)

    @server.list_tools()
    async def list_tools():
        await read_catalogue(bridge)
        return [*BUILT_INS, *(exposed_tool(entry) for entry in bridge.tools.values())]

    @server.call_tool()
    async def call_tool(name, arguments):
        ctx = server.request_context
        if name == 'get_patrol_status':
            return bridge.get_status()
        if name == 'list_patrol_stops':
            try:
                async with asyncio.timeout(3):
                    while not bridge.stop_details.service_is_ready() and not bridge.catalogue.service_is_ready():
                        await asyncio.sleep(0.1)
                    if bridge.stop_details.service_is_ready():
                        request = bridge.stop_details.call_async(ListPatrolStops.Request())
                        try:
                            payload = json.loads((await wait_ros(request)).stops_json)
                        finally:
                            if not request.done():
                                bridge.stop_details.remove_pending_request(request)
                    else:
                        payload = None
            except TimeoutError:
                payload = None
            if payload is not None:
                await asyncio.gather(*(add_true_north_yaw(bridge, stop) for stop in payload['stops']))
                return payload
            stops, diagnostic, _ = await read_catalogue(bridge)
            return {'stop_ids': stops, 'stops': [],
                    'diagnostic': diagnostic or 'Patrol stop details service unavailable'}
        if name == 'restart_patrol_at_stop':
            stop = arguments['stop_id'].strip()
            if not stop:
                raise ValueError('stop_id must not be blank')
            result = await call_action(
                bridge.restart, RestartPatrol.Goal(stop_id=stop), ctx,
                arguments.get('timeout_s', 300), 'nav2_goal_accepted')
            return dict(result, stop_id=stop)
        if name == 'pause_patrol':
            return await call_action(bridge.command, PatrolCommand.Goal(command='pause'), ctx,
                                     arguments.get('timeout_s', 300), 'external_control_granted')
        if name == 'plan_nav_route':
            return await plan_nav_route(bridge, arguments)
        if name == 'list_charging_docks':
            _, diagnostic, docks = await read_catalogue(bridge)
            return {'docks': [], **docks, 'diagnostic': '' if docks else diagnostic}
        if name == 'dock_and_charge':
            options = dict(arguments)
            external_finished = options.pop('external_motion_finished', False)
            timeout = options.setdefault('timeout_s', 1800)
            after = options.get('after_charge', 'resume_patrol')
            goal = PatrolCommand.Goal(
                command='dock_and_charge', arguments_json=json.dumps(options, allow_nan=False),
                external_motion_finished=external_finished)
            success = 'staying_docked' if after == 'stay_docked' else 'charged_and_resumed'
            result = await call_action(bridge.command, goal, ctx, timeout + 10, success)
            return dict(result, dock_id=options['dock_id'])
        if name == 'set_nav_goal':
            try:
                pose = await nav_arguments(bridge, arguments)
            except GeographicConversionError as error:
                return {'outcome': 'gps_conversion_failed', 'message': str(error)}
            goal = PatrolCommand.Goal(
                command='set_nav_goal', arguments_json=json.dumps(pose, allow_nan=False),
                external_motion_finished=arguments.get('external_motion_finished', False))
            return await call_action(bridge.command, goal, ctx, arguments.get('timeout_s', 300),
                                     'arrived')
        if name == 'resume_patrol':
            goal = PatrolCommand.Goal(
                command='resume', resume_mode=arguments.get('mode', 'continue'),
                stop_id=arguments.get('stop_id', ''),
                external_motion_finished=arguments.get('external_motion_finished', False))
            return await call_action(bridge.command, goal, ctx, arguments.get('timeout_s', 300),
                                     'route_resumed')
        if name not in bridge.tools:
            await read_catalogue(bridge)
        if name not in bridge.tools:
            raise ValueError(f'Unknown or unavailable patrol tool: {name}')
        task_arguments = dict(arguments)
        external_finished = task_arguments.pop('external_motion_finished', False)
        goal = PatrolCommand.Goal(command='run_task', tool=name,
                                  arguments_json=json.dumps(task_arguments, allow_nan=False),
                                  external_motion_finished=external_finished)
        return await call_action(bridge.command, goal, ctx, 600, 'task_completed')

    return server


async def serve_http(server, options):
    import uvicorn
    from mcp.server.streamable_http_manager import StreamableHTTPSessionManager
    from starlette.applications import Starlette
    from starlette.datastructures import Headers
    from starlette.responses import PlainTextResponse
    from starlette.routing import Route

    sessions = StreamableHTTPSessionManager(server)

    class McpEndpoint:
        async def __call__(self, scope, receive, send):
            # This endpoint is for native MCP clients. Reject browser origins,
            # including requests sent by a web page to a LAN address.
            if 'origin' in Headers(scope=scope):
                await PlainTextResponse('Browser origins are not allowed', status_code=403)(
                    scope, receive, send)
                return
            await sessions.handle_request(scope, receive, send)

    @asynccontextmanager
    async def lifespan(_app):
        async with sessions.run():
            yield

    app = Starlette(routes=[Route('/mcp', McpEndpoint())], lifespan=lifespan)
    config = uvicorn.Config(app, host=options.host, port=options.port,
                            workers=1, timeout_graceful_shutdown=5)
    http_server = uvicorn.Server(config)
    await http_server.serve()
    if not http_server.started:
        raise SystemExit(1)


async def serve(options):
    async with ros_bridge(options) as bridge:
        server = make_server(bridge, options.server_name)
        if options.transport == 'streamable-http':
            await serve_http(server, options)
        else:
            async with stdio_server() as (reader, writer):
                await server.run(reader, writer, server.create_initialization_options())


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--server-name', default='Autonomous Patrol Server',
                        help='Name advertised to MCP clients (default: %(default)s)')
    parser.add_argument('--transport', choices=('stdio', 'streamable-http'), default='stdio',
                        help='MCP transport (default: stdio)')
    parser.add_argument('--host', default='0.0.0.0', help='HTTP bind address (default: 0.0.0.0)')
    parser.add_argument('--port', type=int, default=9001, help='HTTP port (default: 9001)')
    parser.add_argument('--status-topic', default='/patrol/status')
    parser.add_argument('--restart-action', default='/patrol/restart_at_stop')
    parser.add_argument('--status-stale-s', type=float, default=3.0)
    options = parser.parse_args()
    if not math.isfinite(options.status_stale_s) or options.status_stale_s <= 0:
        parser.error('--status-stale-s must be a finite positive number')
    if not 1 <= options.port <= 65535:
        parser.error('--port must be between 1 and 65535')
    http_settings = (f'host={options.host!r}, port={options.port}, '
                     if options.transport == 'streamable-http' else '')
    print(f'Patrol MCP configuration: transport={options.transport!r}, {http_settings}'
          f'server_name={options.server_name!r}, status_topic={options.status_topic!r}, '
          f'restart_action={options.restart_action!r}, status_stale_s={options.status_stale_s}',
          file=sys.stderr, flush=True)
    os.environ["RCUTILS_LOGGING_USE_STDOUT"] = "0"
    try:
        asyncio.run(serve(options))
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
