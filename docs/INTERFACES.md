# ROS interfaces

- [Patrol actions](#patrol-actions)
- [Topics](#topics)
- [Services](#services)
- [Reading status](#reading-status)

Names below apply to the default deployment. The linked interface definitions
specify the wire types.

## Patrol actions

| Action | Type | What completion means |
| --- | --- | --- |
| `/patrol/restart_at_stop` | [RestartPatrol](../action/RestartPatrol.action) | The named route stop's replacement goal was accepted by Nav2. Observe status for arrival. |
| `/patrol/command` | [PatrolCommand](../action/PatrolCommand.action) | The requested handoff, task, navigation, or charging operation reached its command-specific result. |
| `/mock_arm/execute_named_operation` | [MockArmOperation](../action/MockArmOperation.action) | The optional mock arm returned a result for a named operation. The mock node can override its action name. |

`PatrolCommand` carries a command name, optional tool and JSON arguments,
resume mode and stop ID, and an external-motion confirmation flag. Feedback
contains a stage and optional task event. The result carries a message and
optional task event. Use the ROS action terminal state as well as these fields.

| `command` | Request and outcome |
| --- | --- |
| `pause` | Wait for `external_control_granted` before moving the robot through another interface. |
| `resume` | Select `continue`, `commander_choice`, or `at_stop` in `resume_mode`. With `at_stop`, provide the named `stop_id`. |
| `run_task` | Select a catalogue tool and supply its JSON arguments. The route remains paused after the invocation. |
| `set_nav_goal` | Supply a map goal to a paused commander. A successful command means arrival. The MCP adapter converts geographic inputs before calling this action. |
| `dock_and_charge` | Supply a configured dock and optional charging settings. The command can finish by resuming the route or holding it at the dock. |

For a direct ROS navigation command, `arguments_json` requires finite
`x_map_frame_m` and `y_map_frame_m`; it accepts optional `yaw_map_frame_deg`.
For a charge command it requires `dock_id` and accepts `target_percent`,
`timeout_s`, and `after_charge`, as described in the MCP guide.

When returning motion control, set `external_motion_finished` only after
external motion has stopped. See the [implementation](../include/turtlebot3_autonomous_patrol/patrol_commands.hpp)
for validation and the [MCP guide](MCP.md) for tool-level arguments.

## Topics

| Topic | Direction and type | Behavior |
| --- | --- | --- |
| `/patrol/status` | Out, [PatrolStatus](../msg/PatrolStatus.msg) | Reliable, transient local, depth 1. Publishes on state changes or roughly once per second. |
| `/patrol/stop_markers` | Out, `visualization_msgs/msg/MarkerArray` | Reliable, transient local, depth 1. Refreshes after resolving the route's waypoint sweep. |
| `/bt_log` | Out, `std_msgs/msg/String` | Behavior-tree events and decoded task log lines. |
| `/battery/battery_state` | In, `sensor_msgs/msg/BatteryState` | Battery fraction in `percentage`, plus `present` and power-supply status. |
| `dock_detector/resolved_staging_poses` | In, `std_msgs/msg/String` | GPS docking staging poses, transient local. JSON object keyed by dock ID with values `[x, y, yaw]` in map metres and radians. |
| `/detections` | In, `std_msgs/msg/String` | Mock detection label for `DetectObject`. |
| `cmd_vel` | Out, `geometry_msgs/msg/Twist` | Relative topic used by the demo's timed recovery rotation. |
| `battery/recharge/start`, `battery/recharge/stop` | Out, `std_msgs/msg/Bool` | Relative topics for simulated recharge with that option enabled. |

With navigation and docking enabled, the commander is a client of Nav2's
`/navigate_to_pose`, `/dock_robot`, and `/undock_robot` actions. The
dock selection logic can use `/compute_path_to_pose`. The MCP adapter
uses the Nav2 planner for previews. GPS routes use the localization
projection service `/fromLL`; the adapter can also query `/toLL`.

## Services

| Service | Type | Response |
| --- | --- | --- |
| `/patrol/list_stops` | [ListPatrolStops](../srv/ListPatrolStops.srv) | JSON snapshot of waypoint details, including resolved targets when available. |
| `/patrol/list_tools` | [ListPatrolTools](../srv/ListPatrolTools.srv) | Task catalogue YAML, diagnostic, route stop IDs, and dock JSON. |

Both requests are empty. The ordered route stop IDs identify route children.
A stop child can contain several navigation waypoints.

## Restart a running route from ROS

This example targets `room_3` in the bundled demo. Use a discovered stop
ID for other profiles. Run it where the robot is ready to move.

```bash
ros2 action send_goal /patrol/restart_at_stop \
  turtlebot3_autonomous_patrol/action/RestartPatrol '{stop_id: room_3}' --feedback
```

A restart may wait while charging has priority. The commander accepts one
restart request at a time. Confirm arrival in `/patrol/status` or
`/bt_log` after the action succeeds.

## Reading status

- Route fields report the active stop, last arrival, pending restart, pause
  flag, motion owner, and hold reason. A pending command or a change of stop
  alone does not establish arrival.
- Battery fields distinguish receipt, valid state of charge, and freshness.
  State-of-charge values in status are percentages; the incoming battery
  message uses a fraction. Read `soc_percent` with `soc_valid`, and check
  `battery_sample_age_s` and `battery_fresh`.
- Task, dock, and phase fields show what the mission is doing. Interpret
  optional task progress and ETA with their matching validity flags.
- [Pause context](../msg/PatrolPauseContext.msg) preserves the command that
  first paused the route and its continue stop. [Last command](../msg/PatrolCommandResult.msg)
  records the latest finished command, including a target when available.
  The snapshot stamp is ROS time. Pause and completion timestamps use
  wall-clock Unix time. The age fields use elapsed wall time.
