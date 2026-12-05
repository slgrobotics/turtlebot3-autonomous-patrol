# Patrol control through MCP

## Start the adapter

The Python adapter runs separately from Patrol Commander. Use the same ROS
domain and discovery settings. In a sourced workspace with Python venv and
GeographicLib available, create or reuse a virtual environment with access
to system packages for the ROS Python modules:

```bash
python3 -m venv --system-site-packages "$HOME/patrol-mcp-env"
source ~/robot_ws/install/setup.bash
source "$HOME/patrol-mcp-env/bin/activate"
python -m pip install 'mcp>=1.20,<2'
ros2 run turtlebot3_autonomous_patrol patrol_mcp_server.py \
  --transport streamable-http --host 127.0.0.1
```

Connect to `http://127.0.0.1:9001/mcp` with Streamable HTTP. This HTTP
adapter has no built-in authentication. Use the loopback binding for
local testing. To let a local MCP client start the process itself, use
the default `stdio` transport and give its process the sourced ROS and
Python environments.

| Option | Default |
| --- | --- |
| `--server-name` | `Autonomous Patrol Server` |
| `--transport` | `stdio` |
| `--host` | `0.0.0.0` for HTTP |
| `--port` | `9001` |
| `--status-topic` | `/patrol/status` |
| `--restart-action` | `/patrol/restart_at_stop` |
| `--status-stale-s` | `3.0` |

## Inspect, then act

Call `get_patrol_status` first and check the snapshot freshness. Discover
actual stop and dock IDs before using them in commands.

| Tool | Arguments and result |
| --- | --- |
| `get_patrol_status` | No arguments. Mission status, freshness, and last command. |
| `list_patrol_stops` | No arguments. Stop IDs in route order and flat waypoint details. |
| `list_charging_docks` | No arguments. Dock IDs, staging poses and retry limits when available. |
| `plan_nav_route` | Map XY or GPS pose, optional heading, optional `timeout_s` (10). Returns the planner result and path length on success. |
| `restart_patrol_at_stop` | `stop_id`, optional `timeout_s` (300). Success means Nav2 accepted the goal. |
| `pause_patrol` | Optional `timeout_s` (300). Wait for `external_control_granted`. |
| `set_nav_goal` | Map XY or GPS pose, optional heading, `external_motion_finished` when returning control, optional `timeout_s` (300). Requires a paused route and succeeds on arrival. |
| `resume_patrol` | `mode` (default `continue`), `stop_id` for `at_stop`, `external_motion_finished` on handback, optional `timeout_s` (300). |
| `dock_and_charge` | `dock_id`, optional `target_percent` (>0 through 100), `after_charge` (`resume_patrol` by default or `stay_docked`), `external_motion_finished` on handback, optional `timeout_s` (1800). |

Use both `x_map_frame_m` and `y_map_frame_m`, or both `latitude` and
`longitude`. Supply at most one heading field. With neither, the adapter
uses the current map heading. Geographic conversion must succeed before
the adapter sends the goal. See [GPS patrol](GPS_PATROL.md) for units.

For a one-off move, pause and wait for control to be granted. When any
external motion has stopped, send the target with
`external_motion_finished: true`. Inspect the result, then call
`resume_patrol` to release the route. `continue` retries the interrupted
stop, `at_stop` selects a named stop, and `commander_choice` returns to
the route head. A time limit can trigger a cancellation request. Inspect
status afterward because a committed restart may reject cancellation.

Optional task tools depend on the installed Articubot catalogue generator
and the configured task presets. Discover them through the MCP tool list.
An on-demand task leaves the route paused so the caller can decide when
to resume. [Stop task configuration](STOP_TASKS.md)

## Articubot catalogue and companion controls

Articubot's generator queries selected scripts for their tool schemas.
Deployment presets can supply configuration that the caller should not
choose, such as a WAV path, Piper model, or arm action endpoint. The
commander uses those presets when deciding which optional tools to
advertise. If an expected tool is absent, check the task catalogue and
the diagnostic returned by `/patrol/list_tools`.
[Catalogue generator](https://github.com/slgrobotics/articubot_one/blob/lyrical/scripts/mcp_yaml_generator.sh)

Articubot also documents a separate ROS MCP server for lower-level ROS
operations. If a client uses both servers, request and confirm the patrol
handoff before commanding motion through the other server.
[ROS 2 and AI experiments](https://github.com/slgrobotics/articubot_one/wiki/ROS2-and-AI-Experiments)
