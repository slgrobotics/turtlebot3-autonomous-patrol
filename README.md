Back to [Main Project Home](https://github.com/slgrobotics/articubot_one/wiki)

-----------------------

# TurtleBot3 Autonomous Patrol

> **Note:**
> - This is a fork of the original package; please refer to the [original repository](https://github.com/OmarAds2002/turtlebot3-autonomous-patrol).
> - All credit and copyright belong to the original [author](https://github.com/OmarAds2002).
> - The following features were added:
>   - Robust, continuous patrolling with recovery, tracing and feedback
>   - [Outdoor patrol with GPS waypoints](#outdoor-patrol-with-gps-waypoints)
>   - Recharging at designated docks (under Nav2 *docking* control)
>   - Executing scripts at stops (e.g., voice announcements, rotations)
>   - Safe operation of implements (e.g., robotic arms), when available
>   - Exposing *tools* for an MCP server
>   - An MCP server for LLMs (supporting *stdout* or *HTTP* modes)
>   - **The idea is to let LLMs command the robot through Patrol Commander - at a higher level of abstraction than [Nav2](https://github.com/slgrobotics/articubot_one/wiki/ROS2-and-AI-Experiments)**
> - Details on my experiments with this package are available in the [Patrol README](https://github.com/slgrobotics/articubot_one/blob/lyrical/README_patrol.md).
> - Visit my [main project wiki](https://github.com/slgrobotics/articubot_one/wiki) for more information.

**Contents:**

- [What is this package for?](#what-is-this-package-for)
- [How it's put together](#how-its-put-together)
- [The behavior tree](#the-behavior-tree)
- [The custom nodes](#the-custom-nodes)
  - [Restart patrol at a named stop](#restart-patrol-at-a-named-stop)
- [Outdoor patrol with GPS waypoints](#outdoor-patrol-with-gps-waypoints)
- [Patrol status and MCP](#patrol-status-and-mcp)
  - [Streamable HTTP](#streamable-http) 
  - [MCP tools](#mcp-tools)
- [Automatic docking and charging](#automatic-docking-and-charging)
- [Run custom scripts at patrol stops](#run-custom-scripts-at-patrol-stops)
- [Three patterns worth stealing](#three-patterns-worth-stealing)
- [Quickstart](#quickstart)
- [Coordinates](#coordinates)
- [Project structure](#project-structure)
- [What went wrong, and what I learned](#what-went-wrong-and-what-i-learned)
  - [The bug: my behavior tree was never running](#the-bug-my-behavior-tree-was-never-running)
  - [Other things that cost me time](#other-things-that-cost-me-time)
- [Built with](#built-with)
- [Known limitations](#known-limitations)

-------------

## What is this package for?

A robot that checks the same places over and over needs a way to remember its route and decide what to do if something changes.
This package lets a robot visit a list of stops on its own, monitor its battery, and dock to recharge as needed.
For example, it can make a loop through four rooms, pause to inspect a reported object, and retry if it cannot reach a stop.

**Example in simulation:** A patrol robot in Gazebo with ROS 2, driven by a behavior tree. It drives a
loop through a four-room building, watches for objects, keeps an eye on its battery, and
recovers when navigation fails. All of it is run by a custom mission-level behavior tree
in its own process.

![Demo](docs/demo.gif)

## How it's put together

**Patrol Commander** runs the mission in its own `patrol_commander` process.
It registers nine custom behavior-tree nodes and loads the XML set by
`bt_xml_path`. The main loop ticks the tree at up to 10 Hz, and a background
`MultiThreadedExecutor` processes ROS action and subscription callbacks.

**Nav2** executes navigation, docking, and undocking goals. Seggy configures
`face_aware_nav.xml` for single-pose navigation. It delegates regular travel to
Nav2's replanning and recovery subtree. AMCL supplies localization alongside
the planner, controller, and costmaps.

**The optional MCP adapter** runs in a separate process over stdio or Streamable
HTTP. It reads the commander's status, forwards control requests over ROS, and
queries Nav2 directly for route previews. Patrol Commander owns the motion
handoff and the charging cycle.

```mermaid
flowchart TB
    Client["MCP client"] <-->|"stdio or Streamable HTTP"| MCP["Patrol MCP adapter"]
    subgraph Mission["Patrol Commander process"]
        Direction["Command handling"]
        Tree["Mission behavior tree"]
        Direction -->|"handoff and route control"| Tree
    end
    MCP -->|"patrol commands, restart, tool catalogue"| Direction
    Direction -->|"/patrol/status"| MCP
    subgraph Navigation["Navigation and docking"]
        Preview["Nav2 planner server"]
        Travel["Nav2 BT Navigator"]
        Dock["Seggy alignment and Nav2 docking server"]
    end
    MCP -->|"plan only /compute_path_through_poses"| Preview
    Tree -->|"/navigate_to_pose"| Travel
    Direction -->|"on-demand /navigate_to_pose"| Travel
    Tree -->|"automatic dock and undock"| Dock
    Direction -->|"on-demand dock and undock"| Dock
    Tree -->|"configured tasks after arrival"| Scripts["Task subprocesses"]
    Direction -->|"on-demand tasks"| Scripts
    Battery["Battery state"] --> Tree
    Mission -->|"simulated recharge start and stop"| Bridge["ROS–Gazebo bridge"]
```

## The behavior tree

Seggy's Four Rooms tree runs the battery gate before the patrol route.
The route has six stops with the same structure. This excerpt shows the first stop.

```xml
<ReactiveSequence>
  <Fallback name="BatteryGate">
    <CheckBattery/>
    <ChargeBattery/>
  </Fallback>
  <PatrolRoute name="Patrol" stops="southwest_room">
    <ForceSuccess>
      <RetryUntilSuccessful num_attempts="2">
        <Fallback>
          <Sequence>
            <ReactiveSequence>
              <Inverter>
                <DetectObject target="box" object_pose="{object_pose}"/>
              </Inverter>
              <NavigateToRoom x_map_frame_m="0.6471121311187744" y_map_frame_m="2.7072768211364746"
                              label="Stop 1 (southwest room)"/>
            </ReactiveSequence>
            <ForceSuccess>
              <RunPatrolTask stop="southwest_room"/>
            </ForceSuccess>
          </Sequence>
          <ApproachObject target_pose="{object_pose}"/>
          <Sequence>
            <RecoveryRotate/>
            <WaitAndRetry/>
          </Sequence>
        </Fallback>
      </RetryUntilSuccessful>
    </ForceSuccess>
  </PatrolRoute>
</ReactiveSequence>
```

See the [complete Four Rooms behavior tree](https://github.com/slgrobotics/articubot_one/blob/lyrical/robots/seggy/behavior_trees/seggy_four_rooms_patrol_bt.xml)
and the [complete Test Patrol World behavior tree](https://github.com/slgrobotics/articubot_one/blob/lyrical/robots/dragger/behavior_trees/dragger_test_world_patrol_bt.xml)

**Interrupting a drive when an object appears.** This is the trick worth understanding.
`DetectObject` sits inside an `Inverter`, inside a `ReactiveSequence`. A `ReactiveSequence`
re-checks its earlier children on every tick, not just once.

While nothing is detected: `DetectObject` returns FAILURE → the `Inverter` flips it to
SUCCESS → the sequence moves on and navigation keeps running.

The moment an object appears: `DetectObject` returns SUCCESS → the `Inverter` flips it to
FAILURE → the whole `ReactiveSequence` fails → **`onHalted()` fires on `NavigateToRoom`,
which cancels the Nav2 goal while the robot is still driving** → the `Fallback` moves on to
`ApproachObject`.

So the robot genuinely stops mid-drive and goes to look. Without the `Reactive` part it
would only notice objects between goals.

**Battery.** The outer `ReactiveSequence` re-checks `CheckBattery` on every tick too. Below
the configured low threshold, patrol pauses and `ChargeBattery` starts a charging cycle.
The MCP tool `dock_and_charge` can also start a charge cycle at a selected dock.

**Recovery.** If `NavigateToRoom` fails — blocked path, or the robot has lost track of where
it is — `RecoveryRotate` spins a full circle so the lidar sees the room from all angles and
localization can re-lock. `WaitAndRetry` then waits 2 seconds and returns FAILURE, which
lets `RetryUntilSuccessful` retry the same stop once. After two failed attempts the route continues at the next stop.

## The custom nodes

| Node | Base class | What it does |
|---|---|---|
| `CheckBattery` | ConditionNode | Reads `sensor_msgs/msg/BatteryState` on `/battery/battery_state` and holds patrol after a reading below `low_battery_threshold` (default 0.20) until `full_battery_threshold` (default 1.0) or `FULL` status. |
| `DetectObject` | ConditionNode | Reads `/detections`, writes the pose to the blackboard |
| `NavigateToRoom` | StatefulActionNode | Sends a saved map position or a GPS waypoint converted to map XY to Nav2 `/navigate_to_pose`. |
| `ApproachObject` | StatefulActionNode | Same pattern, reads a PoseStamped port, stops 0.5 m short |
| `RecoveryRotate` | StatefulActionNode | Publishes `cmd_vel` for 6.28 s (a full turn at 1 rad/s) |
| `WaitAndRetry` | StatefulActionNode | Waits 2 s, returns FAILURE to trigger the retry |
| `ChargeBattery` | StatefulActionNode | Selects a dock from `patrol_docks_file`, calls `/dock_robot`, waits for full charge, then calls `/undock_robot`. |
| `RunPatrolTask` | StatefulActionNode | Runs a stop's configured executable, forwards its JSON logs, and monitors its exit status. |
| `PatrolRoute` | ControlNode | Advances through named stops and handles requests to restart at a specific stop. |

All of them publish to `/bt_log`, so you can watch the tree think in real time. Useful for
demos, and it's also how I caught the bug described below.

### Restart patrol at a named stop

Trees using `PatrolRoute` expose the `/patrol/restart_at_stop` action.
The `stops` attribute lists one stop ID per child in route order. For the
Seggy Four Rooms profile:

```bash
ros2 action send_goal /patrol/restart_at_stop \
  turtlebot3_autonomous_patrol/action/RestartPatrol \
  "{stop_id: northeast_room}" --feedback
```

The request waits while the battery branch has control. Once the route can
run, the commander halts the current stop, waits for any canceled navigation
goal to reach a terminal state, and starts the requested stop. It reports
success when Nav2 accepts the new goal. Each request uses a configured ID,
and new requests are rejected while one is pending. The client can cancel a
queued request before the handoff starts.

## Outdoor patrol with GPS waypoints

Patrol Commander can store outdoor stops as latitude and longitude and resolve
them into the robot's current `map` frame. The robot's localization stack must
provide a working `/fromLL` service (`robot_localization/srv/FromLL`) whose output
uses the same map frame as Nav2. Nav2 uses its own costmaps to plan and avoid
obstacles.

Enable GPS waypoint mode in the Patrol Commander startup parameters.

```yaml
patrol_commander:
  ros__parameters:
    coordinate_mode: "gps"
```

In this mode, each `NavigateToRoom` patrol stop requires `latitude` and
`longitude` in decimal degrees. Stored `x_map_frame_m` and `y_map_frame_m`
are ignored and may be omitted. For example, this is the first waypoint from Dragger's simulated patrol.

```xml
<NavigateToRoom label="Stop 1" latitude="33.1998772955"
                longitude="-86.2997815670" yaw_true_north_deg="1.562085"
                yaw_map_frame_deg="84.2545896896"/>
```

Patrol Commander calls `/fromLL` before sending a GPS stop to Nav2. If the
service is unavailable or returns an unusable result, PACOM waits at that
stop, retries the conversion, and logs periodic warnings. Invalid inputs in
the selected mode are reported as a stop failure.

GPS mode reads `latitude`, `longitude`, and optional `yaw_true_north_deg`
(clockwise from true north). PACOM resolves them into the current map frame at
each visit. The default setting, `coordinate_mode: "xy"`, reads
`x_map_frame_m`, `y_map_frame_m`, and optional `yaw_map_frame_deg`
(counterclockwise from map +X). Both sets can be stored in the same stop for
testing either mode. PACOM reads the selected set when building the goal.
Explicit navigation goals and docking poses use their own coordinates.

### View the route in RViz

Patrol Commander publishes labeled stop markers in both modes. In RViz, set
the fixed frame to `map` and add a **MarkerArray** display for
`/patrol/stop_markers` with **Reliable** reliability and **Transient Local**
durability. The commander resolves each stop using the same logic as navigation
and waits five seconds after completing each marker sweep before starting the
next one. A marker refresh does not update a Nav2 goal already in progress.

### Dragger SIM example

Dragger's Test Patrol World profile enables GPS waypoint mode for four stops.
Map Server provides a 150 × 150 m empty raster for global planning, the GPS/EKF
stack provides localization, and Nav2 updates its costmaps from live LiDAR.
The same latitude and longitude can resolve to different map XY after
localization restarts with a different datum or map alignment. Inspect the
markers after a restart to see where the route resolves in the new session.
[Dragger SIM build and launch instructions](https://github.com/slgrobotics/articubot_one/blob/lyrical/robots/dragger/README.md#gps-patrol-with-an-empty-map)

## Patrol status and MCP

Patrol Commander publishes `turtlebot3_autonomous_patrol/msg/PatrolStatus`
on `/patrol/status`. It publishes on state changes and at least once per
second while the commander loop is responsive. A reliable, transient-local subscription
can receive the last snapshot when it connects.

```bash
ros2 topic echo /patrol/status --qos-durability transient_local
```

The snapshot includes the current phase, active and last-arrived stop,
pending restart, battery reading and charging latch, running task progress,
docking stage, and hold reason. Battery sample ages use elapsed wall time.
Check the validity flags before using SoC, task percentage, or ETA. A battery
reading becomes stale after ten seconds. The snapshot stamp uses ROS time.

The optional MCP server runs on a machine that can see Seggy's ROS 2 topics.
The MCP client can launch it as a subprocess over stdio or connect to a
running server over Streamable HTTP.
[MCP Python SDK](https://github.com/modelcontextprotocol/python-sdk)

1. Install the SDK in a virtual environment with access to system Python packages.

   ```bash
   sudo apt install python3-venv python3-geographiclib
   python3 -m venv --system-site-packages "$HOME/patrol-mcp-env"
   "$HOME/patrol-mcp-env/bin/python" -m pip install 'mcp>=1.20,<2'
   ```

2. Build the patrol package and verify the executable.

   ```bash
   source /opt/ros/lyrical/setup.bash
   cd "$HOME/robot_ws"
   colcon build --packages-select turtlebot3_autonomous_patrol
   source install/setup.bash
   source "$HOME/patrol-mcp-env/bin/activate"
   ros2 run turtlebot3_autonomous_patrol patrol_mcp_server.py --help
   ```

   With the rebuilt commander running, verify that this terminal can read its status.

   ```bash
   ros2 topic echo /patrol/status --once --qos-durability transient_local
   ```

3. Check the ROS domain in the terminal running Patrol Commander.

   ```bash
   echo "${ROS_DOMAIN_ID:-0}"
   ```

   For an MCP client that uses an `mcpServers` JSON configuration, add this
   entry and replace `0` with the domain printed above. If your ROS setup
   uses custom discovery or middleware environment variables, pass those
   same values to the MCP subprocess.

   ```json
   {
     "mcpServers": {
       "seggy-patrol": {
         "command": "/bin/bash",
         "args": [
           "-c",
           "source \"$HOME/robot_ws/install/setup.bash\" && source \"$HOME/patrol-mcp-env/bin/activate\" && exec ros2 run turtlebot3_autonomous_patrol patrol_mcp_server.py"
         ],
         "env": {
           "ROS_DOMAIN_ID": "0"
         }
       }
     }
   }
   ```

4. Reload the MCP client and ask it to show Seggy's patrol status and battery
   SoC. This calls `get_patrol_status` without moving Seggy.

### Streamable HTTP

Install the Python virtual environment and MCP SDK once. The
`--system-site-packages` option lets the environment use system Python packages
needed by ROS.

```bash
sudo apt install python3-venv python3-geographiclib
python3 -m venv --system-site-packages "$HOME/patrol-mcp-env"
"$HOME/patrol-mcp-env/bin/python" -m pip install 'mcp>=1.20,<2'
```

If an existing MCP environment reports `ModuleNotFoundError: No module named
'geographiclib'`, install GeographicLib into that environment and restart the
MCP server. This also applies to stdio. A workspace rebuild is unnecessary.

```bash
"$HOME/patrol-mcp-env/bin/python" -m pip install 'geographiclib==2.1'
```

After building the patrol package, run these commands in the terminal that
will host the server. Use the same ROS domain and discovery settings as
Patrol Commander.

```bash
cd "$HOME/robot_ws"
source /opt/ros/lyrical/setup.bash
source install/setup.bash
source "$HOME/patrol-mcp-env/bin/activate"
ros2 run turtlebot3_autonomous_patrol patrol_mcp_server.py --transport streamable-http
```

Set the MCP client's transport to Streamable HTTP and its URL to
`http://seggy.local:9001/mcp`, replacing `seggy.local` with the hostname
or IP of the machine running the server. The adapter listens on all IPv4
interfaces by default. Use `--host` and `--port` to override the bind address
or port. All client sessions share one ROS connection.

Leave the server running and call `get_patrol_status` from the MCP client
to verify the connection and read Seggy's patrol phase and battery status.

The HTTP listener has no built-in authentication. Anyone who can reach it
with an MCP client can call tools that move the robot. Restrict access to
trusted clients at the network boundary. Requests with a browser Origin
header are rejected.

### MCP tools

> - The idea is to let LLMs command the robot through Patrol Commander - at a higher level of abstraction than Nav2.
> - See [my ROS2 and AI Experiments notes](https://github.com/slgrobotics/articubot_one/wiki/ROS2-and-AI-Experiments) for commanding robot from LLM at Nav2 abstraction level. 

Patrol Commander lists its available MCP tools at startup. This example is
from Seggy's four-rooms simulation:

| Tool | Description |
| --- | --- |
| `get_patrol_status` | Read the current patrol and battery status. |
| `pause_patrol` | Pause and wait for Patrol Commander to grant external motion control. |
| `plan_nav_route` | Check whether Nav2 can plan a path from the current pose without moving. |
| `list_charging_docks` | List configured charging docks and their staging poses. |
| `dock_and_charge` | Charge at a selected dock, then resume patrol or stay docked. |
| `set_nav_goal` | Navigate to map XY or GPS coordinates while patrol is paused. Success means arrival. |
| `resume_patrol` | Hand control back to Patrol Commander. Use `at_stop` to select a specific waypoint. |
| `restart_patrol_at_stop` | Interrupt the running patrol and redirect it. Success means Nav2 accepted. |
| `list_patrol_stops` | List patrol stops in route order, with saved XY, latitude and longitude, yaw, and resolved goal XY when available. |
| `wait_at_stop` | Wait for a configured duration using elapsed real time. |
| `rotate_in_place` | Turn Seggy in place and measure the rotation with wheel odometry. |
| `play_with_aplay` | Play a prerecorded WAV through the host speaker. |
| `say_with_espeak_ng` | Speak text using eSpeak NG on the Patrol Commander host. |
| `say_with_flite` | Synthesize speech with Flite and play it through the host speaker. |
| `say_with_piper` | Synthesize speech with Piper and play it through the host speaker. |
| `wave_hello` | Wave hello using the configured robotic arm controller. |
| `point_forward` | Point forward using the configured arm controller. |
| `stow_arm` | Run the configured arm stow operation and wait for confirmation. |

- `get_patrol_status` returns the latest structured snapshot and its freshness,
  including the last reported SoC, battery sample age, thresholds, and the
  commander's latched charging decision.
  While the route is paused, `pause_context` records the command that first
  paused it, when it paused, and the stop selected by `resume_patrol` in
  `continue` mode. Subsequent tasks leave that context intact.
  `last_command` records the latest accepted command to finish, with its
  outcome, message, completion time, and relevant tool or target. Planning
  and status queries leave it intact. The two timestamps use wall-clock
  Unix time in ROS `sec` and `nanosec` fields.
- `list_patrol_stops` returns `stop_ids` and a flat `stops` array in route order.
  Each navigation waypoint has its own row. The label, `saved_xy`, latitude,
  and longitude come from the waypoint attributes in the behavior tree XML
  that PACOM loads at startup. PACOM leaves those values as authored when
  the robot visits a stop. The `goal_xy` field reports the map target from the
  latest marker sweep. In GPS mode PACOM resolves it through `/fromLL`. In XY
  mode it comes from `saved_xy`. Both XY objects use `x_map_frame_m` and
  `y_map_frame_m`. The heading fields are `yaw_map_frame_deg` counterclockwise
  from map +X and `yaw_true_north_deg` clockwise from true north. The latter
  is reported as configured when selected for the goal. For a map-frame heading, MCP
  derives the true bearing using `/toLL` at the resolved goal. Missing values
  are `null`. If a conversion fails, the row reports a diagnostic.

- `restart_patrol_at_stop` takes a stop ID and calls `/patrol/restart_at_stop`.
  It forwards action stages as MCP progress notifications when requested by
  the client. Success means Nav2 accepted the new goal. Watch status for arrival.
  The tool waits up to 300 seconds by default. On timeout it requests
  cancellation. A committed restart can continue if the commander rejects
  cancellation. This tool can cause the robot to move.

- `plan_nav_route` asks Nav2 to plan from the robot's current pose without
  commanding movement. Pass either `x_map_frame_m` and `y_map_frame_m` in
  meters or `latitude` and `longitude` in decimal degrees. Use at most one heading input.
  `yaw_map_frame_deg` is counterclockwise from map +X. `yaw_true_north_deg`
  is clockwise from true north. With neither, Nav2 uses the current map heading.
  GPS targets use `/fromLL`. A true-north heading for a map XY target also uses
  `/toLL`. Geographic conversion must succeed before the tool sends a goal.
  The default `timeout_s` is 10. A successful result includes `path_length_m`.
  Reachability describes the planner's result at the time of the call.
- `set_nav_goal` accepts the same pose arguments and waits for arrival
  (default timeout 300 seconds). For example, pass
  `{"latitude": 33.1998772955, "longitude": -86.2997815670, "yaw_true_north_deg": 90}`
  to face true east at a GPS target. Call `pause_patrol` first and wait for
  `external_control_granted`. Pass `external_motion_finished: true` once the
  base is free of external commands. Patrol Commander runs travel preparation
  and owns the Nav2 goal. Low battery can interrupt the move. The route stays
  paused until a `resume_patrol` call.

- `list_charging_docks` returns the configured dock IDs, staging poses, retry
  limits, and default charge target. Map staging poses use `x_map_frame_m`
  and `y_map_frame_m`.
- `dock_and_charge` requires a `dock_id`. It pauses the route when it takes
  control and uses that dock's configured retries. Set `target_percent` to
  override the configured target or `timeout_s` to override the 30-minute
  command timeout. Set `external_motion_finished: true` if an earlier
  pause granted external control and that motion has ended.
- With `after_charge: resume_patrol` (the default), the commander undocks
  and resumes from the saved stop. With `after_charge: stay_docked`, it
  waits at the dock after reaching the target. Call `resume_patrol` to
  undock and release the route. A failed request reports the selected dock's
  failure. Automatic battery-driven docking can still choose another dock.

The MCP server also exposes `list_patrol_stops`, `pause_patrol`, and
`resume_patrol`. Wait for `external_control_granted` before using a separate
ROS MCP server to move the robot. Finish any external motion before calling
`resume_patrol` with `external_motion_finished: true`. Resume with `continue`
to retry the interrupted stop, `at_stop` with a `stop_id` to rejoin at a
specific waypoint, or `commander_choice` to start at the configured route
head after any required charging cycle.

At startup Patrol Commander locates and runs the installed
*articubot_one* [mcp_yaml_generator.sh](https://github.com/slgrobotics/articubot_one/blob/lyrical/scripts/mcp_yaml_generator.sh).
The generator's script list determines which tools are eligible for exposure.
Entries that need deployment settings such as a Piper model, recorded WAV, or named arm endpoint are exposed once
those settings are present in a matching task in `patrol_tasks_file`.
Patrol Commander fixes those values before advertising the tool. If the generator is
unavailable, normal patrol still runs.

The *articubot_one* [patrol_arm_operation.py](https://github.com/slgrobotics/articubot_one/blob/lyrical/scripts/patrol_arm_operation.py) script exports `stow_arm`, `wave_hello`, and
`point_forward`.
Each tool becomes available when the task file has a matching arm operation preset.
The [mock arm](https://github.com/slgrobotics/turtlebot3-autonomous-patrol/blob/lyrical/scripts/patrol_mock_arm.py) can test all three.

An exposed task can be called independently of the route. Patrol Commander waits for a
safe handoff, runs one invocation, and leaves the route paused afterward.
Finish external motion and pass `external_motion_finished: true` if you
already hold external control. A task requested during docking or charging
waits for the battery cycle to finish. If low battery interrupts an on-demand
task, Patrol Commander stops it and charges while the route stays paused. While an
external client holds motion control, Patrol Commander waits for handback before docking.

The ROS interfaces for this are `/patrol/list_tools` and the
`/patrol/command` action. The action accepts `pause`, `resume`, or `run_task`.
The existing `/patrol/restart_at_stop` action still redirects a running route.

## Automatic docking and charging

When the battery falls below `low_battery_threshold`, the battery branch pauses
patrol and `ChargeBattery` sends a Nav2 `/dock_robot` goal by dock ID. After
docking, it waits for a fresh battery reading at or above
`full_battery_threshold`, or for `BatteryState` to report `FULL`. Patrol resumes
after `/undock_robot` succeeds. The route restarts the interrupted stop,
including navigation and any configured stop tasks. Both thresholds are
fractions from 0 to 1.

> **Note:**
> - Seggy uses the [dock_detector](https://github.com/slgrobotics/dock_detector) package. Patrol Commander reads its docking catalogue.
> - See the docking configuration files [here](https://github.com/slgrobotics/articubot_one/tree/lyrical/robots/seggy/config).

Set `patrol_docks_file` under the commander's `ros__parameters`. For example,
Seggy's simulation profile points to
`src/articubot_one/robots/seggy/config/patrol_sim.docks.yaml` when the commander
runs from `~/robot_ws`. The dock file for that setup looks like this:

```yaml
docks:
  docking_catalogue: src/articubot_one/robots/seggy/config/docking_four_rooms_sim.yaml
  docking_params_file: src/articubot_one/robots/seggy/config/docking_nav2_sim.yaml
  simulate_dock_recharge: true
  dock_selection_strategy: random
  dock_candidates:
    - dock_id: sim_v_bay
      max_dock_retries: 2
      dock_retry_pose: [5.222, -3.797, 0.0]
    - dock_id: sim_trapezoid_bay
      max_dock_retries: 2
```

Use the same catalogue and docking settings as the running docking stack.
Relative paths resolve from the commander's working directory.
`simulate_dock_recharge` enables the Gazebo recharge handshake and requires
`use_sim_time: true`. Leave it off for a physical dock.

| Strategy | Selection order |
| --- | --- |
| `priority` | Order listed in `dock_candidates`. |
| `random` | Shuffle the candidates once per charging cycle. |
| `closest` | Rank by Nav2's planned path length to each staging pose. This uses the staging offsets in `docking_params_file` and skips candidates without valid paths for that pass. |

For a recoverable failure after Nav2 accepts a goal, each candidate gets up to
`max_dock_retries` additional attempts. If set, `dock_retry_pose` gives Nav2 a
pre-staging pose for those retries as `[x, y, yaw]` in the map frame, in meters
and radians. Rejected goals get up to three separate retries, with an initial
two-second delay that doubles after each rejection. When a candidate
exhausts its retries, the commander tries the next eligible dock. It holds
patrol if every eligible candidate fails or if motion or recharge state is
uncertain.

Watch selection, retries, charging, and undocking on the behavior-tree log:

```bash
ros2 topic echo /bt_log --field data | grep --line-buffered -E 'CheckBattery|ChargeBattery'
```

## Run custom scripts at patrol stops

Use [`RunPatrolTask`](https://github.com/slgrobotics/turtlebot3-autonomous-patrol/blob/lyrical/include/turtlebot3_autonomous_patrol/run_patrol_task.hpp) after a successful navigation action to run a stop-specific task. Each task is an independent executable and reads its own parameters. A stop without a task entry continues immediately.

```xml
<Sequence>
  <NavigateToRoom x_map_frame_m="2.814" y_map_frame_m="-4.647" label="South yard"/>
  <ForceSuccess>
    <RunPatrolTask stop="south_yard"/>
  </ForceSuccess>
</Sequence>
```

Set the commander's `patrol_tasks_file` ROS parameter to the task catalogue path. The following entry uses the rotation executable installed by *articubot_one*.

```yaml
stops:
  south_yard:
    - name: "Rotate once left"
      executable: "articubot_one patrol_rotate_at_stop.py"
      angle_deg: 360.0
      angular_speed_rad_s: 0.30
      timeout_s: 90.0
      use_sim_time: true
    - name: "Rotate a quarter turn right"
      executable: "articubot_one patrol_rotate_at_stop.py"
      angle_deg: -90.0
      angular_speed_rad_s: 0.30
      timeout_s: 30.0
      use_sim_time: true
```

> **Tip:** see custom scripts:
> - rotation - [patrol_rotate_at_stop.py](https://github.com/slgrobotics/articubot_one/blob/lyrical/scripts/patrol_rotate_at_stop.py)
> - wait - [patrol_wait_at_stop.py](https://github.com/slgrobotics/articubot_one/blob/lyrical/scripts/patrol_wait_at_stop.py)
> - voice announcements - [patrol_say_at_stop.py](https://github.com/slgrobotics/articubot_one/blob/lyrical/scripts/patrol_say_at_stop.py)
> - stow arm for travel - [patrol_arm_operation.py](https://github.com/slgrobotics/articubot_one/blob/lyrical/scripts/patrol_arm_operation.py) - also see [patrol_mock_arm.py](https://github.com/slgrobotics/turtlebot3-autonomous-patrol/blob/lyrical/scripts/patrol_mock_arm.py)
> - configuration example - [patrol_four_rooms_sim.tasks.yaml](https://github.com/slgrobotics/articubot_one/blob/lyrical/robots/seggy/config/patrol_four_rooms_sim.tasks.yaml)

The commander resolves `executable` as `package executable` in the sourced ROS workspace. For a task list it passes the absolute catalogue path, stop key, and one-based task index as three positional arguments. It runs the entries in YAML order and waits for each one to exit successfully before starting the next. A legacy single-task mapping still receives only the catalogue path and stop key. The example's rotation fields belong to the script. The commander uses the stop key, `name`, `executable`, and optional `enforce_monitoring_timeout`.

For progress reporting, print one JSON object per stdout line. The commander accepts version 1 of `patrol_task_start`, `patrol_task_progress`, and `patrol_task_finish` for the active stop. It forwards the decoded `log` text to `/bt_log` with a `RunPatrolTask:` prefix.

```json
{"event":"patrol_task_progress","version":1,"stop":"south_yard","name":"Rotate once left","elapsed_s":20.0,"eta_s":2,"percent_complete":93.2,"log":"Rotated 335.5° of 360°"}
```

The process exit status determines success. Exit code `0` means success. The
patrol XML skips the remaining tasks at a stop after a task fails or times
out and advances the route. A failed or timed-out preparation task is
logged, and the requested move proceeds. An on-demand task still reports
failure to its caller.

By default, the commander enforces a five-minute watchdog per task. Set
`enforce_monitoring_timeout: false` to allow a longer run. The script's own
timeout still applies. On interruption or watchdog expiry, the commander
gives the process group up to four seconds after `SIGTERM` and one more
second after `SIGKILL`. Motion tasks should stop motion on cancellation and
report exit code `130` for clean cancellation or `3` when confirmation is
missing. The commander logs an unconfirmed exit and continues.

> **Note:** Keep Nav2 actions under Patrol Commander’s ownership and give *at_stop tasks* control of local operations such as rotating, moving an arm, or reading sensors (no Nav2 calls).
> That keeps navigation and docking under the same supervisor when low battery interrupts a task.
>
> Local non-Nav2 motion still needs a cancellation contract. A wheel task should stop publishing motion commands, send zero velocity, and confirm the robot has stopped before docking or navigation starts.
> An arm task that sends a ROS action should cancel the goal and wait for a terminal result. The risk applies to any action server that can keep moving after the task process exits.

## Three patterns worth stealing

**Callbacks store, `tick()` decides.** Behavior tree nodes are not ROS 2 nodes. They grab the
shared `rclcpp::Node` handle off the blackboard. The subscriber callback does one thing:
save the latest value. Then `tick()` reads that saved value and returns a status. Keeping
these separate matters because callbacks and ticks run on different threads at different
rates — if the callback tried to decide anything, you'd have a race.

**Two-phase async action client.** Calling a ROS 2 action from a behavior tree takes three
methods:
- `onStart()` sends the goal with `async_send_goal()` and returns RUNNING.
- `onRunning()` checks two futures in order — first whether the server *accepted* the goal,
  then whether it *finished*. The background executor processes the action callbacks.
- `onHalted()` cancels the in-flight goal with `async_cancel_goal()`.

This is the same shape in both `NavigateToRoom` and `ApproachObject`.

**One registration point.** `BT_REGISTER_NODES` expands to a function with a fixed symbol
name. Two copies in one shared library means a duplicate symbol and a linker error. The plugin registers all nine nodes in `register_nodes.cpp`. The standalone
commander registers them directly.

## Quickstart

These commands run the standalone TurtleBot3 demo. Use the Patrol README linked
above for Seggy’s simulation and hardware setup. If your workspace has a different
path, run the build from its root.

```bash
# Needs: ROS 2 Lyrical, Gazebo Jetty, Nav2; Optionally: TurtleBot3 packages

# Check if Turtlebot3 packages are present, if you need them for the demo:
#   sudo apt update
#   apt-cache search ros-lyrical-turtlebot3
#   dpkg -l 'ros-lyrical-turtlebot3*'
#   apt list 'ros-lyrical-turtlebot3*'    # watch for "[installed]"
#   sudo apt install ros-lyrical-turtlebot3 ros-lyrical-turtlebot3-simulations

export TURTLEBOT3_MODEL=waffle

cd ~/robot_ws
colcon build --packages-select turtlebot3_autonomous_patrol
source install/setup.bash

# Terminal 1: Gazebo
ros2 launch turtlebot3_autonomous_patrol four_rooms_launch.py

# Terminal 2: Nav2 + patrol commander
ros2 launch turtlebot3_autonomous_patrol nav_launch.py

# Terminal 3: fake battery sensor
ros2 topic pub /battery/battery_state sensor_msgs/msg/BatteryState "{present: true, percentage: 0.80}" --rate 1

# Terminal 4: watch the tree run
ros2 topic echo /bt_log
```

The patrol starts on its own — you don't send it a goal. It visits all 4 rooms in order.

**Fake an object detection:**

```bash
ros2 topic pub /detections std_msgs/msg/String "{data: 'box'}" --once
```

**Fake a low battery:** Stop the 80% mock publisher in Terminal 3 before starting the low-battery publisher.

```bash
ros2 topic pub /battery/battery_state sensor_msgs/msg/BatteryState "{present: true, percentage: 0.15}" --rate 1
```

## Coordinates

These coordinates and the approximate offset apply to the standalone demo’s saved map.

```
Offset: map_x ≈ gazebo_x − 1, map_y ≈ gazebo_y − 5.5

Room centers (map frame):
  Room 1 (top-left):     (1.0, 0.5)
  Room 2 (top-right):    (5.0, 0.5)
  Room 3 (bottom-right): (5.0, -3.5)
  Room 4 (bottom-left):  (1.0, -3.5)
```

## Project structure

```
turtlebot3-autonomous-patrol/
├── config/
│   ├── amcl_params.yaml      # AMCL configuration
│   ├── bridge.yaml           # Gazebo↔ROS 2 topic bridge
│   ├── slam_params.yaml      # slam_toolbox async config
│   ├── nav2_params.yaml      # Nav2 stack config
│   └── patrol_bt.xml         # The patrol behavior tree
├── include/turtlebot3_autonomous_patrol/
│   ├── bt_logger.hpp         # Static /bt_log publisher
│   ├── check_battery.hpp
│   ├── detect_object.hpp
│   ├── navigate_to_room.hpp
│   ├── approach_object.hpp
│   ├── recovery_rotate.hpp
│   ├── wait_and_retry.hpp
│   ├── charge_battery.hpp
│   └── run_patrol_task.hpp
├── src/
│   ├── patrol_commander.cpp  # Mission-level BT executor
│   └── register_nodes.cpp    # BT node registration
├── launch/
│   ├── four_rooms_launch.py  # Gazebo + robot spawn
│   ├── nav_launch.py         # Nav2 + patrol commander
│   └── slam_launch.py        # slam_toolbox for mapping
├── maps/                     # Saved demo map
├── models/                   # TurtleBot3 Waffle SDF, table model
├── worlds/
│   └── four_rooms.sdf        # 8x8m four-room environment
├── CMakeLists.txt
└── package.xml
```

## What went wrong, and what I learned

### The bug: my behavior tree was never running

I built the patrol tree as a Nav2 `bt_navigator` tree. The robot drove around fine, so it
looked like it worked. It wasn't. Nav2's own default tree was doing all the driving and none
of my nodes were ever being constructed.

There was no error message. What gave it away was that `/bt_log` never appeared — my nodes
publish to it on construction, so an empty topic meant they'd never been built.

The reason: `bt_navigator` creates its tree fresh for each incoming goal and tears it down
when the goal finishes. It is not a place to put a mission loop. It's a place to put "how do
I get to this one pose."

**The fix was an architecture change, not a code fix.** I moved the patrol tree into my own
process (`patrol_commander`) and had it call Nav2's `/navigate_to_pose` as an action client.
Mission layer on top, navigation layer underneath. That's how real mission executors are
built, and it's a better design than the one I was trying to force.

**Lesson:** "the robot is moving" is not evidence that your code is running. Add a signal
that only fires if *your* code constructed — a log topic, a startup message, anything.

### Other things that cost me time

- `BT_REGISTER_NODES` can only appear once per shared library. It compiles to a
  fixed-name function, so two copies collide at link time.
- `lifecycle_manager` deadlocks if any node on its list wasn't actually launched. It waits
  forever for something that will never appear, with no useful error.
- `navigate_through_poses` causes duplicate-ID crashes in Jazzy.
- `inflation_radius` has to be at least the robot's inscribed radius (0.176 m) or the
  planner will happily route the robot into walls.
- `slam_toolbox` in Jazzy is a lifecycle node. It won't do anything until you explicitly
  configure it and then activate it — it just sits there silently otherwise.

## Built with

ROS 2 Lyrical · Gazebo Jetty · Nav2 · BT.CPP v4 · slam_toolbox · C++17

## Known limitations

- **Automatic charging needs a running docking stack.** The standalone demo holds patrol on low battery if no dock file is configured. See [Automatic docking and charging](#automatic-docking-and-charging).
- **`DetectObject` is fake.** It reacts to a string on `/detections` and writes a fixed
  inspection pose. There's no perception pipeline behind it — the RGBD camera is on the
  robot and publishing, but nothing consumes it. Swapping in a real detector is the obvious
  next step.
- **The standalone demo uses a mock battery publisher.** Seggy provides its normalized battery state on the same topic.
- **The standalone demo's room coordinates are tied to its saved map.** When you
  remap that world, update them in `patrol_bt.xml`. GPS waypoint mode resolves
  outdoor stops against the current map frame.
- **Simulation results.** The Seggy overnight run recorded 270 waypoint arrivals and 48
  completed charging cycles. Five cycles completed at the trapezoid bay, and 19 switched
  from that bay to the V-bay. See the Patrol README linked above for the run details.

-----------------------

Back to [Main Project Home](https://github.com/slgrobotics/articubot_one/wiki)
