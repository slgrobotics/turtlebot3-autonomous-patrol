Back to [Main Project Home](https://github.com/slgrobotics/articubot_one/wiki)

-----------------------

# Patrol Commander

> **Note:** this is an AI digest of more complete documents - [README](https://github.com/slgrobotics/turtlebot3-autonomous-patrol/blob/lyrical/README.md) and [README_patrol](https://github.com/slgrobotics/articubot_one/blob/lyrical/README_patrol.md)

**Contents:**

- [What is this package for?](#what-is-this-package-for)
- [Try it in simulation](#try-it-in-simulation)
  - [Seggy indoors](#seggy-indoors)
  - [Dragger outdoors](#dragger-outdoors)
- [Use it on your robot](#use-it-on-your-robot)
- [Control the patrol](#control-the-patrol)
- [Run outdoors with GPS](#run-outdoors-with-gps)
- [Technical reference](#technical-reference)
  - [Tasks at stops](#tasks-at-stops)
  - [Automatic docking and charging](#automatic-docking-and-charging)
  - [Status and troubleshooting](#status-and-troubleshooting)

-------------

## What is this package for?

Patrol Commander can run a route on its own. It visits the configured
stops, runs their tasks, and can dock to recharge when the battery is low.

Patrol Commander lets a large language model (LLM) tell a robot what to do
at the patrol level. For example, an LLM can say “restart the patrol at the
loading door” or “charge at the V-bay, then continue the route.” Through MCP,
the LLM can look up stop and dock names, send the request, and check what
happened.

Each layer handles a different job. Patrol Commander manages the route,
stop tasks, battery, and handoffs between jobs. Nav2 plans and drives to
individual goals. Velocity commands on `cmd_vel` tell the robot how fast to
move and turn. A patrol-level request lets the LLM give the robot a job in
terms of places and actions while the robot stack handles the driving.

**Patrol Commander owns the mission. Nav2 handles the driving.** A request
such as “restart at the loading door” tells Patrol Commander what to do with
the route. It handles the handoff from the current goal and sends the next goal to Nav2.
Nav2 plans the path, drives around obstacles, and handles the docking approach.
This division gives a person, script, or AI client the same patrol-level
controls.

```mermaid
flowchart LR
    Client["Operator, script, or AI client"] -->|"ROS actions or MCP tools"| Commander["Patrol Commander<br/>Route, tasks, battery, motion handoff"]
    Commander -->|"Navigate, dock, undock"| Nav2["Nav2<br/>Planning and motion"]
    Commander -->|"Run task after arrival"| Task["Stop task executable"]
```

## Try it in simulation

The examples use a built ROS 2 Lyrical workspace with Nav2, Gazebo Jetty,
and the Articubot robot packages. Follow the workspace setup in the project
guide before launching either robot.
[Workspace setup](https://github.com/slgrobotics/articubot_one/blob/lyrical/README_patrol.md#build-the-patrol-package)

### Seggy indoors

Seggy patrols named stops in the Four Rooms world. AMCL localizes it on a
saved map, and the patrol tree gives each stop a map position.

In the first terminal, start Seggy, Nav2, and the Four Rooms docking stack.

```bash
cd ~/robot_ws
source install/setup.bash
ros2 launch articubot_one seggy.launch.py \
  use_sim_time:=true localizer_type:=amcl enable_docking:=true \
  robot_world:=four_rooms \
  map:="$HOME/robot_ws/src/articubot_one/assets/maps/four_rooms.yaml" \
  docking_catalogue:="$HOME/robot_ws/src/articubot_one/robots/seggy/config/docking_four_rooms_sim.yaml"
```

In RViz, set the fixed frame to `map`. Use **2D Pose Estimate** near Seggy's
spawn point at `(0, 0)`, facing about 19° north of east. After localization
settles, start Patrol Commander in a second terminal.

```bash
cd ~/robot_ws
source install/setup.bash
ros2 run turtlebot3_autonomous_patrol patrol_commander --ros-args \
  --params-file src/articubot_one/robots/seggy/config/patrol_sim.yaml
```

The route starts automatically. In another sourced terminal, run
`ros2 topic echo /bt_log` to watch arrivals, tasks, and charging.
[Seggy simulation guide](https://github.com/slgrobotics/articubot_one/blob/lyrical/README_patrol.md#start-seggy-with-the-saved-map)

### Dragger outdoors

Dragger patrols four geographic stops in Test Patrol World. Start the
simulation and Nav2 in the first terminal.

```bash
cd ~/robot_ws
source install/setup.bash
ros2 launch articubot_one dragger.launch.py \
  use_sim_time:=true enable_docking:=true wifi_version:=off \
  robot_world:=test_patrol_world \
  docking_catalogue:="$HOME/robot_ws/src/articubot_one/robots/dragger/config/docking_test_world_sim.yaml"
```

Once navigation is ready, start Patrol Commander in a second terminal.

```bash
cd ~/robot_ws
source install/setup.bash
ros2 run turtlebot3_autonomous_patrol patrol_commander --ros-args \
  --params-file src/articubot_one/robots/dragger/config/patrol_sim.yaml
```

Use RViz to see the projected stops and `/bt_log` to follow the route.
[Dragger simulation guide](https://github.com/slgrobotics/articubot_one/blob/lyrical/robots/dragger/README.md#gps-patrol-with-an-empty-map)

## Use it on your robot

1. Bring up your robot, localization, and Nav2. Confirm that a regular Nav2
   goal works and that RViz shows the robot in the `map` frame.
2. Make a patrol behavior tree. This is an XML file that describes the route
   and what to do at each stop. Give each stop an ID in `PatrolRoute` and a
   target in `NavigateToRoom`.
3. Make a Patrol Commander parameter file. Set `bt_xml_path` to the tree. Set
   `use_sim_time` to match your robot or simulator. Add `patrol_tasks_file`
   for stop tasks and `patrol_docks_file` for automatic charging.
4. Start Patrol Commander from a sourced workspace. The route starts automatically.
   Relative paths inside the config are resolved from the working directory.

```bash
cd ~/robot_ws
source install/setup.bash
ros2 run turtlebot3_autonomous_patrol patrol_commander --ros-args \
  --params-file "$HOME/my_robot/patrol.yaml"
```

Use the Dragger files as a complete example.
[Patrol parameters](https://github.com/slgrobotics/articubot_one/blob/lyrical/robots/dragger/config/patrol_sim.yaml) · [Patrol tree](https://github.com/slgrobotics/articubot_one/blob/lyrical/robots/dragger/behavior_trees/dragger_test_world_patrol_bt.xml) · [Seggy and Dragger setup](https://github.com/slgrobotics/articubot_one/blob/lyrical/README_patrol.md)

## Control the patrol

MCP is an optional adapter that exposes these controls as tools. Start with
`get_patrol_status` and `list_patrol_stops` to see the robot's state and
available stops.

| What you want to do | MCP tool |
| --- | --- |
| Redirect patrol to a named stop | `restart_patrol_at_stop` |
| Pause patrol and take motion control | `pause_patrol` |
| Return control to Patrol Commander and continue or select a stop | `resume_patrol` |
| List bays and their staging poses | `list_charging_docks` |
| Charge at a named bay, then continue or stay docked | `dock_and_charge` |
| Preview a route or issue a one-off goal while paused | `plan_nav_route`, `set_nav_goal` |

> **Tip:** See full list of MCP tools [here](https://github.com/slgrobotics/turtlebot3-autonomous-patrol/blob/lyrical/README.md#mcp-tools)

To try MCP locally, use the same ROS domain and discovery settings as Patrol Commander.

```bash
sudo apt install python3-venv python3-geographiclib
python3 -m venv --system-site-packages "$HOME/patrol-mcp-env"
source ~/robot_ws/install/setup.bash
source "$HOME/patrol-mcp-env/bin/activate"
python -m pip install 'mcp>=1.20,<2'
ros2 run turtlebot3_autonomous_patrol patrol_mcp_server.py \
  --transport streamable-http --host 127.0.0.1
```

Connect your MCP client to `http://127.0.0.1:9001/mcp` with Streamable HTTP.
Call `get_patrol_status` first. The adapter also supports stdio. The HTTP
transport has no built-in authentication, so keep motion tools on a trusted
connection. [MCP setup and command details](https://github.com/slgrobotics/turtlebot3-autonomous-patrol/blob/lyrical/README.md#patrol-status-and-mcp)

## Run outdoors with GPS

Use geographic mode when the places you want to visit are known by latitude
and longitude. In Patrol Commander's YAML parameters, set `coordinate_mode: "gps"`.
The default `"xy"` mode uses `x_map_frame_m`, `y_map_frame_m`, and optional
`yaw_map_frame_deg`, measured counterclockwise from map +X.

```xml
<NavigateToRoom label="Stop 1" latitude="33.1998772955"
                longitude="-86.2997815670" yaw_true_north_deg="1.562085"/>
```

Use decimal degrees for latitude and longitude. The optional
`yaw_true_north_deg` is a compass bearing measured clockwise from true north.
Patrol Commander uses your localization stack's `/fromLL` service to project each GPS
stop into Nav2's `map` frame. If the service is unavailable, Patrol Commander waits and
retries with periodic warnings. GPS mode requires a valid projection for each
goal.

Dragger's simulation uses a large empty map for planning, GPS and an EKF for
localization, and live LiDAR costmaps for obstacle avoidance. The route stays
defined in geographic coordinates even if the local map alignment changes
after a restart. MCP route previews and one-off goals can also take latitude
and longitude. The Dragger docking catalogue has its own GPS mode.
[Dragger GPS setup](https://github.com/slgrobotics/articubot_one/blob/lyrical/robots/dragger/README.md#gps-patrol-with-an-empty-map)

## Technical reference

Patrol Commander runs its own mission behavior tree. It sends ROS actions to Nav2 for
navigation, docking, and undocking. The MCP server runs separately and
forwards mission commands to Patrol Commander. Its route preview asks Nav2's planner
for a path without moving the robot. A successful
`restart_patrol_at_stop` means Nav2 accepted the new goal.
`set_nav_goal` waits for arrival.

### Tasks at stops

Add `RunPatrolTask` after `NavigateToRoom` in the tree. Use the same stop ID
in the task catalogue. Patrol Commander runs the listed executables in YAML order.
Each executable owns its task-specific settings. Typical tasks announce a
stop, rotate for a scan, or operate an arm. Keep navigation and docking goals
under Patrol Commander control. Motion tasks should stop cleanly when interrupted.
[Task configuration and script interface](https://github.com/slgrobotics/turtlebot3-autonomous-patrol/blob/lyrical/README.md#run-custom-scripts-at-patrol-stops)

### Automatic docking and charging

Configure `patrol_docks_file` and bring up a compatible Nav2 docking stack.
Use the same dock IDs in the patrol and docking configurations. Supply a
normalized battery reading on `/battery/battery_state`. The low and full
thresholds in Patrol Commander's YAML are fractions from 0 to 1.

Below the low threshold, Patrol Commander interrupts patrol and tries an eligible bay.
It waits for the charge target or a battery `FULL` report. After undocking,
it returns to the interrupted stop. For recoverable failures, Patrol Commander can
retry a bay and move on to other candidates. When that list is exhausted,
it waits 30 seconds before trying again. If the battery recovers during the
hold, Patrol Commander waits for motion to stop and undocks if needed before resuming.
An unconfirmed stop can keep patrol held.
[Dock selection and configuration](https://github.com/slgrobotics/turtlebot3-autonomous-patrol/blob/lyrical/README.md#automatic-docking-and-charging)

### Status and troubleshooting

- Read `/patrol/status` or use `get_patrol_status`. Check the battery
  freshness, motion owner, dock stage, and hold reason.
- Read `/bt_log` for the event sequence. If charging never starts, check
  whether the robot reached staging, detected the dock, and completed the final
  approach.
- In RViz, use fixed frame `map` and a **MarkerArray** display on
  `/patrol/stop_markers`. Set QoS to **Reliable** and **Transient Local**.
  In GPS mode, the markers show how the current localization resolves the
  route.

See the [full README](https://github.com/slgrobotics/turtlebot3-autonomous-patrol/blob/lyrical/README.md)
for the ROS interfaces, MCP tool arguments, and implementation details.
This project builds on [Omar Ads' original patrol package](https://github.com/OmarAds2002/turtlebot3-autonomous-patrol).

-----------------------

Back to [Main Project Home](https://github.com/slgrobotics/articubot_one/wiki)
