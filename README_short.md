Back to [Main Project Home](https://github.com/slgrobotics/articubot_one/wiki)

-----------------------

# TurtleBot3 Autonomous Patrol

**Contents:**

- [What is this package for?](#what-is-this-package-for)
- [Try it in simulation](#try-it-in-simulation)
- [Use it on your robot](#use-it-on-your-robot)
- [Control the patrol](#control-the-patrol)
- [Run outdoors with GPS](#run-outdoors-with-gps)
- [Technical reference](#technical-reference)
  - [Tasks at stops](#tasks-at-stops)
  - [Automatic docking and charging](#automatic-docking-and-charging)
  - [Status and troubleshooting](#status-and-troubleshooting)

-------------

## What is this package for?

Give a robot a list of places to visit and a job to do at each one. It can
check four rooms, announce when it reaches each room, and go to a charger
when its battery is low. After charging, it can return to the stop it was
working on.

Patrol Commander, or **PACOM**, runs that routine. You can ask it to go back
to a named stop, pause the route, or go to a charging dock. It remembers the
patrol while it handles your request.

## Try it in simulation

The four-room demo uses ROS 2 Lyrical, Gazebo Jetty, Nav2, and the TurtleBot3
simulation packages. With this repository in `~/robot_ws/src`, build it from
the workspace root.

```bash
source /opt/ros/lyrical/setup.bash
cd ~/robot_ws
rosdep install --from-paths src/turtlebot3-autonomous-patrol --ignore-src -r -y
colcon build --packages-select turtlebot3_autonomous_patrol
source install/setup.bash
```

Open three terminals. Source `~/robot_ws/install/setup.bash` in each one.

```bash
# Terminal 1 — Gazebo
export TURTLEBOT3_MODEL=waffle
ros2 launch turtlebot3_autonomous_patrol four_rooms_launch.py

# Terminal 2 — mock battery for this demo
ros2 topic pub /battery/battery_state sensor_msgs/msg/BatteryState \
  "{present: true, percentage: 0.80}" --rate 1

# Terminal 3 — Nav2 and Patrol Commander
ros2 launch turtlebot3_autonomous_patrol nav_launch.py
```

The demo starts the route automatically. Use `ros2 topic echo /bt_log` in
another sourced terminal to watch it run. The demo uses a mock battery.
For a simulation with GPS waypoints and docking, try the Dragger profile.
[Dragger SIM instructions](https://github.com/slgrobotics/articubot_one/blob/lyrical/robots/dragger/README.md#gps-patrol-with-an-empty-map)

## Use it on your robot

1. Bring up your robot, localization, and Nav2. Confirm that a regular Nav2
   goal works and that RViz shows the robot in the `map` frame.
2. Make a patrol behavior tree. This is an XML file that describes the route
   and what to do at each stop. Give each stop an ID in `PatrolRoute` and a
   target in `NavigateToRoom`.
3. Make a PACOM parameter file. Set `bt_xml_path` to the tree. Set
   `use_sim_time` to match your robot or simulator. Add `patrol_tasks_file`
   for stop tasks and `patrol_docks_file` for automatic charging.
4. Start PACOM from a sourced workspace. The route starts automatically.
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

**PACOM owns the mission. Nav2 handles the driving.** A request such as
“restart at the loading door” tells PACOM what to do with the route. PACOM
handles the handoff from the current goal and sends the next goal to Nav2.
Nav2 plans the path, drives around obstacles, and handles the docking approach.
This division gives a person, script, or AI client the same patrol-level
controls.

```mermaid
flowchart LR
    Client["Operator, script, or AI client"] -->|"ROS actions or MCP tools"| PACOM["PACOM<br/>Route, tasks, battery, motion handoff"]
    PACOM -->|"Navigate, dock, undock"| Nav2["Nav2<br/>Planning and motion"]
    PACOM -->|"Run task after arrival"| Task["Stop task executable"]
```

MCP is an optional adapter that exposes these controls as tools. Start with
`get_patrol_status` and `list_patrol_stops` to see the robot's state and
available stops.

| What you want to do | MCP tool |
| --- | --- |
| Redirect patrol to a named stop | `restart_patrol_at_stop` |
| Pause patrol and take motion control | `pause_patrol` |
| Return control to PACOM and continue or select a stop | `resume_patrol` |
| List bays and their staging poses | `list_charging_docks` |
| Charge at a named bay, then continue or stay docked | `dock_and_charge` |
| Preview a route or issue a one-off goal while paused | `plan_nav_route`, `set_nav_goal` |

To try MCP locally, use the same ROS domain and discovery settings as PACOM.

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
and longitude. In PACOM's YAML parameters, set `coordinate_mode: "gps"`.
The default `"xy"` mode uses `x_map_frame_m`, `y_map_frame_m`, and optional
`yaw_map_frame_deg`, measured counterclockwise from map +X.

```xml
<NavigateToRoom label="Stop 1" latitude="33.1998772955"
                longitude="-86.2997815670" yaw_true_north_deg="1.562085"/>
```

Use decimal degrees for latitude and longitude. The optional
`yaw_true_north_deg` is a compass bearing measured clockwise from true north.
PACOM uses your localization stack's `/fromLL` service to project each GPS
stop into Nav2's `map` frame. If the service is unavailable, PACOM waits and
retries with periodic warnings. GPS mode requires a valid projection for each
goal.

Dragger's simulation uses a large empty map for planning, GPS and an EKF for
localization, and live LiDAR costmaps for obstacle avoidance. The route stays
defined in geographic coordinates even if the local map alignment changes
after a restart. MCP route previews and one-off goals can also take latitude
and longitude. The Dragger docking catalogue has its own GPS mode.
[Dragger GPS setup](https://github.com/slgrobotics/articubot_one/blob/lyrical/robots/dragger/README.md#gps-patrol-with-an-empty-map)

## Technical reference

PACOM runs its own mission behavior tree. It sends ROS actions to Nav2 for
navigation, docking, and undocking. The MCP server runs separately and
forwards mission commands to PACOM. Its route preview asks Nav2's planner
for a path without moving the robot. A successful
`restart_patrol_at_stop` means Nav2 accepted the new goal.
`set_nav_goal` waits for arrival.

### Tasks at stops

Add `RunPatrolTask` after `NavigateToRoom` in the tree. Use the same stop ID
in the task catalogue. PACOM runs the listed executables in YAML order.
Each executable owns its task-specific settings. Typical tasks announce a
stop, rotate for a scan, or operate an arm. Keep navigation and docking goals
under PACOM control. Motion tasks should stop cleanly when interrupted.
[Task configuration and script interface](https://github.com/slgrobotics/turtlebot3-autonomous-patrol/blob/lyrical/README.md#run-custom-scripts-at-patrol-stops)

### Automatic docking and charging

Configure `patrol_docks_file` and bring up a compatible Nav2 docking stack.
Use the same dock IDs in the patrol and docking configurations. Supply a
normalized battery reading on `/battery/battery_state`. The low and full
thresholds in PACOM's YAML are fractions from 0 to 1.

Below the low threshold, PACOM interrupts patrol and tries an eligible bay.
It waits for the charge target or a battery `FULL` report. After undocking,
it returns to the interrupted stop. For recoverable failures, PACOM can
retry a bay and move on to other candidates. When that list is exhausted,
it waits 30 seconds before trying again. If the battery recovers during the
hold, PACOM waits for motion to stop and undocks if needed before resuming.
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
This project builds on [Omar Ads' original TurtleBot3 Autonomous Patrol](https://github.com/OmarAds2002/turtlebot3-autonomous-patrol).

-----------------------

Back to [Main Project Home](https://github.com/slgrobotics/articubot_one/wiki)
