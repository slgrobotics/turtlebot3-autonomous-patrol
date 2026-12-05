# Patrol Commander

Patrol Commander runs a robot's rounds. Give it named stops and it sends the
robot to each one in order, runs any tasks configured for that stop, and can
interrupt the route to recharge. A person, script, or MCP client can inspect
the mission, redirect it, or request a different job.

Patrol Commander owns the route and decides when to send or cancel a goal.
Nav2 plans and drives to each goal and, with a docking stack running, handles
the final approach and undocking. Stops can be positions on a saved map or
GPS waypoints projected into the current map.

## Quick start

Try the bundled Four Rooms simulation on ROS 2 Lyrical with Gazebo Jetty,
Nav2, and the `turtlebot3_gazebo` package for TurtleBot3 Waffle simulation. From an existing workspace
containing this repository, build and source the package:

```bash
cd ~/robot_ws
source /opt/ros/lyrical/setup.bash
colcon build --packages-select turtlebot3_autonomous_patrol
source install/setup.bash
```

Run each command below in its own terminal, after sourcing
`~/robot_ws/install/setup.bash` there.

| Terminal | Command |
| --- | --- |
| Simulator | `TURTLEBOT3_MODEL=waffle ros2 launch turtlebot3_autonomous_patrol four_rooms_launch.py` |
| Navigation and patrol | `ros2 launch turtlebot3_autonomous_patrol nav_launch.py` |
| Simulated battery | `ros2 topic pub /battery/battery_state sensor_msgs/msg/BatteryState '{present: true, percentage: 0.80}' --rate 1` |
| Mission state | `ros2 topic echo /patrol/status` |

The patrol starts automatically. Watch `active_stop_id` and
`last_arrived_stop_id` change as the robot visits `room_1` through `room_4`.
In RViz, set the fixed frame to `map`. Use [the integration guide](docs/INTEGRATION.md)
for prerequisites and a smoke test. The bundled demo uses a mock battery and
has no configured charging dock.

![Four Rooms patrol simulation](docs/demo.gif)

## Choose a robot profile

| Profile | Route | Where to start |
| --- | --- | --- |
| Bundled TurtleBot3 Waffle | Four map stops, mock battery and object trigger | [Quick start](#quick-start) |
| Seggy in Four Rooms | Six named map stops, configured tasks and two charging bays | [Seggy simulation](docs/INTEGRATION.md#seggy-in-four-rooms) |
| Dragger in Test Patrol World | Four GPS stops, live obstacle costmaps and two charging bays | [Dragger simulation](docs/GPS_PATROL.md#run-dragger-in-test-patrol-world) |
| Physical Seggy | Three office stops recorded on the saved office map | [Office profile](docs/INTEGRATION.md#seggy-on-hardware) |

## Documentation

| Guide | What it covers |
| --- | --- |
| [Integration](docs/INTEGRATION.md) | Build, run the bundled demo, and bring up patrol on your own robot |
| [How it works](docs/HOW_IT_WORKS.md) | Mission tree, retries, and motion ownership |
| [ROS interfaces](docs/INTERFACES.md) | Actions, topics, services, and status fields |
| [Parameters](docs/PARAMETERS.md) | Commander settings and behavior-tree ports |
| [GPS patrol](docs/GPS_PATROL.md) | Geographic waypoints, heading conventions, and RViz verification |
| [Docking and charging](docs/DOCKING_AND_CHARGING.md) | Dock catalogue, charging cycle, and retries |
| [Stop tasks](docs/STOP_TASKS.md) | Task catalogue, subprocess protocol, and travel preparation |
| [MCP control](docs/MCP.md) | Start the adapter, inspect the route, and hand off motion |
| [Troubleshooting](docs/TROUBLESHOOTING.md) | Diagnose startup, navigation, tasks, and charge holds |

The package manifest declares MIT. This repository builds on
[Omar Ads' original patrol package](https://github.com/OmarAds2002/turtlebot3-autonomous-patrol).

[Articubot project home](https://github.com/slgrobotics/articubot_one/wiki)
