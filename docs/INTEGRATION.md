# Integrate Patrol Commander

- [Build the package](#build-the-package)
- [Check the Four Rooms demo](#check-the-four-rooms-demo)
- [Seggy in Four Rooms](#seggy-in-four-rooms)
- [Seggy on hardware](#seggy-on-hardware)
- [Bring up your own robot](#bring-up-your-own-robot)
- [Check a new route](#check-a-new-route)

## Build the package

Use the ROS 2 Lyrical workspace for this branch. The build needs BehaviorTree.CPP,
Nav2 interfaces, robot_localization, GeographicLib, yaml-cpp, and the ROS
interface generators. The standalone demo also needs Gazebo Jetty, the ROS–Gazebo
bridge, TurtleBot3 Gazebo assets, Nav2, and RViz. A robot with its own bringup
can run Patrol Commander independently of the demo launch files.

From a workspace with this repository under `src/`:

```bash
cd ~/robot_ws
source /opt/ros/lyrical/setup.bash
rosdep install --from-paths src/turtlebot3-autonomous-patrol --ignore-src -r -y
colcon build --packages-select turtlebot3_autonomous_patrol
source install/setup.bash
ros2 pkg executables turtlebot3_autonomous_patrol
```

The executable list should include `patrol_commander`,
`patrol_mcp_server.py`, and `patrol_mock_arm.py`.
For the bundled demo, check that `ros2 pkg prefix turtlebot3_gazebo` resolves
in the sourced workspace. The world launch looks up that package to start
the robot-state publisher. For Seggy and Dragger, build the Articubot
workspace and its companion packages from the linked setup instructions.
[Articubot workspace build](https://github.com/slgrobotics/articubot_one/blob/lyrical/README_patrol.md#build-the-patrol-package)

## Check the Four Rooms demo

Follow the [quick start](../README_New.md#quick-start). The simulator launch
spawns the Waffle and starts the bridge. The navigation launch loads
[the saved map](../maps/four_rooms.yaml), [Nav2 parameters](../config/nav2_params.yaml),
and [the four-stop tree](../config/patrol_bt.xml). AMCL has a configured
initial pose. If the scan and map disagree in RViz, correct the pose with
**2D Pose Estimate** before evaluating patrol behavior.

```bash
ros2 service call /patrol/list_stops turtlebot3_autonomous_patrol/srv/ListPatrolStops '{}'
ros2 topic echo /bt_log
```

The stop list should include `room_1` through `room_4` in order. Check an
actual arrival in `/patrol/status` or `/bt_log` before moving on. To try a
charging hold in this simulation, replace the 80% publisher with a 15%
publisher. Expect a hold because this launch supplies no dock catalogue.
Restore the 80% publisher for ordinary patrol only after publishing a reading
at the configured full threshold (1.0 in this profile) to clear the latch.
Run one battery publisher at a time.

## Seggy in Four Rooms

Use Articubot's bringup for this profile. Start the saved map, AMCL, Nav2,
and the matching docking catalogue in the first sourced terminal:

```bash
cd ~/robot_ws
source install/setup.bash
ros2 launch articubot_one seggy.launch.py \
  use_sim_time:=true localizer_type:=amcl enable_docking:=true \
  robot_world:=four_rooms \
  map:="$HOME/robot_ws/src/articubot_one/assets/maps/four_rooms.yaml" \
  docking_catalogue:="$HOME/robot_ws/src/articubot_one/robots/seggy/config/docking_four_rooms_sim.yaml"
```

In RViz, estimate the initial pose near `(0, 0)`, facing about 19° north of
east, then verify that the scan aligns with the map. Start the commander in
a second terminal:

```bash
cd ~/robot_ws
source install/setup.bash
ros2 run turtlebot3_autonomous_patrol patrol_commander --ros-args \
  --params-file src/articubot_one/robots/seggy/config/patrol_sim.yaml
```

Watch the six stop IDs from `southwest_room` through `west_yard` in
`/patrol/status`. Arrival at `west_yard` followed by departure for
`southwest_room` marks a lap boundary. Articubot bringup supplies the battery
stream. Check the [task catalogue and mock arm setup](STOP_TASKS.md#try-seggys-arm-preparation)
if using the simulation profile with its configured arm operations.
[Seggy simulation setup](https://github.com/slgrobotics/articubot_one/blob/lyrical/README_patrol.md#start-seggy-with-the-saved-map)

## Seggy on hardware

The office profile uses `robots/seggy/config/patrol_real.yaml` and the
recorded office map. Start Seggy with AMCL, `use_sim_time:=false`, docking
enabled, and the office map path. Confirm scan alignment and that
`/navigate_to_pose` is available. Start the commander on the same ROS
network from the workspace root with the hardware profile, which selects
`real_v_bay`. The companion guide records three sampled office poses and
leaves a complete autonomous hardware lap and charge cycle to be verified.
[Office patrol instructions](https://github.com/slgrobotics/articubot_one/blob/lyrical/README_patrol.md#run-the-office-patrol-on-the-real-robot)

## Bring up your own robot

1. Start the base, localization, and Nav2. Verify valid TF to the robot in
   the `map` frame, active Nav2 lifecycle nodes, and a successful test goal.
   Keep the demo launch files for the bundled world.
2. Copy or create a BehaviorTree.CPP XML file. Give the `PatrolRoute` one
   whitespace-separated stop ID per child, in route order. Give each
   `NavigateToRoom` a target in the chosen [coordinate mode](GPS_PATROL.md).
3. Put the tree path under `patrol_commander.ros__parameters.bt_xml_path`
   in a ROS parameter file. Set `use_sim_time` consistently through the
   stack. Add the task and dock catalogues if you need those features.
4. Start the commander when the area is ready for a route to start. The
   example uses `~/my_robot/patrol.yaml` as your parameter file.

```bash
cd ~/robot_ws
source install/setup.bash
ros2 run turtlebot3_autonomous_patrol patrol_commander --ros-args \
  --params-file "$HOME/my_robot/patrol.yaml"
```

Relative paths resolve from the commander's working directory. Use absolute
paths or start it from the same directory each time. The Articubot checkout
has separate Seggy (saved map) and Dragger (GPS) profiles.
[Articubot patrol setup](https://github.com/slgrobotics/articubot_one/blob/lyrical/README_patrol.md)

## Check a new route

Start with a short route in simulation or a controlled area. Compare the
listed stops and RViz markers with the intended map positions. Check arrival
order and task execution in `/patrol/status` and `/bt_log`. Test charging
separately once the docking stack and battery source are working. Use the
[troubleshooting guide](TROUBLESHOOTING.md) to trace a failed check.
