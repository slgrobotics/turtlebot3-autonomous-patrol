# GPS patrol

Use GPS mode when stops belong at geographic landmarks and the alignment of
the local map may change between bringups. Nav2 still receives map-frame goals.

## Prepare localization

Bring up localization with a working `/fromLL` service and a valid TF chain
for navigation. With a GPS and EKF setup, wait for usable localization and
projection before trusting the displayed targets. Nav2 still needs a map
frame, planner, controller, and obstacle sensing. The Articubot Dragger
profile uses GPS and EKF localization, a large empty planning map, and live
lidar costmaps. [Dragger example](https://github.com/slgrobotics/articubot_one/blob/lyrical/robots/dragger/README.md)

## Write a waypoint

Set `coordinate_mode: gps` in the commander's ROS parameters. Use decimal
degrees for latitude and longitude. This is a waypoint excerpt. Replace the
coordinates with a surveyed location for your route.

```xml
<NavigateToRoom label="Yard gate" latitude="33.1998772955"
                longitude="-86.2997815670" yaw_true_north_deg="90"/>
```

A true-north bearing is clockwise from true north (90° is east).
`yaw_map_frame_deg` is counterclockwise from map +X. In XY mode the
waypoint uses `x_map_frame_m` and `y_map_frame_m` in metres. Treat map-frame
coordinates recorded alongside GPS coordinates as reference data when GPS
mode is active. Projection must succeed for a GPS stop. If the service is
unavailable, the commander retries rather than sending the recorded XY as
the geographic goal.

## Run Dragger in Test Patrol World

In a built Articubot workspace, start Dragger and its docking stack:

```bash
cd ~/robot_ws
source install/setup.bash
ros2 launch articubot_one dragger.launch.py \
  use_sim_time:=true enable_docking:=true wifi_version:=off \
  robot_world:=test_patrol_world \
  docking_catalogue:="$HOME/robot_ws/src/articubot_one/robots/dragger/config/docking_test_world_sim.yaml"
```

Once Nav2 and geographic projection are ready, start the commander in
another sourced terminal from `~/robot_ws`:

```bash
ros2 run turtlebot3_autonomous_patrol patrol_commander --ros-args \
  --params-file src/articubot_one/robots/dragger/config/patrol_sim.yaml
```

The profile loads `point_1` to `point_4`. The companion environment uses a
150 × 150 m empty planning map and puts lidar obstacles into live costmaps.
Compare the authored geographic coordinates and the resolved map goals
after a localization restart. The former stay fixed while the projected
goals can move with the map alignment.
[Dragger simulation setup](https://github.com/slgrobotics/articubot_one/blob/lyrical/robots/dragger/README.md#run-in-test-patrol-world)

## Verify the projected route

In RViz choose fixed frame `map`, add a **MarkerArray** display for
`/patrol/stop_markers`, and choose **Reliable** and **Transient Local** QoS.
Compare the displayed markers with the intended locations before evaluating
the route. The stop service reports authored coordinates and available
resolved `goal_xy` separately. MCP may use `/toLL` to derive a true-north
heading for a map-frame heading. [ROS interfaces](INTERFACES.md)

The docking catalogue has its own coordinate mode. A GPS patrol route
does not select GPS docking for you. [Dock configuration](DOCKING_AND_CHARGING.md)
