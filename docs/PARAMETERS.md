# Parameters and behavior-tree ports

## Commander parameters

Set these under `patrol_commander.ros__parameters` in a ROS parameter YAML
file. The table gives the code defaults. The [demo launch](../launch/nav_launch.py)
sets `use_sim_time: true` and installs a path to `config/patrol_bt.xml`.

| Parameter | Default | Effect |
| --- | --- | --- |
| `bt_xml_path` | Empty | Required at startup. Path to the mission tree XML. |
| `coordinate_mode` | `xy` | Select `xy` or `gps` for route targets. |
| `use_sim_time` | `false` | Use the ROS simulation clock. Match the rest of the robot stack. |
| `patrol_tasks_file` | Empty | Task catalogue used by stop tasks and travel preparation. |
| `patrol_docks_file` | Empty | Dock selection and recharge settings. An empty file parameter leaves no configured dock candidates. |
| `low_battery_threshold` | `0.20` | A valid fraction strictly below this latches charge required. |
| `full_battery_threshold` | `1.0` | A fraction at or above this clears the default charge requirement. A `FULL` battery report can also clear the latch. |
| `require_nav2_preparation` | `false` | Enable the configured `prepare_for_nav2` task and make battery checks wait for their first accepted reading before the tree starts. |

The thresholds must satisfy `0 <= low < full <= 1`. The battery freshness
flag uses a 10-second window. State-of-charge percentages shown in status
use 0–100. Load changes by restarting the commander with the revised
parameter file and catalogues.

Illustrative minimal parameter file. Replace the tree path with your own:

```yaml
patrol_commander:
  ros__parameters:
    bt_xml_path: /home/robot/patrol/route.xml
    coordinate_mode: xy
    use_sim_time: false
```

## Articubot profile overrides

| Profile | Coordinate mode | Low / full thresholds | Travel preparation |
| --- | --- | --- | --- |
| [Seggy Four Rooms](https://github.com/slgrobotics/articubot_one/blob/lyrical/robots/seggy/config/patrol_sim.yaml) | `xy` | `0.88` / `0.89` | Enabled |
| [Dragger Test Patrol World](https://github.com/slgrobotics/articubot_one/blob/lyrical/robots/dragger/config/patrol_sim.yaml) | `gps` | `0.88` / `0.89` | Disabled |

Both profiles use simulation time and load their own tree, task catalogue,
and dock file. The narrow threshold band belongs to the simulation
profiles. Use the hardware profile for the physical robot.

## Behavior-tree ports

| Node | Ports | Meaning |
| --- | --- | --- |
| `PatrolRoute` | `stops` | Unique whitespace-separated stop IDs, one per route child, in order. |
| `NavigateToRoom` | `x_map_frame_m`, `y_map_frame_m`, `yaw_map_frame_deg`, `latitude`, `longitude`, `yaw_true_north_deg`, `label` | Goal position and optional heading according to the coordinate mode, plus a human-readable label. |
| `DetectObject` | `target`, `object_pose` | Match a string (default `box`) and write a demo pose to an output port. |
| `ApproachObject` | `target_pose` | Read an inspection pose, typically via a blackboard binding. |
| `RunPatrolTask` | `stop` | Key in the task catalogue. |

See [GPS patrol](GPS_PATROL.md) for goal units, [stop tasks](STOP_TASKS.md)
for task entries, and [docking and charging](DOCKING_AND_CHARGING.md)
for dock settings. The Nav2 and SLAM settings in [config](../config/) are
configuration for the demo stacks.
