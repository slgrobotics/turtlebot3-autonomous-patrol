# Docking and charging

## Connect the docking stack

Run Nav2 docking with the detector and the robot's battery source. First
verify that the dock IDs and docking configuration work with the running
stack. Patrol Commander selects the dock and supervises charging. Nav2
handles the dock and undock actions.

Set the commander's `patrol_docks_file` to a YAML file like the illustrative
example below. Replace the catalogue paths and dock ID with the running
stack's values.

```yaml
docks:
  docking_catalogue: /home/robot/config/dock_detector.yaml
  docking_params_file: /home/robot/config/docking_nav2.yaml
  simulate_dock_recharge: false
  dock_selection_strategy: priority
  dock_candidates:
    - dock_id: bay_a
      max_dock_retries: 2
```

The catalogue is read from `dock_detector.ros__parameters`. It needs a
nonempty `docks` mapping and may declare `coordinate_mode` (`xy` by
default) and `expected_frame` (`map` by default). For XY docks provide
`x_map_frame_m`, `y_map_frame_m`, and `yaw_map_frame_deg`. GPS dock staging
comes from the detector’s [resolved staging topic](INTERFACES.md#topics). Candidate IDs must be unique and
present in the catalogue. For XY staging with `closest`, provide the
docking-server parameters, including its `lidar_dock` offsets.

| Strategy | Selection |
| --- | --- |
| `priority` | Use the listed order. This is the default. |
| `random` | Shuffle the order for a charge cycle. |
| `closest` | Rank by planned path length to the staging pose. A candidate without a usable staging pose or path is skipped for that pass. |

A candidate may specify `dock_retry_pose: [x, y, yaw]` in map metres and
radians for a navigation step before retrying. `max_dock_retries` counts
additional attempts (default 0) for recoverable failures after an accepted goal.
Goal rejections have their own backoff. Enable `simulate_dock_recharge`
only with `use_sim_time: true` and a simulator wired for the recharge
topics. Relative file paths resolve from the working directory.

## Follow a charge cycle

1. When a valid battery reading drops below the low threshold, the battery
   branch takes priority and interrupts patrol. It waits for motion handoff.
2. The commander selects an eligible dock and requests docking. It may
   retry or try another candidate. If none succeeds, inspect the hold reason
   and dock stages before issuing further commands.
3. Once docked it waits for charging confirmation and the target charge.
   Automatic charging uses the configured threshold or a `FULL` report.
4. The commander undocks before retrying the interrupted route stop. An
   on-demand charge can instead stay docked until a resume command.

```bash
ros2 topic echo /patrol/status
ros2 topic echo /bt_log --field data | grep --line-buffered -E 'CheckBattery|ChargeBattery'
```

If automatic charging has no configured candidates, low battery can hold
the route. If stopping or undocking cannot be confirmed, the commander
can also keep patrol held. Check [troubleshooting](TROUBLESHOOTING.md)
for the next diagnostic.

## Articubot profiles and recorded results

The Seggy and Dragger simulation profiles both list `sim_v_bay` and
`sim_trapezoid_bay`, randomize selection, and enable simulated recharge.
Seggy's Four Rooms catalogue contains XY priors, while Dragger's Test
Patrol World catalogue contains GPS priors. Use the catalogue paired with
the world and map you launched.
[Seggy dock file](https://github.com/slgrobotics/articubot_one/blob/lyrical/robots/seggy/config/patrol_sim.docks.yaml) ·
[Dragger dock file](https://github.com/slgrobotics/articubot_one/blob/lyrical/robots/dragger/config/patrol_sim.docks.yaml)

Articubot's docking guide separates navigation to a staging pose, lidar
alignment, charging insertion, and undocking. The `battery_state_compat`
node supplies normalized battery data in the Articubot stack. A detected
dock pose alone does not confirm electrical contact.
[Docking sequence and battery compatibility](https://github.com/slgrobotics/articubot_one/wiki/Docking-in-ROS2#charging-insertion)

The companion guide reports one overnight Seggy simulation with 270
waypoint arrivals and 48 completed charge cycles. When the trapezoid
was selected first, it completed five cycles and the V-bay completed the
other 19. The run used the simulated 88%–89% charge band. Treat the
result as evidence for that simulation setup.
[Overnight test report](https://github.com/slgrobotics/articubot_one/blob/lyrical/README_patrol.md#overnight-test-in-sim)
