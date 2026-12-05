# Troubleshooting

Start with the commander's status and behavior-tree log. Keep the Nav2
logs for the same time window when investigating a rejected goal or dock.

```bash
ros2 topic echo /patrol/status
ros2 topic echo /bt_log
ros2 action list -t
```

| Symptom | Likely cause | What to check |
| --- | --- | --- |
| Simulator launch reports `Package 'turtlebot3_gazebo' not found` | The bundled TurtleBot3 bringup dependency is missing from the sourced environment | Resolve `ros2 pkg prefix turtlebot3_gazebo` before launching the bundled world. For Seggy or Dragger use the Articubot bringup instead. |
| Commander exits with `No bt_xml_path parameter set` | The parameter file did not supply a tree path | Check the `patrol_commander` YAML key and the command's `--params-file`. |
| Robot can drive in RViz but no patrol status appears | Only the navigation stack is running, or patrol failed to load | Check for `/patrol_commander`, inspect its startup logs, and verify the XML path. |
| Standalone demo starts but goals fail | Nav2 lifecycle nodes are inactive or AMCL is misaligned | Check lifecycle state and compare the laser to the map in RViz. Review every node listed in the lifecycle manager configuration. |
| `waiting_for_battery` before travel | Preparation is enabled and no acceptable battery sample arrived | Check the battery topic, `present`, normalized fraction, and freshness. |
| Low battery holds the bundled demo | The demo has no dock candidates | Try a full simulated reading to clear the latch, or use a profile connected to a docking stack. |
| Dock goal rejected or repeatedly retried | Dock ID, action server, staging, or detector mismatch | Compare the configured ID with the running catalogue. Follow the dock stage and retry count and inspect the docking-server log. |
| Dock reached, charging never confirmed | Missing battery or simulated recharge feedback | Check the battery's power-supply status and sample age. In simulation verify the recharge bridge and `use_sim_time`. |
| GPS stops never resolve | Localization projection is unavailable or invalid | Check `/fromLL`, localization and TF. Compare authored and resolved coordinates in the stop list. |
| Stop markers are missing | QoS mismatch, wrong frame, or unresolved waypoints | Use Reliable and Transient Local with fixed frame `map`. Check the status of the projection service for GPS. |
| Task fails or never reports progress | Executable or catalogue mismatch, malformed output, or timeout | Check the installed executable and stop key. Look for `RunPatrolTask` in the log and inspect process exit and JSON output. |
| Route stays paused after a one-off action | The command preserved pause, or the commander cannot confirm that motion stopped | Read `motion_owner`, `pause_context`, and `hold_reason`. Finish any external motion before handing control back. |
| MCP connects but status is stale or absent | Different ROS domain, discovery settings, or an inactive commander | Compare environments and check whether `ros2 topic echo /patrol/status` works where the adapter runs. |
| MCP shows no optional task tools | Missing tool catalogue generator or task presets | Call `/patrol/list_tools` and read its diagnostic. Verify the Articubot setup and the commander's task file. |

For exact names and types, see [ROS interfaces](INTERFACES.md).

For Articubot docking, identify the failed stage before changing patrol
settings. A staging navigation failure, a dock pose or TF failure during
alignment, and missing charging feedback have different remedies. Use the
detector and docking-server diagnostics alongside `/bt_log`.
[Articubot docking diagnostics](https://github.com/slgrobotics/articubot_one/wiki/Docking-in-ROS2#diagnose-common-problems)
