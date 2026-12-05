# Tasks at patrol stops

## Attach a task to a stop

Place `RunPatrolTask` after successful navigation. The example uses an
illustrative stop key and coordinates. Declare the same key in
`PatrolRoute` and in the task catalogue selected by `patrol_tasks_file`.

```xml
<Sequence>
  <NavigateToRoom x_map_frame_m="2.0" y_map_frame_m="1.0" label="Yard gate"/>
  <ForceSuccess>
    <RunPatrolTask stop="yard_gate"/>
  </ForceSuccess>
</Sequence>
```

`ForceSuccess` lets this route advance even if the task fails. Use the
wrapper only when that is the intended route policy. The commander runs
the task list in YAML order and stops that list at the first failure.
A stop without a task entry continues immediately.

```yaml
stops:
  yard_gate:
    - name: Rotate once
      executable: "articubot_one patrol_rotate_at_stop.py"
      angle_deg: 360.0
      angular_speed_rad_s: 0.30
      timeout_s: 90.0
      use_sim_time: true
```

This example uses the installed Articubot rotation script. The angle,
speed, timeout, and clock settings are read by that script. Check the task's
own parameters when substituting another executable.

## Implement an executable

The commander resolves `executable` as `package executable` in the sourced
workspace. Each list entry receives the absolute catalogue path, stop key,
and one-based task index as positional arguments. The legacy single-mapping
form receives the path and stop key. Exit 0 for success. Other exit codes
signal failure or cancellation.

For progress, emit one JSON object per stdout line. Use version 1 and one
of `patrol_task_start`, `patrol_task_progress`, or `patrol_task_finish`
for the active stop. An illustrative progress line:

```json
{"event":"patrol_task_progress","version":1,"stop":"yard_gate","name":"Rotate once","elapsed_s":12.0,"percent_complete":55.0,"log":"Rotation in progress"}
```

Decoded log text appears on `/bt_log`. Process exit status determines
success. The commander enforces a five-minute monitoring timeout by
default. Set `enforce_monitoring_timeout: false` on a task that needs
longer, and configure the script's own timeout independently. On
interruption, the commander sends SIGTERM to its process group and can
escalate to SIGKILL. A motion task must stop its commands and confirm its
action has terminated before exiting. Use exit 130 for clean cancellation
and 3 when stop confirmation is missing. An unconfirmed stop is logged.

## Prepare for travel

Enable `require_nav2_preparation` and define a single task under
`stops.prepare_for_nav2` to run an operation such as arm stow before travel.
The preparer waits for the previous navigation stop. An unconfirmed
previous navigation stop holds motion. A preparation task failure is
logged and the requested move can proceed. Design the task contract with
that behavior in mind.

Task tools may also be exposed through MCP when the Articubot tool catalogue
generator provides their schema and the deployment has the required
settings. [MCP control](MCP.md)

## Try Seggy's arm preparation

The Four Rooms task catalogue pairs rotations and named arm operations
with specific stops. With the stock mock action settings, run the mock
server before starting the commander:

```bash
ros2 run turtlebot3_autonomous_patrol patrol_mock_arm.py --duration-s 2
```

The mock accepts `stow`, `wave_hello`, and `point_forward` and sends no
motion commands. To exercise a failed preparation in simulation, restart
the mock with `--outcome abort` and watch `/bt_log`. Preparation failure
is logged and the commander can still proceed. The same task runner can
use a configured stub for an armless deployment or a real controller
with a matching action name and type.
[Arm setup and mock tests](https://github.com/slgrobotics/articubot_one/blob/lyrical/README_patrol.md#prepare-the-arm-for-travel) ·
[Four Rooms task catalogue](https://github.com/slgrobotics/articubot_one/blob/lyrical/robots/seggy/config/patrol_four_rooms_sim.tasks.yaml)
