# How Patrol Commander works

- [Mission and navigation](#mission-and-navigation)
- [A trip through the tree](#a-trip-through-the-tree)
- [Changing the mission while it runs](#changing-the-mission-while-it-runs)
- [What the demo represents](#what-the-demo-represents)
- [On the Articubot robots](#on-the-articubot-robots)

## Mission and navigation

`patrol_commander` loads the XML at `bt_xml_path` and ticks it in its own
process. A background ROS executor handles subscriptions, services, and
action responses. The commander sends individual goals to Nav2. This lets
the mission persist across navigation goals and hold its place when a stop
is interrupted. [Commander main loop](../src/patrol_commander.cpp)

```mermaid
flowchart LR
    Battery["Battery state"] --> Commander["Patrol Commander"]
    Operator["ROS or MCP client"] --> Commander
    Commander --> Nav2["Nav2 navigation and docking"]
    Commander --> Tasks["Stop task processes"]
    Commander --> Status["Mission status and BT log"]
```

## A trip through the tree

The [Four Rooms tree](../config/patrol_bt.xml) uses a reactive sequence so
it checks the battery branch before progressing the route. Each child of
`PatrolRoute` handles one named stop.

| Node | Role in the mission |
| --- | --- |
| `CheckBattery` | Latches charge required below the low threshold and clears it at the full threshold or a valid `FULL` report. |
| `ChargeBattery` | Holds the route while it selects a dock, charges, and undocks. |
| `PatrolRoute` | Advances around the ordered children and handles a named restart. |
| `NavigateToRoom` | Resolves a stop to a map pose and requests `NavigateToPose`. |
| `DetectObject` | Consumes a matching demo string and supplies a fixed inspection pose. |
| `ApproachObject` | Attempts a navigation goal short of the inspection pose. |
| `RecoveryRotate` | Runs the demo's timed velocity recovery. |
| `WaitAndRetry` | Waits two seconds and returns failure so the parent can retry. |
| `RunPatrolTask` | Runs configured executables in sequence when explicitly placed in the tree. |

During normal travel, the inverted detection condition permits navigation.
When the active condition receives a match, the reactive sequence halts
navigation and the fallback can attempt an approach. If travel and approach
fail, the demo tries its rotate-and-wait branch. The retry decorator allows
two attempts, and the outer `ForceSuccess` lets the route advance after
they are exhausted. Check arrivals separately from route advancement.

## Changing the mission while it runs

A named restart changes the active route child once the motion handoff
permits it. The restart action reports success when Nav2 accepts the
replacement goal. Arrival is tracked separately.

A pause grants external motion control only after the commander completes
the handoff. The pause context preserves the interrupted stop for
`continue`. A one-off navigation goal temporarily uses commander-owned
navigation and leaves the route paused afterward. Charge requirements can
interrupt commander-owned travel and tasks. During external control, motion
must be handed back before the commander can dock. If a prior stop cannot
be confirmed, inspect `hold_reason` before issuing another command.
[ROS action contracts](INTERFACES.md#patrol-actions)

## What the demo represents

The bundled tree uses fixed map coordinates and a mock object trigger. It
does not derive inspection poses from a camera. Charging requires a separate
docking stack, and production stop tasks are defined in the robot's own
catalogue. After remapping the world, update the saved map targets or use a
properly configured [GPS route](GPS_PATROL.md).

## On the Articubot robots

Seggy and Dragger supply their own mission XML and Nav2 settings. Seggy's
simulation tree runs arrival tasks, including rotating or calling the
mock arm when the catalogue requests it. Dragger's tree uses projected
GPS goals and its own task catalogue. A route can therefore share the
same mission nodes while using different target coordinates, battery
thresholds, docking catalogues, and motion preparation.
[Seggy tree](https://github.com/slgrobotics/articubot_one/blob/lyrical/robots/seggy/behavior_trees/seggy_four_rooms_patrol_bt.xml) ·
[Dragger tree](https://github.com/slgrobotics/articubot_one/blob/lyrical/robots/dragger/behavior_trees/dragger_test_world_patrol_bt.xml)
