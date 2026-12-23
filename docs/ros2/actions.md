---
title: ROS 2 Actions
description: Navigation, map and departure action contracts, ownership and result interpretation.
---

# ROS 2 actions

<a id="sending-a-goal"></a>

Track a goal through submission, acceptance, feedback, cancellation and terminal
result. A goal handle identifies an accepted goal. A dashboard command ID or the
last visible path is not a substitute for that handle.

<a id="primary-navigation-actions"></a>
<a id="sub-actions-used-by-the-behavior-tree"></a>

## Navigation

| Action | Server | How the normal path uses it |
|---|---|---|
| `/navigate_to_pose`, `/navigate_through_poses` | `bt_navigator` | `NavigateToPose` and `NavigateThroughPoses` use separate configured behavior trees. The dashboard goal path uses single-pose navigation. |
| `/compute_path_to_pose`, `/compute_path_through_poses` | `planner_server` | Compute a global path for the tree |
| `/follow_path` | `controller_server` | Follow the path and check progress; sends velocity to the first mux |
| `/backup`, `/spin`, `/wait` | `behavior_server` | Recovery actions. `Spin` also participates in the managed turn; `BackUp` does **not** separate charging contacts. |
| `/follow_waypoints` | `waypoint_follower` | Separate waypoint interface; loading this component does not establish a running patrol routine |

<a id="failure-modes"></a>

These actions use `nav2_msgs/action/` types. Check lifecycle state and the
[execution trace](../internals/state-machines.md) before interpreting an
unavailable server as a transport fault.

## Localization

`/patrolbot/localize_on_map` is the hardware bridge's `LocalizeOnMap` action.
The goal carries `request_id`, `map_id`, `map_revision`, pose, `measured_pose`
and `operator_authorized`. Feedback identifies the stage and active map.
The result independently reports `code`, `map_activated`, `localized` and the
active ID/revision. A canceled request can leave the new map installed.
Reconcile the result with `BaseState` before placing another pose.

## PatrolBot undock

| Endpoint and type | Owner and input | Feedback and terminal evidence |
|---|---|---|
| `/patrolbot/undock` · `Undock` | Dock manager; dock ID, reverse distance (m), speed (m/s), validation and operator authorization | Manager phase, ages, remaining time; check `success`, `physically_clear`, `final_dock_state`, `manual_recovery_required` and motor state |
| `/patrolbot/hardware_undock` · `HardwareUndock` | Bridge; `clearance_distance` (m), `reverse_speed` (m/s), `maximum_duration` (s), `validation_mode` | SBC phase, distance, lateral error (m), heading error (rad), release attempts and rear range. Result includes clearance and session generation. |
| `/patrolbot/undock_turn` · `UndockTurn` | Bridge; previous hardware **ROS goal UUID**, `session_generation`, `target_yaw` (rad) | `radians_traveled`, result code and success. Requires an owned handoff. |

The bridge creates a separate wire UUID for `UNDOCK`. Do not pass that UUID
as the hardware ROS goal ID. The manager checks stationary clearance and
session continuity before requesting the turn. The controller Start-button
path uses `MANUAL_UNDOCK` instead. Neither path requires an AMCL refresh to
finish. Validation mode can move the base [beyond the initial clearance request](../internals/state-machines.md#interpreting-the-reverse-trace).
Automatic `dock_robot` and generic
`undock_robot` servers are absent from the standard launch.

## Result codes are local to each type

| `patrolbot_interfaces/action/` | OK | Canceled | Timeout | Example of a distinct failure |
|---|---:|---:|---:|---|
| `LocalizeOnMap` | 0 | 3 | 4 | 5 = `SEED_INNOVATION_REJECTED` |
| `Undock` | 0 | 9 | 10 | 7 = `COMMAND_PATH_FAILED` |
| `HardwareUndock` | 0 | 13 | 5 | 14 = `HARDWARE_PROFILE_UNCOMMISSIONED` |
| `UndockTurn` | 0 | 4 | 5 | 3 = `MOTION_FAILED` |

`dock_manager.py::_undock_result_code` maps a child `SENSOR_BLOCKED` to
`SENSOR_FAILED` and `HARDWARE_PROFILE_UNCOMMISSIONED` to `PRECHECK_FAILED`.
A child cancellation after bridge revocation can become `SAFETY_FAULT` if the
parent caller did not cancel. Missing child results can become `MOTION_FAILED`
even when displacement is unknown.

Read the ROS terminal status **and** the typed result. Neither a timeout nor
an accepted cancellation establishes physical rest. Inspect the original
definitions in [`ros2_ws/src/patrolbot_interfaces/action/`](https://github.com/cmu-impactlab/patrolbot/tree/f0ab9ee72b3a341d11c8343b275c774dd23a0a4d/ros2_ws/src/patrolbot_interfaces/action)
and compare the [wire codes](../reference/wire-protocol.md#status-codes).
The call sites are `patrolbot_dock_manager/patrolbot_dock_manager/dock_manager.py`
and `patrolbot_bridge/patrolbot_bridge/{bridge_node,map_runtime,undock_turn}.py`
under `ros2_ws/src/`. Verify actual server availability, result delivery and
authority release on the installed pair.
