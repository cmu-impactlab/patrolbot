---
title: ROS 2 Services
description: Hardware, map, lifecycle and configuration service contracts and dependencies.
---

# ROS 2 services

<a id="custom-to-patrolbot"></a>
<a id="legacy-services-rosaria2-not-active"></a>

## Hardware control

`patrolbot_bridge` serves these endpoints. Each request takes a canonical
lowercase UUID string `request_id`. `SetLidarPower` also takes `enabled`.
The shared response fields are `accepted`, `success`, `code`, `message`,
`request_id`, `charge_state`, `motors_enabled`, `estop_pressed`,
`session_generation` and `elapsed_seconds`. Power control adds `state`.

| Under `/patrolbot/` | `patrolbot_interfaces/srv/` | What to verify after the reply |
|---|---|---|
| `motor_enable` | `MotorEnable` | Fresh motor and E-stop state. Neither charging nor stale ROS telemetry alone excludes a request. [Enable is not DRIVE](../devices/actuators.md). |
| `motor_disable` | `MotorDisable` | Stopped motion, disabled flag and any interrupted child operation |
| `charge_release` | `ChargeRelease` | Charge inactive and motors disabled; no automatic separation |
| `dock_reset` | `DockReset` | Observer state and renewed contact or clearance evidence |
| `set_lidar_power` | `SetLidarPower` | Capability, [scanner state and acquisition](../devices/sensors.md#laser-power-and-loss); a command is not electrical readback |

The response carries a **process-local** session generation. Compare it with
fresh `BaseState` and the request ID. Duplicate detection is bounded. An
unconfirmed reply is not a reason to create another operation automatically.
See [admission by state](../safety/safety-chain.md#command-by-state).

<a id="dock-pose-initialization"></a>
<a id="inherited-from-nav2"></a>

## Navigation and map services

| Endpoint | Client and purpose |
|---|---|
| `/patrolbot/initialize_dock_pose` · `InitializeDockPose` | Dock manager checks configured dock identity and operator authorization before publishing a pose and waiting for a newer valid estimate. Compare requested and confirmed poses. It is not an undock precondition. |
| `/map_server/load_map`, `/map_server/map` | Bridge loads and reads back occupancy data. A successful load is not proof that all consumers switched. |
| `/amcl/map_consumed`, `/global_costmap/global_costmap/static_layer/map_consumed` | Bridge checks patched map consumption on both sides of localization. |
| `/amcl/initial_pose_tf_ready`, `/request_nomotion_update` | Check transform readiness before a seed; request an update without commanding physical motion. Neither confirms pose accuracy. |
| `/patrolbot/navigate_to_pose_path`, `/patrolbot/navigate_through_poses_path` · `GetNavigationPath` | Patch 0017 supplies goal-specific lookup: `goal_id` (`unique_identifier_msgs/UUID`) → `active`, `path` (`nav_msgs/Path`). The web client polls the single-goal endpoint. |
| `/lifecycle_manager_navigation/manage_nodes` | Bridge coordinates navigation pause and resume. Check for an unresolved prior request before assuming ownership. |

### Velocity-smoother lifecycle transition

`patrolbot-launch/lifecycle_mgr.py` checks the final smoother via
`/teleop_velocity_smoother/get_state` and requests configuration or activation
through `/teleop_velocity_smoother/change_state` when allowed. An inactive
node can indicate an intentional hold. This is distinct from the navigation
group's lifecycle manager.

## Tuning

`/patrolbot/tuning` uses `RobotTuning`: `payload_json` → `result_json`.
The reachable operations are **read and status**. Inspect operation-level
errors and observation age, not just service completion. See
[configuration ownership](../reference/configuration.md).

## Source trail

Robot [`ros2_ws/src/patrolbot_interfaces/srv/`](https://github.com/cmu-impactlab/patrolbot/tree/f0ab9ee72b3a341d11c8343b275c774dd23a0a4d/ros2_ws/src/patrolbot_interfaces/srv)
defines the custom types. Trace clients and servers under
`ros2_ws/src/patrolbot_bridge/patrolbot_bridge/` in `bridge_node.py`,
`map_runtime.py`, `epoch_runtime.py` and `undock_turn.py`. Compare the
[overlay](launch-system.md#patched-interfaces) with the installed graph.
Existence of a service says nothing about caller permission or readiness.
