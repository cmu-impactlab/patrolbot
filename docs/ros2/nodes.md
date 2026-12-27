---
title: ROS 2 Nodes
description: Identify node owners, dependencies and what to inspect when an output is missing.
---

<a id="node-host-summary"></a>

# ROS 2 nodes

The [graph](../architecture/software-architecture.md#the-ros-2-graph) shows
data direction. The [launch map](launch-system.md) identifies the process that
must exist. Names here assume the supplied root namespace and remaps.

<a id="bridge"></a>

## patrolbot_bridge

`patrolbot_bridge/bridge_node` is a single node with socket workers, a
multithreaded executor and separate operation owners. A responsive service
does not prove that a particular publisher worker is healthy. Compare
`/patrolbot/base_state` validity, `/odom` continuity and `/scan` acquisition
age before tracing [bridge internals](../packages/patrolbot_bridge.md).

<a id="mobile-base-patrolbot-launch"></a>

## Mobile base

<a id="twist_mux"></a>
<a id="teleop_velocity_smoother"></a>
<a id="teleop-and-tf-patrolbot_navigation"></a>
<a id="joy_node"></a>
<a id="patrolbot_controller_feedback"></a>
<a id="patrolbot_safety_watchdog"></a>

| Node | Required input | Output or responsibility |
|---|---|---|
| `cmd_vel_mux` | Fresh prioritized inputs | One selected `/cmd_vel_out` |
| `teleop_velocity_smoother` | Selected velocity and active lifecycle | Final `/cmd_vel`, including automatic commands |
| `joy_node` | Input device exposed to bringup | `/joy`; consumes `/joy/set_feedback` |
| `patrolbot_controller_feedback` | Gamepad, base and sensor state | Haptic feedback; no drive authority |
| `patrolbot_safety_watchdog` | Scan, odometry, battery, base validity, manual sensor evidence and selected command | Protective zero on `/input/safety_controller`; see [policy](../safety/safety-chain.md) |

### lifecycle_mgr.py

`lifecycle_manager_script` checks state and holds before restoring the **final**
smoother. This differs from the Nav2 lifecycle managers. Inspect the
[transition service](services.md#velocity-smoother-lifecycle-transition).

### patrolbot_joy_teleop

`/joy` drives deadman, trim, direction and cancellation decisions. Launch remaps
`/cmd_vel_joy` to `/input/joy`. `/patrolbot/manual_active` supplies separate
evidence to the bridge. A missing gamepad message and an unresolved navigation
cancellation have different effects on the priority slot.

## Nav2 composed in nav2_container { #nav2-composed-in-nav2_container }

| Group | Components | Dependency to inspect |
|---|---|---|
| Localization | `map_server`, `amcl`, `lifecycle_manager_localization` | Loaded map, accepted seed, newer scan, local TF and estimated `map → odom` |
| Planning | `planner_server`, `smoother_server`, `route_server` | Global costmap and selected action; a loaded server need not be called by the current tree |
| Execution | `bt_navigator`, `controller_server`, `behavior_server`, `waypoint_follower` | Active goal, local costmap, progress and cancellation state |
| Automatic velocity | `velocity_smoother`, `collision_monitor` | `/cmd_vel_nav`, `/cmd_vel_smoothed`, sensor freshness and `/input/navi` |
| Management | `lifecycle_manager_navigation` | Configure-only startup and subsequent activation depend on the selected overlay |

<a id="patrolbot_dock_manager"></a>

The separate `nav_command_mux` feeds the automatic smoother.
`patrolbot_dock_manager` consumes typed state, sonar, odometry, pose and action
status. It publishes readiness and requests [child actions](actions.md#patrolbot-undock),
not wheel commands. No automatic docking server appears in this launch.

### laser_static_tf

`patrolbot_navigation/launch/bringup.launch.py` starts this publisher separately.
It supplies the fixed `base_link → laser_frame` edge, not proof of a live scan.
Verify the [transform chain](../architecture/software-architecture.md#the-tf-tree).

## Optional web client

`patrolbot_web_bridge` is dashboard-owned. The Compose profile supplies a
separate image and mounted source. Its ROS endpoints depend on installed types,
capability flags and available servers. Verify publisher identities and matched
quality of service (QoS) against [topics](topics.md) before assuming parity.
