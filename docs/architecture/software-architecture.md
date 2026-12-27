---
title: Software Architecture
description: Trace the Pi ROS 2 graph, velocity decisions, actions, transforms and Nav2 process boundaries.
---

# Software architecture

<a id="layers-of-responsibility"></a>

The Pi has two bridges with different jobs. `patrolbot_bridge` owns the hardware
session. The optional `patrolbot_web_bridge` presents selected ROS data and
operations to the [dashboard](data-flow.md#robot-to-dashboard-communication).
Only the first can send a drive request to the SBC.

## The ROS 2 graph

This is a source view of the [standard launch](execution-flow.md), not a live
topic dump. Arrows follow the direction of data or requests. Related processes
are grouped; the return path to the hardware bridge closes the drive loop.

```mermaid
flowchart TB
    B["patrolbot_bridge"]
    Map["map_server"] -->|/map| A["AMCL"]
    B -->|/scan and odometry TF| A
    A -->|map to odom TF| Nav["Nav2 · planner, controller and behaviors"]
    Map -->|/map| Nav
    B -->|/scan and /odom| Nav
    Nav -->|controller or behavior| NM["nav_command_mux and velocity_smoother"]
    NM -->|/cmd_vel_smoothed| C["collision_monitor"]
    B -->|/scan and /sonar| C
    C -->|/input/navi| M["cmd_vel_mux"]
    J["joy_node"] -->|/joy| T["patrolbot_joy_teleop"]
    T -->|/input/joy| M
    W["Optional web bridge"] -->|/input/teleop| M
    B -->|sensor and base state| S["patrolbot_safety_watchdog"]
    S -->|/input/safety_controller| M
    D["patrolbot_dock_manager"] -->|undock actions| B
    B -->|/input/undock_turn| M
    M -->|/cmd_vel_out| F["teleop_velocity_smoother"]
    F -->|/cmd_vel| B
```

### Who publishes and who listens?

| Producer | Output | Principal consumers |
|---|---|---|
| `patrolbot_bridge` | `/odom` (`Odometry`), `/scan` (`LaserScan`), `/sonar` (`PointCloud2`) | Odometry feeds motion tracking; AMCL and costmaps use the scan. Collision Monitor uses scan and rear sonar. See [publication checks](data-flow.md#inbound-sensor-data). |
| `patrolbot_bridge` | `/battery`, `/diagnostics`, `/patrolbot/base_state` | The watchdog reads battery and base state. The dock manager reads base state alongside sonar and odometry. The web bridge can forward hardware state and diagnostics. |
| `map_server`, `amcl` | `/map` (`OccupancyGrid`), `/amcl_pose` (`PoseWithCovarianceStamped`) | AMCL and the global costmap consume the map. The hardware bridge and dock manager check pose evidence. |
| `planner_server`, `controller_server`, `behavior_server` | Path visualization on `/plan`, controller and behavior velocity inputs | The behavior tree (BT) coordinates planning and following through actions. The navigation mux selects a velocity; `/plan` alone does not identify an active goal. |
| `joy_node`, `patrolbot_joy_teleop` | `/joy`, then `/input/joy` and `/patrolbot/manual_active` | Teleop interprets the gamepad. The final mux receives velocity, while the hardware bridge checks manual activity separately. `patrolbot_controller_feedback` handles controller feedback. |
| `patrolbot_safety_watchdog` | Zero `Twist` on `/input/safety_controller` during a hold | The final mux prioritizes this over drive inputs. The watchdog checks sensor freshness, battery and base health. |
| `patrolbot_dock_manager` | `/patrolbot/dock_readiness` and, for authorized pose initialization, `/initialpose` | Clients can observe departure readiness. AMCL receives a pose seed; the bridge monitors localization recovery. |

## The `cmd_vel` arbitration chain

A multiplexer (mux) selects one active velocity source. PatrolBot makes this
decision twice because automatic movement has a separate collision-filtering path.

1. **Navigation.** `nav_command_mux` selects `/input/nav_controller`,
   `/input/nav_behavior` or the guarded `/input/docking` channel. Its
   `/cmd_vel_nav` passes through `velocity_smoother` to `/cmd_vel_smoothed`.
   `collision_monitor` can stop this motion before publishing `/input/navi`.
2. **Mobile base.** `cmd_vel_mux` selects among fresh inputs. Default priorities
   descend from safety (10), guarded undock turn (9), joystick (8), web teleop
   (7), a configured switch slot (6), to navigation (5). A slot does not prove
   a running publisher. Manual inputs join **after** Collision Monitor.
3. **Final smoothing.** `teleop_velocity_smoother` consumes `/cmd_vel_out` and
   publishes `/cmd_vel` for the bridge. Despite its name it also handles
   navigation and protective zeros. A software hold is not a physical E-stop.
4. **Admission.** The bridge checks motion ownership, origin and laser state.
   A fresh manual source can operate under separate sensor checks without a
   localized map pose. The SBC still requires confirmed dock clearance, motors
   enabled, laser ready, no conflicting operation, no E-stop or critical fault
   and no blocking directional bumper. Its ordinary drive envelope is ±0.30 m/s
   and ±1.20 rad/s; upstream limits may be lower.

For example, joystick takeover requests cancellation of navigation. A pending
cancellation can keep a zero input active. The mux cannot tell whether a goal
has finished, and enabling motor power cannot override a drive refusal.

## Actions and services

Actions represent work with feedback and a terminal result. Services answer a
specific request. Neither the presence of an endpoint nor acceptance of an
action establishes a physical outcome.

| Endpoint | Owner and purpose |
|---|---|
| `/navigate_to_pose`, `/navigate_through_poses` | Nav2 `bt_navigator` coordinates planning, following and recoveries. The standard configuration uses NavFn and Regulated Pure Pursuit. |
| `/patrolbot/localize_on_map` | Bridge action to validate a map and seed, manage navigation holds and check localization. A map can change even when localization fails. |
| `/patrolbot/initialize_dock_pose` | Dock manager service for an explicit dock pose seed. Charging alone does not initialize AMCL. |
| `/patrolbot/undock` | Dock manager action. Calls bridge actions `/patrolbot/hardware_undock` for SBC separation and `/patrolbot/undock_turn` for the guarded turn. The manager does not publish drive velocity. |
| `/patrolbot/motor_enable`, `/patrolbot/motor_disable`, `/patrolbot/charge_release`, `/patrolbot/set_lidar_power`, `/patrolbot/dock_reset` | Bridge services for distinct hardware operations. Dock reset concerns the dock observer, not a host restart. |
| `/patrolbot/tuning` | Bridge service for configuration readback and status. |

The `/input/docking` slot supports the bridge's guarded turn logic. It is not
evidence that an automatic docking server is running. See [charging and
departure](hardware-architecture.md#battery-and-charging).

## The TF tree

ROS transforms (TF) relate positions in different coordinate frames. Read the
transforms from the global frame down to the laser:
**`map` → `odom` → `base_link` → `laser_frame`**.

| Transform | Broadcaster | Meaning |
|---|---|---|
| `map → odom` | AMCL | Aligns local odometry with a known map. A loaded map alone does not produce a trusted alignment. |
| `odom → base_link` | `patrolbot_bridge` | Local robot pose for the current origin. A 50 Hz timer can broadcast the last accepted pose while fresh. It stops refreshing stale data. |
| `base_link → laser_frame` | `laser_static_tf` in navigation launch | Configured translation `(0.037, 0, 0.2)` m and roll π radians for the inverted scanner. This is roll, not yaw. |

If `/odom` is fresh but the robot cannot be placed on the map, check the first
link and the current odometry origin. If the scan appears mirrored, check the
last link and the display's scan conversion. Sonar points are already expressed
in `base_link`.

## The composed Nav2 process { #the-composed-nav2_container-and-why-composition-is-mandatory }

<a id="startup-ordering-inside-the-container"></a>

The normal launch loads localization and navigation components into one
`nav2_container` process. These include the map server, AMCL, planner, controller,
path smoother, route and behavior servers, velocity smoother, Collision Monitor,
BT navigator, waypoint follower and two lifecycle managers. The navigation mux
and dock manager run separately. Composition groups failures as well as work.

### Crash handling: tear down, don't respawn

<a id="reliability-properties"></a>

Restarting the process alone would leave an empty component container because
the load actions would not replay. The exit handler shuts down the navigation
launch so its supervisor can restart the complete role. The separately launched
joystick and watchdog do not depend on this process staying alive.

### The large-map problem

Loading the map and inflating costmaps compete for resources. The launch limits
image-processing threads, starts localization first and delays navigation. Both
lifecycle managers set `bond_timeout` to zero, so a missing bond timeout is not
evidence of health. See [staged activation](execution-flow.md#nav2-staged-activation)
for the image and readiness dependencies.

## Source trail

Under `ros2_ws/src/` in the [robot repository](overview.md#source-revisions):

- **Process boundaries and Nav2 edges:** `patrolbot_navigation/launch/` contains
  `bringup.launch.py`, `patrolbot_localization_launch.py`, `patrolbot_navigation_launch.py`
  and `manual_control.launch.py`. Read remaps with `patrolbot_navigation/config/nav2_params.yaml`.
- **Final mux and smoothing:** `patrolbot-launch/param/defaults/mux.yaml`,
  `patrolbot-launch/launch/smoother.xml` and `patrolbot_navigation/scripts/patrolbot_safety_watchdog.py`.
- **State and actions:** `patrolbot_bridge/patrolbot_bridge/bridge_node.py`,
  `map_runtime.py` and `undock_turn.py` beside it,
  `patrolbot_dock_manager/patrolbot_dock_manager/dock_manager.py` and the
  `msg/`, `srv/` and `action/` definitions in `patrolbot_interfaces/`.

The final drive checks are outside ROS, in `hardware/patrolbot_hw_server/protocol.cpp`
and `hardware/patrolbot_hw_server/patrolbot_server.cpp`.
