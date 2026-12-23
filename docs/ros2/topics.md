---
title: ROS 2 Topics
description: Topic producers, actual consumers, frame conventions and conditional dashboard subscriptions.
---

# ROS 2 topics

These are resolved source names for the [normal launch](launch-system.md).
Short type names below omit `msg/`. Timers, socket cadence and message delivery
are separate; see [sensor freshness](../devices/sensors.md).

<a id="active-topics"></a>
<a id="tf-frames"></a>

## Measurements and localization

| Topic | Type / frame | Producer → selected consumers |
|---|---|---|
| `/odom` | `nav_msgs/Odometry`, `odom` with child `base_link` | Bridge → controller, watchdog, dock manager, optional web bridge. AMCL uses the odometry **transform**. |
| `/scan` | `sensor_msgs/LaserScan`, `laser_frame` | Bridge → AMCL, both costmaps, Collision Monitor, watchdog, web bridge |
| `/sonar` | `sensor_msgs/PointCloud2`, `base_link` | Bridge → Collision Monitor and dock manager, not the planning costmaps or web scan stream |
| `/battery` | `sensor_msgs/BatteryState` | Bridge → watchdog, controller feedback and web bridge |
| `/diagnostics` | `diagnostic_msgs/DiagnosticArray` | Bridge → monitoring and web bridge. Inspect individual status entries. |
| `/patrolbot/base_state` | `patrolbot_interfaces/BaseState` | Bridge → watchdog, feedback, dock manager and compatible web bridge |
| `/patrolbot/dock_readiness` | `patrolbot_interfaces/DockReadiness` | Dock manager → local observers every 0.5 s. Check `blocking_reason`, not just presence. |
| `/map` | `nav_msgs/OccupancyGrid`, `map` | Map server → AMCL, static layer and optionally web bridge |
| `/initialpose` | `geometry_msgs/PoseWithCovarianceStamped` | Bridge map operation or authorized dock initializer → AMCL and recovery observers |
| `/amcl/accepted_initial_pose` | `geometry_msgs/PoseWithCovarianceStamped` | Patched AMCL → bridge seed matching; not the estimated pose |
| `/amcl_pose` | `geometry_msgs/PoseWithCovarianceStamped` | AMCL → bridge, dock manager and web bridge |
| `/plan` | `nav_msgs/Path` | Planner visualization → web bridge. Does not carry action identity. |
| `/patrolbot/navigation_path` | `patrolbot_interfaces/NavigationPath` | Patched navigators → goal-aware observers. Compare the [path lookup services](services.md#navigation-and-map-services). |

Bridge scan and sonar use sensor-data QoS. Odometry, battery, diagnostics and
base state use depth 10. The dashboard requests sensor QoS for scans, reliable
depth 10 for ordinary telemetry and reliable transient-local depth 1 for map
and AMCL pose. Verify actual offered/requested compatibility, including any
overrides. A retained map or pose is not freshness evidence.

<a id="the-cmd_vel-chain-at-a-glance"></a>
<a id="configured-but-unused-mux-inputs"></a>

## Motion and operator evidence

| Topic | Producer → consumer | Meaning |
|---|---|---|
| `/joy`, `/joy/set_feedback` | `joy_node` → manual policies; controller feedback → `joy_node` | `sensor_msgs/Joy` and `JoyFeedback` |
| `/input/nav_controller`, `/input/nav_behavior`, `/input/docking` | Controller, behavior server, guarded turn bridge → `nav_command_mux` | Automatic candidates |
| `/cmd_vel_nav` → `/cmd_vel_smoothed` → `/input/navi` | Navigation mux → Nav2 smoother → Collision Monitor → final mux | Filtered automatic path |
| `/input/safety_controller`, `/input/undock_turn`, `/input/joy`, `/input/teleop` | Watchdog, bridge, joystick, enabled web teleop → `cmd_vel_mux` | Competing inputs; `/input/switch` is configured without a confirmed normal producer |
| `/cmd_vel_out`, `/cmd_vel` | Final mux → final smoother → hardware bridge | Selected then smoothed velocity |
| `/patrolbot/manual_active`, `/patrolbot/web_teleop_active` | Joystick and web teleop → bridge | Separate `std_msgs/Bool` activity indications, not velocity |
| `/patrolbot/web_teleop_session_active` | Web bridge → robot bridge | Session ownership can outlive an individual velocity |
| `/patrolbot/manual_sensors_ready`, `/patrolbot/manual_undock_active` | Robot bridge → local safety/manual logic | Sensor substitution evidence and departure ownership are separate |

Velocity edges use `geometry_msgs/Twist`: linear x in m/s and angular z in
rad/s. Their [priorities and timeouts](../safety/safety-chain.md#arbitration-and-obstacle-handling)
apply to the selector that consumes them, not to every hop.

<a id="inactive-topics-legacy-rosaria2-path-only"></a>
<a id="inspecting-topics-live"></a>

## Resolving dynamic names

Check the launch remaps against robot `ros2_ws/src/patrolbot_navigation/config/nav2_params.yaml`
and `ros2_ws/src/patrolbot-launch/param/defaults/mux.yaml`. For dashboard
subscriptions, `ros2_ws/src/patrolbot_web_bridge/patrolbot_web_bridge/bridge_node.py`
uses `topic_*` parameters. Standard robot Compose passes URL and token inline,
not the dashboard example YAML. `contracts/web-teleop.json` defines the shared
manual channel. Action status subscriptions derive from each action name plus
`/_action/status`; status is not a terminal result. Namespaces, effective
overrides, discovery and live endpoint counts remain runtime checks.
