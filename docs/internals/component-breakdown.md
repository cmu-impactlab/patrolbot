---
title: Component Breakdown
description: Component ownership in the standard source profile and boundaries requiring deployment verification.
---

# Component Breakdown

This is a source index. For process ownership and the optional web bridge,
see the [launch map](../ros2/launch-system.md). Local network and relay
setup are host prerequisites; their installed units have not been verified.

<a id="used-the-live-system"></a>

## Standard source profile

| Component | Machine | Role | Documented in |
|---|---|---|---|
| `patrolbot_server` | SBC | ARIA TCP server | [package](../packages/patrolbot_hw_server.md) |
| Host network and serial relay | SBC | External prerequisites | [execution flow](../architecture/execution-flow.md) |
| `patrolbot-server.service` | SBC | run the server at boot | [deployment](../deployment/robot-deployment.md) |
| `patrolbot_bridge` / `bridge_node` | Pi | TCP↔ROS bridge | [package](../packages/patrolbot_bridge.md) |
| `patrolbot_navigation` (launch, params, maps) | Pi | Nav2 stack | [package](../packages/patrolbot_navigation.md) |
| `patrolbot_localization_launch.py` / `patrolbot_navigation_launch.py` | Pi | patched Nav2 launches (`bond_timeout: 0.0`) | [launch](../ros2/launch-system.md) |
| `second_map.{pgm,yaml}` | Pi | Default Floor 2 catalog entry, 3192×2205 at 0.075 m/px | [package](../packages/patrolbot_navigation.md) |
| `cmuq_1st_floor.{pgm,yaml}` | Pi | active selectable Floor 1 catalog entry | [floor maps](../deployment/floor-maps.md) |
| `patrolbot_interfaces`, `patrolbot_dock_manager` | Pi | typed contracts and guarded undock; no automatic dock-in | [packages](../packages/package-overview.md) |
| `patrolbot_joy_teleop.py` | Pi | XInput teleop | [node](../ros2/nodes.md#patrolbot_joy_teleop) |
| `laser_static_tf` | Pi | `base_link→laser_frame` | [node](../ros2/nodes.md#laser_static_tf) |
| `patrolbot-launch` | Pi | mobile base | [package](../packages/patrolbot-launch.md) |
| `mux.yaml`, `smoother.yaml`, `lifecycle_mgr.py` | Pi | mux + smoother config/mgr | [package](../packages/patrolbot-launch.md) |
| `docker/` | Pi 5 | main Docker Compose runtime | [deployment](../deployment/docker.md) |

## Source versus runtime { #summary-counts }

Use the [package inventory](../packages/package-overview.md) for build
counts. A package can be present in an image without a launched node.

<a id="maybe-kept-not-active"></a><a id="removed-dead-code"></a>
See [Legacy components](legacy-components.md) for retained alternatives,
unused launch inputs and removals.
