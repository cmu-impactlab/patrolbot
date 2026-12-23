---
title: Package Overview
description: The active Pi packages, legacy ROS driver, and standalone SBC server that make up PatrolBot.
---

# Package Overview

The checkout contains **seven ROS packages**: six selected by the Pi image
and one source-only legacy ROS driver. The standalone C++ SBC server is not a
ROS package. Source inventory does not establish deployment or commissioning.

```mermaid
flowchart TB
    subgraph PI["Raspberry Pi — ros2_ws/src"]
        BRIDGE["patrolbot_bridge\n(ament_python)\nTCP↔ROS bridge"]
        IFACE["patrolbot_interfaces\n(ament_cmake)\ntyped contracts"]
        DM["patrolbot_dock_manager\n(ament_python)\nguarded orchestration"]
        DP["patrolbot_docking_plugins\n(ament_cmake)\ndormant typed dock plugin"]
        NAV["patrolbot_navigation\n(ament_cmake)\nNav2 + teleop + TF"]
        LAUNCH["patrolbot-launch\n(ament_python)\nmobile base"]
        ROSARIA["rosaria2\n(ament_cmake)\nLEGACY ARIA driver"]
    end
    subgraph SBC["SBC — patrolbot_hw_server/"]
        SERVER["patrolbot_server\n(C++ + Makefile, ARIA)\nNOT a ROS package"]
    end
    SERVER <-->|"TCP :7272"| BRIDGE
```

## The packages

| Package | Build type | Machine | Status | Page |
|---|---|---|---|---|
| `patrolbot_bridge` | ament_python | Pi | **Active** — the SBC's only ROS-side presence | [→](patrolbot_bridge.md) |
| `patrolbot_interfaces` | ament_cmake | Pi | **Active** — typed base/dock/control contracts | [ROS interfaces](../ros2/services.md) |
| `patrolbot_dock_manager` | ament_python | Pi | **Active, fail-closed** — dock pose and guarded undock | [Actions](../ros2/actions.md#patrolbot-undock) |
| `patrolbot_docking_plugins` | ament_cmake | Pi | **Built, dormant** — typed charging plugin for future generic docking review | [Parameters](../ros2/parameters.md#docking-and-hardware-readiness-gates) |
| `patrolbot_navigation` | ament_cmake | Pi | **Active** — Nav2 bringup, maps, params, joystick teleop, laser TF | [→](patrolbot_navigation.md) |
| `patrolbot-launch` | ament_python | Pi | **Active** — mobile base: twist_mux + velocity smoother | [→](patrolbot-launch.md) |
| `rosaria2` | ament_cmake | Pi | **Legacy** — direct ARIA driver, not launched | [→](rosaria2.md) |
| `patrolbot_hw_server` | Makefile (C++) | SBC | **Active** — the ARIA TCP server; *not* a ROS package | [→](patrolbot_hw_server.md) |

## How they fit together

- **`patrolbot_hw_server`** (SBC) is the data source. It speaks ARIA to the hardware and a text
  protocol to the Pi.
- **`patrolbot_bridge`** (Pi) translates between the hardware socket and ROS.
- **`patrolbot_interfaces`** (Pi) defines the typed hardware and dock contracts.
- **`patrolbot_dock_manager`** (Pi) owns fail-closed dock pose and undock orchestration without
  publishing velocity.
- **`patrolbot_docking_plugins`** (Pi) is built but has no active generic docking server.
- **`patrolbot_navigation`** (Pi) is the autonomy — Nav2, the maps, the joystick, the laser TF.
- **`patrolbot-launch`** (Pi) is the base controller — velocity arbitration and smoothing between
  the bridge and the autonomy.
- **`rosaria2`** (Pi) is the legacy direct driver. It conflicts with the current bridge.

## A note on build artifacts

Rebuild image-installed code, launch files and interfaces when they
change. Check [configuration ownership](../reference/configuration.md)
before rebuilding for a parameter edit: Compose passes `bridge_params.yaml`
from a read-only host mount at startup. A new image alone cannot update that
file. The optional web bridge belongs to the [dashboard repository](../internals/repository-structure.md).

## Per-package conventions

Use the package pages to find code and responsibility boundaries. Follow the
[launch map](../ros2/launch-system.md) for process selection and the
[ROS 2 reference](../ros2/nodes.md) for resolved interfaces.

## Metadata caveat

Some source-only metadata is scaffold-default. `patrolbot_bridge` carries a placeholder
maintainer and package description, and `rosaria2` carries legacy placeholder metadata. Neither
affects runtime behavior. See [Release Process](../contributing/release-process.md).
