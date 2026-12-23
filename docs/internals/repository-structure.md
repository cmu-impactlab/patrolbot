---
title: Repository structure
description: Locate source owners in the robot and dashboard repositories and identify the consumers of a change.
---

# Repository structure

Start at the [paired revisions](../architecture/overview.md#source-revisions).
Paths are relative to the named checkout. A source directory is not a
guarantee that a process is installed or launched.

<a id="this-monorepo"></a>
<a id="where-to-edit-for-a-given-change"></a>

## Robot · `patrolbot/`

| Change | Source owner | Check with |
|---|---|---|
| Serial controller, acquisition, TCP or departure | `hardware/patrolbot_hw_server/` — C++, Makefile, profile, `systemd/` | [Wire format](../reference/wire-protocol.md) and [motion matrix](../safety/safety-chain.md) |
| Change a ROS type | `ros2_ws/src/patrolbot_interfaces/{msg,srv,action}/` and CMake generation list | [Topics](../ros2/topics.md), [services](../ros2/services.md), [actions](../ros2/actions.md) |
| Decode telemetry, enforce holds, localize or coordinate a turn | `ros2_ws/src/patrolbot_bridge/` | [Bridge](../packages/patrolbot_bridge.md) |
| Mobile base, launch or manual input | `ros2_ws/src/patrolbot-launch/` and `patrolbot_navigation/` under the same root | [Resolved launch graph](../ros2/launch-system.md) |
| Plans, behavior trees, costmaps, floor assets | `ros2_ws/src/patrolbot_navigation/` and `docker/nav2-patches/` | [Navigation](../packages/patrolbot_navigation.md) |
| Departure action or plugin | `ros2_ws/src/patrolbot_dock_manager/`, `ros2_ws/src/patrolbot_docking_plugins/` | [Managed departure](state-machines.md#managed-departure); installing plugins does not start a docking server |
| Image, startup or regression gate | `docker/`, `.github/workflows/`, `contracts/` | [Build profiles](../getting-started/building.md), [tests](../development/testing.md) |
| Site | `docs/`, `mkdocs.yml`, `requirements.txt` | [Workspace](../development/workspace-setup.md) |

<a id="filesystem-traps"></a>

`rosaria2` is a [legacy alternative](../packages/rosaria2.md). Never give
it concurrent control of the base. Generated `build/`, `install/` and
`log/` trees are local outputs, not change destinations.

## Dashboard · `patrolbot-dashboard/`

| Change | Start here |
|---|---|
| Device subscription, conversion or command dispatch | `ros2_ws/src/patrolbot_web_bridge/` (Pi) |
| Wire examples and shared rules | `shared/schemas/`, `contracts/` |
| Validation, permissions, fan-out and storage | `server/app/` and `server/tests/` |
| Map contents and revisions | `server/maps/catalog/`, `scripts/verify_floor_maps.py` |
| Client types, state and presentation | `frontend/src/types/`, `frontend/src/stores/`, `frontend/src/widgets/` |
| Simulated device | `mock-robot/mock_robot/`, `scripts/smoke.py` |
| Hosted server and proxy | `infrastructure/` — distinct from the Pi web bridge |

<a id="pi-filesystem-homeubuntu"></a>
<a id="sbc-filesystem-homeros"></a>

See [deployment layout](../deployment/robot-deployment.md) for runtime
locations and [configuration](../reference/configuration.md) for precedence.
