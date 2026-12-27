---
title: Execution Flow
description: How the SBC user service and Pi Docker roles start, which processes they own and when navigation can become ready.
---

# Execution flow

<a id="boot-the-sbc-and-pi-5-autostart"></a>

There is no single boot clock. The SBC can wait for its controller while the Pi
starts its ROS processes. The dashboard can display a map while the robot has no
valid pose. Read the [system diagram](overview.md) as a set of dependencies,
not a fixed startup order.

## SBC: from relay to server

<a id="sbc-services"></a>

1. The user unit `hardware/patrolbot_hw_server/systemd/patrolbot-server.service`
   orders itself after the network-online target. The controller and serial relay
   are external prerequisites.
2. `systemd/start-server.sh` in that directory checks for a local IPv4 listener on
   port **7000** for up to 20 seconds. That check cannot tell whether the controller
   will answer. Exit status **75** prevents automatic restart; the unit otherwise
   specifies a three-second restart delay.
3. `hardware/patrolbot_hw_server/patrolbot_server.cpp` creates a new odometry
   origin identifier, connects ARIA to the base through the relay, enables sonar
   and sets up the scanner interface. It leaves motor enable in the hardware's
   existing state. Startup is not a motor-disable command.
4. The server accepts a Pi client on **7272**. Scanner connection proceeds
   independently; a successful [TCP session](communication-architecture.md)
   does not prove that usable laser readings exist.

## Pi: from Compose to ROS processes

<a id="pi-5-containers"></a>

`docker/docker-compose.yml` defines three core services sharing `PATROLBOT_IMAGE`.
All use host networking and IPC, ROS domain `0`, `rmw_fastrtps_cpp` and `LOCALHOST`
discovery by default. This lets the Pi roles find each other locally. The SBC link
and the optional outbound dashboard connection use their own protocols. Neither
requires broadcasting the ROS graph onto the LAN.

| Service | Entry point selected by Compose | Ownership |
|---|---|---|
| `bringup` | `tuning_run --role bringup` → `patrolbot-launch/launch/bringup.xml` | Input devices, final velocity mux and smoother, joystick, feedback and safety watchdog |
| `bridge` | `bridge_node` with `patrolbot_bridge/config/bridge_params.yaml` | SBC session, sensor publication, drive checks, hardware requests, odometry origin and map transitions |
| `navigation` | `tuning_run --role navigation` → `patrolbot_navigation/launch/bringup.launch.py` | Localization and navigation components, static laser transform and separate dock manager |
| `web-bridge` (optional profile) | Separate image and dashboard source mount → `patrolbot_web_bridge.bridge_node` | [Dashboard transport](data-flow.md#robot-to-dashboard-communication) and explicitly enabled command adapters |

<a id="manual-equivalent"></a>

Package paths here are under `ros2_ws/src/`. The first and third roles go through
`patrolbot_bridge/patrolbot_bridge/tuning_run.py`, which checks shared initialization
state before executing the selected launch. The state volume is writable by `bridge`
and read-only for `bringup` and `navigation`. Retained settings can affect startup
even though the current tuning service exposes only read/status operations
(`patrolbot_bridge/patrolbot_bridge/tuning_service.py`).

`patrolbot-launch/launch/bringup.xml` includes `mobile_base.xml`, `smoother.xml` and
`patrolbot_navigation/launch/manual_control.launch.py`. This last file belongs to the
navigation **package** but runs under **bringup**. `patrolbot-launch/lifecycle_mgr.py`
checks holds and manages the final smoother's configuration and activation, including
after a respawn. A process name alone does not show that it can forward commands.

## Nav2 staged activation

<a id="steady-state-control-loop"></a>

The navigation launch starts `nav2_container`, a ROS component process **inside**
the navigation Docker service. It also starts the dock manager and static transform
publisher outside that process. Two launch includes manage different groups:

1. `patrolbot_localization_launch.py` loads the map server and AMCL immediately.
   A map can be available before AMCL has a trusted pose.
2. A **20-second timer** schedules `patrolbot_navigation_launch.py` to reduce
   competition with map loading. It does not test localization. The navigation
   lifecycle manager requests configuration before activation.
3. With the required Nav2 changes, the bridge can hold or resume navigation as
   map identity, odometry origin and localization evidence change. A pose seed
   starts a check; a valid subsequent estimate and usable transforms are separate
   requirements. See `patrolbot_bridge/patrolbot_bridge/epoch_runtime.py` and
   `map_runtime.py` beside it.

**Check the image as well as the launch files.** `docker/Dockerfile` selects the
current robot packages and excludes the legacy direct ARIA driver `rosaria2`.
`docker/Dockerfile.nav2-fixes` separately applies `docker/nav2-patches/`, including
configure-first lifecycle support, localization checks and goal-specific path
lookup. The base recipe alone does not demonstrate those features. The core image,
overlays, source mounts and shared state all matter when reproducing behavior.

## Restart boundaries

<a id="restart-and-recovery-flows"></a>

The core Compose roles specify `restart: unless-stopped`. If the Nav2 component
process exits, the [navigation launch shuts down](software-architecture.md#crash-handling-tear-down-dont-respawn).
Bringup and the hardware bridge have separate lifetimes. Losing a TCP peer instead
starts [link recovery](communication-architecture.md#self-healing-hardened-on-both-ends).
Neither restart establishes physical readiness.

The optional web bridge uses `docker/Dockerfile.web-bridge` and dashboard code.
The Compose definition expects a host reset socket directory and group; the
supervisor under `docker/system-reset/` requires separate installation. Commands
and reset default off. With a socket configured, **either** enable flag can
start the [reset adapter](../deployment/remote-operation.md#reset-and-readback).
The supervisor must separately report availability.

For the separate dashboard deployment, `infrastructure/docker-compose.production.yml`
in [patrolbot-dashboard](overview.md#source-revisions) defines a server with persistent
SQLite storage and an nginx proxy on a backend network. The proxy depends on server
health, not on a robot connection.
