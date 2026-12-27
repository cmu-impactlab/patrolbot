---
title: Architecture Overview
description: The two robot computers, the optional dashboard and the repository responsible for each boundary.
---

# Architecture overview

PatrolBot turns a goal on a building map into requests for forward and angular velocity.
To understand a run, follow two paths: measurements travel from the base to the navigation
software; commands travel back through several independent checks.

## Design philosophy

<a id="the-two-compute-units"></a>
<a id="sbc-robot-main-pc"></a>
<a id="raspberry-pi-navigation-computer"></a>

The **single-board computer (SBC)** keeps the device-specific C++ and ARIA code next to
the controller and laser. The **Raspberry Pi 5** owns the ROS 2 Jazzy graph, including
manual input, localization and navigation. This split lets the Pi work with ROS messages
without opening the base serial port. It also leaves a final motion check on the SBC
when a Pi process stops sending commands.

Select a diagram to enlarge it. On phones, swipe across wide diagrams
to read the labels or tap to see the whole diagram.

```mermaid
flowchart TB
    subgraph Robot["On the robot"]
        H["SBC · C++ hardware server + ARIA"]
        subgraph Pi["Raspberry Pi 5 · Docker roles"]
            B["bridge · hardware client"]
            M["bringup · manual input, watchdog and final mux"]
            N["navigation · localization, Nav2 and dock manager"]
            W["web-bridge · optional"]
            B -->|measurements| N
            B -->|base and sensor state| M
            N -->|automatic velocity| M
            M -->|selected velocity| B
            W <-->|selected ROS interfaces| B
            W <-->|goals and feedback| N
            W -->|enabled teleoperation| M
        end
        H <-->|TCP 7272| B
    end
    W <-->|robot WebSocket| S["Dashboard server · FastAPI + SQLite"]
    S <-->|HTTP and UI WebSocket| U["Operator browser · React"]
```

The boxes inside the Pi are Compose services. Each can contain several ROS nodes.
The dashboard server is a separate deployment role; the diagram does not assume
a particular host or a route from the browser to the robot network.

## Source revisions

These pages describe the following GitHub `main` revisions checked on 2026-12-23 UTC.
Paths are relative to the repository in the first column. ROS package paths start at
`ros2_ws/src/` in either repository.

| Repository | Start reading here | Responsibility |
|---|---|---|
| [patrolbot · f0ab9ee](https://github.com/cmu-impactlab/patrolbot/tree/f0ab9ee72b3a341d11c8343b275c774dd23a0a4d) | `hardware/patrolbot_hw_server/patrolbot_server.cpp`, `docker/docker-compose.yml`, `ros2_ws/src/` | C++ hardware server, Python ROS bridge and coordination, interfaces, mobile base, Nav2 configuration, docking components and Pi service definitions |
| [patrolbot-dashboard · ed352b2](https://github.com/cmu-impactlab/patrolbot-dashboard/tree/ed352b20bdab79df5bdc095cc06a5177bf59b201) | `ros2_ws/src/patrolbot_web_bridge/`, `server/app/main.py`, `frontend/src/App.tsx`, `infrastructure/docker-compose.production.yml` | Python web bridge, device and browser sessions, API, telemetry and recording storage, TypeScript UI and dashboard hosting |

For example, a change to how the Pi **starts** the web bridge begins in the robot
Compose file. A change to what the web bridge **sends** begins in the dashboard package
and `server/app/protocol/messages.py`. Check both consumers when changing a shared
contract. The source pair identifies what was reviewed, not the revisions on a robot.

## Follow a goal

<a id="how-a-command-flows-end-to-end"></a>

1. The [hardware](hardware-architecture.md) supplies wheel-based pose and laser ranges.
   The [TCP bridge](communication-architecture.md) converts accepted readings into ROS data.
2. Adaptive Monte Carlo Localization (AMCL) matches laser observations to the map
   to estimate the robot's pose. Nav2 plans and follows a path.
   An operator can request a goal through an authorized [dashboard session](data-flow.md).
3. The [velocity chain](software-architecture.md#the-cmd_vel-arbitration-chain)
   selects among automatic, manual and protective inputs. The Pi bridge and SBC
   each decide whether to pass the request on.
4. Check subsequent odometry and base state for movement. Motor enable alone grants
   no drive authority. Releasing a joystick does not reinstate a canceled goal.

## Limits of the standard profile

<a id="failure-modes-at-a-glance"></a>
<a id="scalability-notes"></a>

The normal launch supports navigation on existing maps and separate procedures for
leaving the charger. It does not start an automatic docking server. Manual input has
its own checks and does not pass through every Nav2 obstacle filter. A dashboard
connection is optional for local operation. None of these paths establishes present
sensor coverage, physical stopping distance or unattended patrol readiness.

<a id="where-this-is-expanded"></a>

Continue with [execution flow](execution-flow.md) to distinguish a started process,
valid measurements and an active navigation stack. See [architecture decisions](decisions.md)
for the reasons behind these boundaries.
