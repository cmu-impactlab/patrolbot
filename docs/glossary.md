---
title: Glossary
description: Definitions of PatrolBot hardware, deployment, motion control, ROS 2, and Nav2 terms.
---

# Glossary { #glossary }

Terms used throughout this documentation. Project-specific terms are marked **(PatrolBot)**.

## Project-specific { #project-specific }

**SBC** **(PatrolBot)**
: The single-board computer that owns base and laser access and runs the ARIA
  `patrolbot_server`. See [hardware architecture](architecture/hardware-architecture.md).

**Pi** **(PatrolBot)**
: The Raspberry Pi running the ROS 2 Jazzy stack. See
  [Pi deployment](deployment/robot-deployment.md#raspberry-pi).

**The bridge** **(PatrolBot)**
: `patrolbot_bridge` / `bridge_node` — the Pi node that translates the SBC's TCP text stream into
  ROS 2 topics + TF and forwards `/cmd_vel` back as `DRIVE` commands.

**Web bridge** **(PatrolBot)**
: The optional `patrolbot_web_bridge` connects ROS on the Pi to a
  [dashboard robot session](deployment/remote-operation.md#sessions-and-telemetry).
  It is not the client of the SBC socket.

**Motion owner** **(PatrolBot)**
: The component responsible for an accepted or unresolved operation.
  See [motion authorization](safety/safety-chain.md) for the distinction
  between a command, motor enable and observed motion.

**Odometry origin** **(PatrolBot)**
: The local coordinate reference identified by `ODOM_EPOCH`. A new TCP
  session need not mean a new origin. See [pose recovery](internals/state-machines.md#amcl-and-origin-recovery).

**SBC-Pi TCP link** **(PatrolBot)**
: The single-client TCP connection carrying commands to the SBC and telemetry to
  the Pi bridge. See [communication architecture](architecture/communication-architecture.md).

**`AUX` line** **(PatrolBot)**
: Auxiliary telemetry scheduled every second server iteration. See [timing](architecture/communication-architecture.md).

**Docker deployment** **(PatrolBot)**
: The Pi runtime uses Docker Compose for bringup, bridge, navigation, and the
  optional web bridge. See [Docker deployment](deployment/docker.md).

**Laser range filter** **(PatrolBot)**
: The bridge marks nonfinite and sub-0.10 m returns as infinity on `/scan`.
  This does not establish near-field coverage.

## ROS 2 { #ros-2 }

**ROS 2 / Jazzy**
: Robot Operating System 2; "Jazzy Jalisco" is the distribution PatrolBot's Pi runs.

**Node**
: A process (or composed component) that does one job and communicates over the ROS graph.

**Topic**
: A named, typed, many-to-many message stream (e.g. `/scan`). Publishers write; subscribers read.

**Service**
: A request/response interface (e.g. `change_state`).

**Action**
: A long-running, cancelable, goal-oriented call with feedback (e.g. `navigate_to_pose`).

**Parameter**
: A named, typed configuration value on a node (set from YAML or the command line).

**TF / TF2**
: The transform system tracking coordinate frames over time (`map → odom → base_link →
  laser_frame`).

**Frame**
: A coordinate system. `map` (fixed world), `odom` (smooth but drifting), `base_link` (robot
  body), `laser_frame` (the scanner).

**DDS / FastDDS**
: The middleware ROS 2 uses for discovery and transport. FastDDS is the default implementation here.

**`ROS_DOMAIN_ID`**
: An integer used to partition ROS 2 discovery. See
  [remote observation](deployment/remote-operation.md#supported-observation-path).

**Lifecycle (managed) node**
: A node with explicit states (`Unconfigured → Inactive → Active → Finalized`) driven by a lifecycle
  manager. Most Nav2 nodes are lifecycle nodes.

**Composition / composable node / component container**
: Running multiple nodes in one process to save resources and permit intra-process message passing. PatrolBot composes all Nav2 nodes into `nav2_container`.

**Bond / `bond_timeout`**
: A heartbeat between a lifecycle manager and its nodes. PatrolBot sets `bond_timeout: 0.0` so slow
  large-map operations don't trip the watchdog.

**colcon**
: The ROS 2 build tool for a `src/ build/ install/ log/` workspace.

**ament**
: The ROS 2 build system / package format (`ament_python`, `ament_cmake`) and its linters.

## Nav2 and navigation { #nav2-and-navigation }

**Nav2**
: The ROS 2 Navigation stack — localization, planning, control, recovery.

**AMCL**
: Adaptive Monte-Carlo Localization — particle-filter localization against a known map using the
  laser scan; publishes `map → odom`.

**Costmap (global / local)**
: A grid of traversal costs. The global costmap covers the whole map; the local costmap is a small
  rolling window for immediate obstacle avoidance.

**DWB**
: Earlier Nav2 controller, superseded by Regulated Pure Pursuit in the reviewed profile.

**RPP (Regulated Pure Pursuit)**
: The Nav2 local controller PatrolBot currently uses
  (`nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController`). Follows a lookahead
  point on the global plan. The supplied profile requests 0.22 m/s, with a
  separate Nav2 smoother limit of 0.26 m/s.

**NavFn**
: The global planner PatrolBot uses (`GridBased`) — computes a path over the global costmap.

**collision_monitor**
: A Nav2 node that gates velocity through configured obstacle zones. See
  [arbitration and obstacle handling](safety/safety-chain.md#arbitration-and-obstacle-handling).

**Velocity smoother**
: A node that limits velocity and the rate of velocity change. PatrolBot has two (one in Nav2, one in
  the mobile base).

**twist_mux**
: A multiplexer that selects among active velocity sources by priority. See
  [mux inputs](safety/safety-chain.md#arbitration-and-obstacle-handling).

**Behavior tree (`bt_navigator`)**
: The XML-defined logic that orchestrates planning, control, and recovery for a navigation goal.

**Occupancy grid / map**
: A 2-D grid marking free / occupied / unknown cells, with a resolution in meters per pixel (m/px).

## Hardware { #hardware }

**Pioneer PatrolBot-SH**
: The differential-drive mobile base. Modeled in Nav2 as an octagonal footprint derived from the
  ARIA dimensions and 0.29 m swing radius.

**ARIA / AriaCoda**
: The C++ library for controlling Pioneer/MobileRobots bases. Runs only on the SBC.

**SICK LMS-200**
: The planar laser scanner; on PatrolBot it gives a 180° forward scan, mounted flipped.

**Sonar ring**
: The ARIA profile has 16 positions. [Rear acquisition](devices/sensors.md#sonar)
  depends on the commissioned channel mapping and actual sensor coverage.

**Differential drive**
: A two-driven-wheel base that steers by varying wheel speeds (linear `x` + angular `z` only).

**socat**
: A relay utility used between the base serial interface and the local ARIA
  server on the SBC. See [SBC services](deployment/robot-deployment.md#sbc-services).

**Deadman**
: The hold-to-drive input for ordinary gamepad motion. PatrolBot uses RB.
  See [gamepad controls](devices/interfaces.md#controls).

**Interlock**
: A condition the control system requires before permitting an operation.
  See [command by state](safety/safety-chain.md#command-by-state).

**Linger**
: systemd setting that lets a user's services run at boot without an interactive login.
