---
title: PatrolBot
description: Start here to trace PatrolBot from the physical base through ROS 2 to the optional dashboard.
---

# PatrolBot

<a id="what-the-system-does"></a>

PatrolBot is an indoor mobile robot built on a Pioneer PatrolBot-SH differential-drive base.
It can estimate its pose on a known map, plan a route to a goal and accept manual drive input.
An optional dashboard lets an operator see telemetry and request selected operations.

<a id="the-two-machine-reality"></a>

**Start with the [architecture overview](architecture/overview.md).** Two computers share the
work. The Raspberry Pi runs ROS 2 and requests motion. The onboard computer (SBC) checks
those requests and talks to the base controller. A goal in the dashboard, a velocity on
ROS 2 and wheels turning are three different observations.

## First development session

1. Find the [source owners](internals/repository-structure.md) and
   [hardware components](devices/device-overview.md).
2. [Install the reviewed pair](getting-started/installation.md) and
   [run simulated telemetry](getting-started/quickstart.md). No robot or
   credentials are needed.
3. [Trace a field across both repositories](development/workspace-setup.md#follow-a-field-across-both-repositories),
   [build the affected packages](getting-started/building.md) and
   [choose a test tier](development/testing.md).
4. Before a release, compare [image and overlay inputs](deployment/docker.md),
   [host requirements](deployment/robot-deployment.md) and the
   [rollback set](deployment/updates.md). If a check fails,
   [debug by boundary](development/debugging.md).

## Find your starting point

<a id="where-to-go-next"></a>

| Question | Developer guide |
|---|---|
| Which repository owns my change? | [System boundaries and source revisions](architecture/overview.md#source-revisions) |
| Why are hardware, navigation and command ownership separate? | [Architecture decisions](architecture/decisions.md) |
| Where are the original specifications? | [Hardware Manuals and Technical References](reference/hardware-manuals.md) |
| Which defaults survive startup? | [Configuration ownership](reference/configuration.md) |
| How do I revise a map? | [Paired floor maps](deployment/floor-maps.md) |
| What produces a range, a pose or a charge indication? | [Hardware architecture](architecture/hardware-architecture.md) |
| How does a reading get from the SBC to the Pi? | [Communication](architecture/communication-architecture.md) |
| Which node can request or block motion? | [Software architecture and ROS 2 graph](architecture/software-architecture.md) |
| Why can containers be running before the robot is ready? | [Execution flow](architecture/execution-flow.md) |
| How does an operator see the result? | [Data flow and dashboard](architecture/data-flow.md) |
| What can move the robot or stop a command? | [Motion authorization by state](safety/safety-chain.md#command-by-state) |
| What changes after a failed map switch or undock? | [Execution traces](internals/state-machines.md) |
| What survives a dashboard reconnect? | [Sessions, commands and recording](deployment/remote-operation.md) |

Use [engineering history](changelog.md) for past findings and superseded
plans. Verify installed hardware and software separately before using an
operating procedure. When changing a subsystem, follow the
[documentation update map](contributing/documentation-standards.md#change-map).
