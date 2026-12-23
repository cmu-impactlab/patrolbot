---
title: Limitations
description: Limits of the selected source profile, its sensing and the evidence available after a failure.
---

# Limitations

These constraints apply to the [reviewed source profile](../architecture/overview.md#source-revisions).
Installed settings, physical sensor coverage and stopping performance need separate evidence.

The key words **MUST**, **MUST NOT**, and **SHOULD** are to be interpreted as described in
[RFC 2119](https://www.rfc-editor.org/rfc/rfc2119).

## The SBC is a single point of failure for all base data

The SBC owns the Pioneer base and the SICK laser and is not a ROS node. Every piece of base
measurement depends on the same TCP session. Distinguish lost measurements
from messages that report a disconnected or invalid state:

| Topic | Type | Source |
|---|---|---|
| `/odom` | `nav_msgs/msg/Odometry` | SBC `ODOM` lines |
| `/scan` | `sensor_msgs/msg/LaserScan` | SBC `LASER` lines |
| `/sonar`, `/battery` | `sensor_msgs/msg/PointCloud2`, `sensor_msgs/msg/BatteryState` | SBC `AUX` lines |
| `/patrolbot/base_state`, `/patrolbot/dock_readiness` | PatrolBot interfaces | Bridge and dock manager respectively; inspect validity and reason |

The bridge stops refreshing stale `odom → base_link`. Missing odometry can
also reflect [sample rejection](../devices/sensors.md), not just a lost link.

## Departure profile checks { #undocking-refuses-without-a-commissioned-hardware-profile }

`UndockHardwareProfile::commissioned()` in `hardware/patrolbot_hw_server/undock.cpp`
checks the bumper, rear sonar and E-stop validity flags, nonzero front and rear masks
and a nonempty rear index list. **This is a configuration check.** It cannot
measure switch geometry, validate fault masks or detect a different physical dock.
The supplied `undock_profile.conf` is not evidence of the installed profile.

Normal departure requires this predicate. The manager can refuse before sending
a hardware goal. If the SBC reports `HARDWARE_PROFILE_UNCOMMISSIONED`, the
manager maps that child failure to `PRECHECK_FAILED`. The bounded validation
mode skips this specific predicate, still requires usable rear evidence and
**can move the robot**. The controller-initiated path does not accept validation
mode. See [managed departure](../internals/state-machines.md#managed-departure).

## Generic Nav2 docking is not wired

The standard navigation launch omits `docking_server`. The charging plugin
and configuration do not make automatic docking available.

Guarded `undock_turn` publishes to `/input/docking`, the priority-9 input to
`nav_command_mux`. Its owned turn outranks normal path following and still passes through
the collision monitor. Any additional producer **MUST** be reviewed against the
[safety chain](../safety/safety-chain.md). Automatic dock-in remains parked and unlaunched.

## Planning and direction-dependent stop zones { #planning-sees-one-horizontal-plane-the-rear-is-sonar-only }

Two different sensor sets protect the robot, and they do not cover the same things.

| Protection | Source | Covers |
|---|---|---|
| Costmap obstacle layers | `/scan` only | Live planning observations, in addition to the global static map |
| `front_velocity_stop` | `/scan`, `min_points: 8` | Full zone for forward motion and rotation; rearward zone in reverse |
| `rear_velocity_stop` | `/sonar`, `min_points: 1` | Extended rear zone in reverse, central zone for rotation. The forward polygon lies outside expected rear sonar coverage; forward protection relies on the scan. |

Consequences:

- **Sonar alone does not update the plan.** Collision Monitor can stop an automatic
  command without adding an obstacle to either costmap. Manual commands join
  downstream of the monitor.
- **Live scans miss hazards outside the laser plane.** Low kerbs, cables and
  projecting shelves can be absent from both the scan and the stored map.
- **Rear coverage is sparse.** A reverse scan polygon does not make the
  front scanner see behind the chassis. `min_points: 1` is a Collision Monitor threshold for
  the active rear polygon, not a rule for [exclusive departure](../safety/safety-chain.md). Sonar
  cannot resolve narrow or sound-absorbing obstacles, so a clear rear polygon is not proof the
  path behind is clear.

PatrolBot **MUST NOT** be operated near low obstacles without a human watching.

## E-stop recovery is physical

Software cannot override the physical E-stop. Its status bit does not establish
electrical isolation or the required physical restart procedure. Verify those
on the installed base. Neither release nor enable grants ordinary drive.

## The SBC platform is end-of-life

The project describes a legacy Ubuntu 16.04 i686 target and historical clock
loss across cold boots. Confirm the installed image and clock offset before
correlating SBC logs with the Pi. The [wire protocol](wire-protocol.md)
carries relative sample ages rather than trusting synchronized wall clocks.
The server's client-loss handling cannot guarantee a controlled shutdown
when power itself fails.

## `rosaria2` and the bridge are mutually exclusive

The legacy `rosaria2` package publishes the same transforms and consumes the same velocity
topics as `patrolbot_bridge`. Running both produces conflicting TF and duplicated velocity
commands. The standard build selects the bridge and excludes the legacy driver.

## Raw LAN DDS is not access-controlled

The Compose policy sets `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` for every
runtime container. Keep the graph on the Pi: raw DDS does not distinguish
observation from control of topics, services, actions, or `/initialpose`.

<!-- SPDX-License-Identifier: Apache-2.0 -->
