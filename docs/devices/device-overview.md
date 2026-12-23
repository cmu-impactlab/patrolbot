---
title: Device Overview
description: Find the device owner and the first ROS 2 observation for each hardware path.
---

# Device overview

<a id="device-inventory"></a>
<a id="what-host-machine-means-for-each-field"></a>
<a id="calibration-and-mounting-summary"></a>

Start with the [physical topology](../architecture/hardware-architecture.md#hardware-topology)
for attachments and the [hardware evidence](../architecture/hardware-architecture.md#what-is-known-about-this-base)
for sensor counts and calibration limits. Use this index to follow a signal into ROS 2.
For original hardware, consult [Hardware Manuals and Technical References](../reference/hardware-manuals.md):
guide §8.2 (pp. 53–54) and the PTLB specification sheet (pp. 1–2).

| Question | First source to inspect | Pi observation |
|---|---|---|
| Is the base reporting movement? | Controller SIP → SBC ARIA pose | `/odom`, `odom → base_link` |
| Is a velocity being requested? | Mobile-base smoother → Pi hardware bridge | `/cmd_vel` (request only) |
| Is the laser producing usable ranges? | SBC laser connector → Pi scan checks | `/scan` |
| Are there rear returns? | Controller sonar → SBC sonar telemetry | `/sonar` |
| Is there charging, contact or a fault? | SBC battery, flags and dock observer | `/battery`, `/patrolbot/base_state`, `/diagnostics` |
| Is manual input arriving? | Pi input device → `joy_node` | `/joy` |

<a id="device-communication-flow"></a>

A connected socket can carry a reading that the bridge rejects as stale.
Compare the [transport](../architecture/communication-architecture.md) with
[publication checks](../architecture/data-flow.md) before attributing a missing topic
to a broken device. See the [ROS graph](../architecture/software-architecture.md)
for the consumers of each signal.
