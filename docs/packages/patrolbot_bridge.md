---
title: patrolbot_bridge
description: Internal boundaries between the hardware session, ROS publication workers and operation owners.
---

# patrolbot_bridge

<a id="purpose"></a>
<a id="dependencies"></a>
<a id="example-usage"></a>

`ros2_ws/src/patrolbot_bridge/setup.py` installs `bridge_node` and startup
utilities. `patrolbot_bridge/bridge_node.py` inside the package hosts the Pi
end of the [hardware session](../architecture/communication-architecture.md).
It owns much more than message conversion: no dashboard client or Nav2 plugin
owns the socket.

<a id="internal-architecture"></a>
<a id="parsing"></a>
<a id="self-healing"></a>

## Concurrency and failure boundaries

| Work | Mechanism | Why it matters |
|---|---|---|
| Receive | Socket thread assembles lines and routes replies immediately | Control results do not wait for the next scan publication. An incomplete line can span reads. |
| Measurements | Separate navigation and auxiliary workers with one waiting sample each | New data replaces queued data. Never count messages to integrate distance. Compose selects asynchronous Fast DDS publication. |
| ROS callbacks | Four-thread executor with separate callback groups, timers and shared-state locks | A waiting service, action cancellation and new telemetry can overlap. Check generation and ownership, not callback order. |
| Send | Serialized socket writes, pending control keys and session checks | Hardware requests match by command, UUID and session. `DRIVE` has no reply and write exceptions are suppressed in `cmd_vel_callback`. |
| Recovery | Disconnect invalidates session-dependent work; new connection resets freshness | A new TCP generation does not necessarily mean a new odometry origin. Old pose evidence must not silently authorize a new origin. |

<a id="public-interfaces"></a>
<a id="where-to-read-more"></a>

## Reading map

All modules below are peers of `bridge_node.py`. The package-level
`config/bridge_params.yaml` supplies parameters to the Compose role.

| Question | Modules | Observable output |
|---|---|---|
| Why did a reading disappear? | `scan_timing.py`, `sonar_timing.py`, `odom_validation.py`, `odom_covariance.py` | [Sensors and odometry](../devices/sensors.md), diagnostics and local TF |
| Why is ordinary motion blocked? | `odom_epoch.py`, `epoch_recovery.py`, `epoch_runtime.py`, `manual_active.py` | `BaseState` origin, recovery stage and sensor evidence; [drive checks](../safety/safety-chain.md) |
| Which map owns this pose? | `map_catalog.py`, `map_runtime.py`, `map_transaction.py` | `LocalizeOnMap` feedback, activation and localization flags |
| Did hardware accept a request? | `control_protocol.py`, `lidar_state.py`, `undock_protocol.py` | Typed service or action result, followed by fresh observations |
| Which maneuver has authority? | `manual_undock_policy.py`, `manual_undock.py`, `undock_turn.py` | Exclusive hardware request or restricted turn path; never competing ordinary steering |
| Why do startup limits differ? | `tuning_startup.py`, `tuning_run.py`, `tuning_service.py`, `tuning_readback.py` | Retained startup selection and read/status service, not live parameter writes |

The `test/` directory contains isolated policy and reconnect cases. To verify
the installed system, correlate source age, queue delay, actual DDS matches,
operation ID, socket generation and odometry origin across the same trace.
Read the [launch map](../ros2/launch-system.md) before attributing a missing
patched service to this node.
