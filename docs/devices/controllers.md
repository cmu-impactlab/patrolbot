---
title: Base controller status
description: Decode base flags, bumper mappings and validity before using controller state.
---

# Base controller status

<a id="controllers-base-status"></a>
<a id="base-status-source"></a>

µARCS reports controller state through ARIA. The SBC sends `FLAGS` in the
[auxiliary frame](../architecture/communication-architecture.md#measurement-and-command-paths).
The Pi presents human-readable diagnostics and a typed `/patrolbot/base_state`.
They have different consumers.
For controller-side SIP fields and contact behavior, see
[guide Ch. 9, pp. 59–60 and 70](../reference/hardware-manuals.md#guide).

<a id="what-the-bridge-reports"></a>
<a id="stall-word-layout"></a>

| Observation | Interpretation |
|---|---|
| `flags`, `fault_flags` | Controller words, not a single Boolean. The ROS watchdog can hold on any fault while SBC drive admission uses a critical mask. |
| `stall_value` | `0x0100` and `0x0001` indicate left and right wheel stalls. The July 2026 profile also recorded both during E-stop. |
| Contact bits | SBC profile front `0x7e00`, rear `0x007e`. ROS validity requires its own configured mapping and nonzero masks. Raw diagnostic byte labels are not proof of physical direction. |
| `motors_enabled`, `estop_pressed` | Separate controller indications. Neither measures current, brakes or wheel motion. |

<a id="diagnostic-level-logic"></a>
<a id="failure-conditions"></a>

`bridge_node.py` reports a base diagnostic error for E-stop, faults or wheel
stall and a warning for disabled motors in the absence of those errors.
An OK diagnostic cannot authorize motion. `hardware_state_valid` requires
the connection and the older of charge and flags evidence to be at most 0.5 s
old. Check dock, laser, bumper and odometry validity separately. A recently
published message can report invalid hardware.

<a id="where-the-controller-setpoints-come-from"></a>

Inspect `ros2_ws/src/patrolbot_interfaces/msg/BaseState.msg`,
`ros2_ws/src/patrolbot_bridge/patrolbot_bridge/bridge_node.py` and the
`hardware/patrolbot_hw_server/undock_profile.conf` masks alongside the
[motion matrix](../safety/safety-chain.md). Compare actual controller readback,
session and field ages before diagnosing a fault. Clearing the physical E-stop,
resetting the dock observer and enabling motors are distinct operations.
