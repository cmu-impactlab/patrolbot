---
title: Drive actuators
description: How a motor power request differs from admission of velocity on the PatrolBot drive base.
---

# Drive actuators

## Motors and enabling

<a id="actuators"></a>
<a id="pioneer-patrolbot-sh-drive-base"></a>

The [guide, Ch. 9, pp. 62–64](../reference/hardware-manuals.md#guide)
describes original controller commands. [PTLB p. 1](../reference/hardware-manuals.md#ptlb)
lists mechanical performance, not authority to drive.

The SBC starts sonar but leaves motor enable in its existing hardware state.
`DRIVE` never enables motors. A separate request can enable them without releasing
the charger, clearing a fault, establishing localization or starting a maneuver.

```mermaid
sequenceDiagram
    participant W as Web bridge or ROS client
    participant P as Hardware bridge
    participant H as SBC
    participant A as ARIA
    W->>P: MotorEnable with request UUID
    P->>H: MOTOR_ENABLE with same ID
    alt E-stop or conflicting operation
        H-->>P: Refusal result
    else New enable needed
        H-->>P: ACK
        H->>A: Set both velocities to zero and enable
        A-->>H: Motor status observations
        H-->>P: RESULT for this request
    end
    P-->>W: Service response
    Note over P,H: A later velocity is a new decision
    P->>H: Nonzero DRIVE while still docked
    H->>A: Command zero
```

The example assumes a connected session and ordinary drive outside exclusive
departure. For an already enabled controller the SBC can return `already_enabled`
without commanding zero. **Enable is not a stop operation.**

| Boundary | Decision for an enable request |
|---|---|
| Dashboard `server/app/commands/gates.py` | `motor_enable_reason` checks online status and advertised capability, in addition to the broker's caller/session checks. |
| Dashboard `ros2_ws/src/patrolbot_web_bridge/patrolbot_web_bridge/commands.py` | `_motor_enable` rejects tracked active movement, pending navigation or active undock. `_call_dock_service` requires a ready service and passes the command ID through. |
| Robot `ros2_ws/src/patrolbot_bridge/patrolbot_bridge/bridge_node.py` | `_control_service_guarded` checks canonical UUID, link, E-stop, pending key and session. A newer disable invalidates an older enable before send. Enable and disable are exempt from the common age, stationary and fault-flag checks. |
| Robot `hardware/patrolbot_hw_server/protocol.cpp` and `patrolbot_server.cpp` | The server serializes work, rejects active separation, then `motorEnableAllowed` tests E-stop, **not** dock state or laser readiness. `updateControl` rechecks E-stop while waiting. |

<a id="failure-conditions"></a>

For a new transition the SBC looks for three consecutive confirming cycles,
with a 5 s operation timeout. These are observations, not necessarily three
distinct controller packets. An E-stop during confirmation triggers zero and
disable. The timeout branch reports `hardware_timeout` **without an unconditional
disable for enable requests**. The Pi's default wait is 6 s. A lost result,
expired wait or replaced session calls for fresh state reconciliation, not an
automatic retry. The SBC's replay cache is bounded and process-local.

## How a command reaches the wheels

The final `Twist` supplies `linear.x` in m/s and `angular.z` in rad/s. The bridge
checks ownership and clamps ordinary requests. The SBC separately applies the
[command-by-state matrix](../safety/safety-chain.md#command-by-state). Outside
exclusive separation, rejected nonzero drive results in zero. Admitted values
become ARIA `setVel` in mm/s and `setRotVel` in degrees/s; µARCS controls the
wheels. No per-velocity result comes back. `cmd_vel_callback` also catches
send exceptions without reporting them, so a quiet log is not evidence that
the last command reached the SBC.

## Limits and verification { #scalability--tuning-notes }

<a id="calibration"></a>

The base profile's maximums are not command settings. Compare the installed
controller, both smoothers, effective bridge policy and hard SBC bounds. The
standard final smoother and ordinary bridge hard envelope are ±0.30 m/s and
±0.70 rad/s. The SBC independently rejects ordinary requests above 0.30 m/s
or 1.20 rad/s in magnitude. Validate actual
motion and stopping independently of software flags. See the
[physical evidence](../architecture/hardware-architecture.md) and
`hardware/patrolbot_hw_server/tests/protocol_test.cpp` for the distinction
between hardware observations and predicate tests.
