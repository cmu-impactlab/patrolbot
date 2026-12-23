---
title: Interfaces
description: PatrolBot's human and host interfaces — the Logitech gamepad on the Pi, the SBC TCP telemetry socket, and the not-integrated PTZ camera.
---

# Interfaces

"Interfaces" here means the human-input and machine-to-machine interfaces that are not strictly
sensors or actuators: the gamepad, the SBC↔Pi socket, and the (unused) PTZ camera.

## Logitech gamepad (manual override)

The project uses USB input on the Pi. The original base joystick in
[guide §6.4, p. 29](../reference/hardware-manuals.md#guide) uses a different
connection and control scheme.

| Field | Value |
|---|---|
| **Hardware** | Logitech gamepad in **XInput** mode (X/D switch on **X**) |
| **Host machine** | **Pi 5** (USB, main runtime) |
| **Connection** | USB → Linux `joydev` → `/dev/input/js*` |
| **ROS interface** | Input: `joy_node` → `/joy` (`sensor_msgs/msg/Joy`) → `patrolbot_joy_teleop` → `/input/joy`; feedback: `patrolbot_controller_feedback` → `/joy/set_feedback` (`sensor_msgs/msg/JoyFeedback`) → `joy_node` |
| **Update rate** | Input events with 20 Hz autorepeat configured in `manual_control.launch.py` |

### Controls

| Control | Axis/Button | Action |
|---|---|---|
| Deadman | **RB** (button 5) | required for ordinary gamepad drive, distinct from Start-button departure |
| Drive | left-stick **Y** (axis 1), D-pad Y (axis 7) fallback | forward / reverse, maximum 0.30 m/s |
| Turn | left-stick **X** (axis 0), D-pad X (axis 6) fallback | rotate, default maximum 0.7 rad/s |
| Deadzone | — | 0.12 |
| Speed trim | A/Y and X/B | decrease/increase linear and angular maximums within the configured caps |

While RB is held, the teleop publishes its acceleration-ramped command at 30 Hz,
including zero when the sticks are centered, at twist_mux **priority 8** (above
navigation's 5). A 0.4 s `/joy` watchdog drops the deadman if the controller stream
disappears. The rising RB edge requests cancellation of both navigation actions. On RB release it ramps
to zero, publishes one final zero, and goes silent after cancellation is confirmed;
the canceled goal never resumes automatically. See
[Nodes → patrolbot_joy_teleop](../ros2/nodes.md#patrolbot_joy_teleop).

The linear maximum is pinned to the SBC's ordinary `DRIVE` ceiling. Raising it
above 0.30 m/s makes the hardware server reject the command and force zero
velocity, which feels like intermittent or chunky control rather than a clean
speed clamp.

### Blocker rumble

Rumble is an alert, not a power command. Ordinary RB input does not enable
motors. [Start-button departure](../operations/controller-undocking.md) has a
separate SBC enable phase. A new blocker produces one 0.6 s full-strength pulse after a 2.0 s
startup grace. While fresh input shows **RB plus nonzero stick or D-pad
intent**, a still-blocked attempt produces a 0.35 s pulse at most every 1.5 s.
Every pulse ends with an explicit zero, and recovery and node shutdown also
send zero. Motors disabled while `CLEAR_CONFIRMED` is a blocker; motors disabled
while normally docked are not.

`joy_node` accepts one `TYPE_RUMBLE`, id `0` command. Its SDL `LEFTRIGHT`
implementation applies the single intensity to both the F710's large and small
motors. The bringup container therefore needs read/write access to
`/dev/input`.

### Failure conditions

| Condition | Symptom | Effect |
|---|---|---|
| Controller unplugged | no `/dev/input/js*`, no `/joy` | 0.4 s watchdog drops the deadman and ramps to zero; a canceled goal stays canceled |
| Switch on **D** (DirectInput) | wrong axis/button map | sticks do nothing useful — set the switch to **X** |
| Deadman not held | sticks ignored | by design (interlock) |
| Rumble unavailable | `joy_node` logs `No haptic (rumble) available` | verify the bringup input mount and cgroup rule are read/write |

## SBC telemetry socket (machine-to-machine)

The defining interface of the whole robot: a single TCP socket joining the two machines.

| Field | Value |
|---|---|
| **Endpoint** | SBC server; Pi bridge is the sole client. See [network defaults](../deployment/network-setup.md). |
| **Protocol** | Navigation every loop, `AUX` every second iteration, `DRIVE` on demand; see [scheduling](../architecture/communication-architecture.md) |
| **Framing** | newline-delimited; the Pi splits on `\n` and dispatches by prefix |
| **Security** | none — LAN-local plaintext (assumes a trusted robot network) |

Do not open a second connection to inspect telemetry. Check existing
socket ownership, bridge logs and message ages as described in
[Debugging](../development/debugging.md). For offline parser work use
the [wire format](../reference/wire-protocol.md).

## PTZ VCC4 camera (not integrated)

| Field | Value |
|---|---|
| **Hardware** | Canon VCC4 pan-tilt-zoom camera |
| **Status** | **referenced in `patrolbot-sh.p` only; not integrated** |

The ARIA hardware profile mentions a PTZ VCC4 camera, but **nothing in the active stack drives or
reads it** — there is no ROS node, topic, or service for it. It is listed here so its absence from
the live system is explicit. Adding it would be net-new work (a camera/PTZ driver on the SBC or
Pi, plus a ROS interface), not a wiring change.

## Operator interfaces (software)

Not a device, but worth naming as the human interface to the running system:

| Interface | Where | Purpose |
|---|---|---|
| **Reviewed dashboard bridge** | Pi/application service | telemetry, readback and [capability-gated commands](../deployment/remote-operation.md#command-boundary) |
| **`docker compose logs` / `docker exec`** | Pi 5 (SSH) | live container logs and ROS 2 inspection |
| **Container-local ROS tools** | Pi 5 (SSH) | bounded graph/topic diagnostics without exposing DDS to the LAN |

Raw RViz discovery is intentionally unavailable on both LAN and VPN — see
[Remote Operation](../deployment/remote-operation.md).
