---
title: Motion authorization and safety
description: Trace command ownership, movement checks, stop paths and ambiguous outcomes across the Pi, SBC and dashboard.
---

<a id="safety-chain"></a>

# Motion authorization and safety

**An enabled motor flag is not permission to move.** For example, a stationary robot
on charge can acknowledge motor enable and still reject ordinary forward velocity.
Conversely, a managed departure can start with motors disabled. Its controller owns
release and enable as part of the maneuver.

<a id="the-command-path"></a>

Use the [ROS graph](../architecture/software-architecture.md#the-cmd_vel-arbitration-chain)
to find the producer of a command. Then ask three separate questions: who owns the
operation, which input won arbitration, and what did the SBC actually admit?

## Command by state

These are implementation decisions, **not operating instructions**. Read each column
as one condition with all unrelated checks satisfied. Intersect the conditions:
an E-stop still blocks enable on a clear dock. Offline means the Pi has lost the
hardware session. Stale refers to required observations on an otherwise connected
link. Fault can mean an asserted E-stop, fault flags or a latched dock fault; these
have different predicates. Charging means confirmed contact here, not an isolated
battery bit. Undocking means exclusive SBC separation. Unknown means an unproven
dock state, not a lost command result.

**Check** means the state alone does not exclude the request; apply the row's
conditions below. **Block** means this route cannot authorize movement or complete
that request under the stated condition. **Local** means software state can still
change without a hardware outcome. **Owner** means only the existing operation can
continue. **Stop** means the stop path can be requested, not that rest is proven.

On small screens, scroll across the table to compare all seven conditions.

| Request / decision point | Offline | Stale | Fault | Charging | Clear | Undocking | Unknown |
|---|---|---|---|---|---|---|---|
| Motor enable, bridge → SBC | Block | Check¹ | Check¹ | Check | Check | Block | Check |
| Motor disable, bridge → SBC | Block | Stop | Stop | Stop | Stop | Stop | Stop |
| Nonzero ordinary `DRIVE`, SBC | Block | Check² | Check² | Block | Check | Block | Block |
| Joystick / web manual movement, end to end | Block | Block³ | Block³ | Block | Check | Block | Block |
| Autonomous movement, end to end | Block | Block³ | Block³ | Block | Check | Block | Block |
| Zero `DRIVE`, SBC | Block | Stop | Stop | Stop | Stop | Owner | Stop |
| Navigation stop / cancel | Local | Stop | Stop | Stop | Stop | Owner⁴ | Stop |
| Standalone charge release, bridge → SBC | Block | Block | Check⁵ | Check | Check⁵ | Block | Check⁵ |
| Managed or controller departure, new request | Block | Block | Block | Check | Block | Owner | Block |
| Managed turn after handoff | Block | Block | Block | Block | Check | Block | Block |
| Cancel departure | Local | Stop | Stop | Stop | Stop | Stop | Stop |
| Dock observer reset | Block | Block | Check⁶ | Check⁶ | Check⁶ | Block | Block |
| LiDAR power, bridge → SBC | Block | Block | Check⁷ | Check | Check | Block | Check |
| Host software reset | Local | Local | Local | Local | Local | Local | Local |

1. **Enable:** valid request ID, session, no competing SBC operation or intervening
   disable. Both power predicates reject E-stop. The ordinary service checks for
   stationarity, telemetry age, charge, fault flags and ready laser are **not**
   applied to enable. A dock fault alone is not an E-stop. The web bridge also
   checks outstanding movement. See [motor control](../devices/actuators.md).
2. **SBC drive:** `classifyDrive` does not inspect ROS message ages. It checks
   current laser readiness, enabled motors, no E-stop, no critical masked fault,
   no pending control, confirmed clearance and bounded velocities. Directional
   bumpers are checked separately. A stale charge indication can coexist with
   proven clearance; charge state is not the clearance predicate.
3. **Ordinary sources:** loss of required sensor evidence or a watchdog fault
   triggers a protective zero in a functioning chain. Manual mode has a limited
   alternate freshness path below. Missing AMCL alone does not block all manual
   motion. A local Nav2 goal may be accepted even when execution cannot move.
4. **Cancellation:** canceling a navigation goal does not cancel SBC departure.
   Use the owning action's cancellation path. Ordinary zeros are ignored during
   exclusive separation, including zeros selected by the mux.
5. **Release:** bridge checks stationary odometry, charge and flags within 0.5 s,
   no fault flags, valid charge state, ready laser and no conflicting hold.
   It does not apply the enable E-stop predicate to release. Charge already zero
   with motors off can return `already_released`; with motors on it rejects.
   The dashboard additionally requires charging. Release never clears a fault.
6. **Reset:** known terminal operations, released inputs, fresh stationary hardware
   and rear evidence, no E-stop, wheel stall, blocking fault or obstructing rear
   bumper for fault recovery. Safe confirmed states can be acknowledged unchanged.
   Recovery from `FAULT_STOPPED` returns to `UNKNOWN`, never directly to clear.
7. **Scanner:** requires supported power control, fresh stationary hardware and
   idle navigation, no conflicting work or hardware fault flags. A scanner fault
   differs from a base fault; unknown or starting laser state blocks the request.
   A separate host supervisor controls software reset. Its availability is not
   determined by this dock matrix.

## Ownership and outcomes

| Command and owner | Example refusal or stop | Terminal evidence, hold and recovery |
|---|---|---|
| Enable · Pi service and SBC | E-stop asserted, pending request, disable supersedes enable | Matched `RESULT` plus fresh motor flag. Timeout can leave power state unknown; do not infer disabled. |
| Disable · SBC | No session means no delivery | A new request preempts pending control or separation, commands zero and disables. Confirm disabled; it does not reset dock faults. |
| Ordinary drive · SBC | Nonzero with unknown dock → zero outside exclusive operation | No ACK. Compare fresh pose, velocities and base flags. Resolve the blocking input before reassessing. |
| Gamepad · local teleop | Deadman lost or input older than 0.4 s | Intent expires; unresolved cancellation can retain a priority-8 zero. Releasing does not resume a canceled goal. |
| Web teleop · session lease | Lost lease, stale evidence or silence | Watchdog ends input and sends zero where possible. A new session requires explicit start. |
| Autonomy · Nav2 | Invalid map context or lost localization | Check action result and measured rest. Restore pose evidence and submit a new goal if needed. |
| Zero velocity · current producer | Ignored during exclusive separation | No acknowledgment. Check the actual owner and measured rest; a mux zero passes through smoothing. |
| Navigation cancel · action client | No matching handle yet | Retain cancellation through delayed acceptance. A cancel response alone is not terminal; reconcile goal identity. |
| Charge release · SBC | Motion during release | Failure may follow a disable. Confirm charge and motors separately; no clearance is granted. |
| Managed departure · dock manager | Unconfirmed dock or stale rear readings | Inspect child result, clearance and manual recovery flag. A failed turn can follow successful separation. |
| Controller departure · SBC | Non-neutral controls or missing capability | Unknown outcome retains the manual hold. Require stopped evidence and new input after handoff. |
| Managed turn · Pi bridge | Conflicting publisher or invalid handoff | Revoke turn authority, request zero and inspect Spin result, odometry and lifecycle restoration. |
| Departure cancel · current owner | Lost socket before terminal reply | Inspect physical state; canceled or unknown does not prove clearance. Resolve the owner before reset. |
| Dock reset · observer | Wheel stall or unresolved motion | Verify new observer state; wait for independent evidence of contact or clearance. |
| Scanner power · SBC | Unsupported capability or busy navigation | Wait for fresh acquisition, not just power ACK. A fault can require recovery and a new localization seed. |
| Software reset · host supervisor | Missing supervisor or overlapping job | A timeout is ambiguous. Reconcile job status and [startup dependencies](../internals/startup-sequence.md); it is not an emergency stop. |

## Which controller owns motion?

```mermaid
stateDiagram-v2
    [*] --> Ordinary
    Ordinary --> Held: stale evidence or blocking fault
    Held --> Ordinary: evidence restored and holds released
    Ordinary --> Separation: admitted departure
    Held --> Separation: authorized departure from confirmed dock
    Separation --> ManagedTurn: stopped and clear handoff
    Separation --> LocalTurn: controller mode on SBC
    ManagedTurn --> Held: stop and reconcile
    LocalTurn --> Held: settle and require new input
    Separation --> Held: abort or unknown outcome
```

This is an ownership model, not the dock observer's enum. “Ordinary” means
requests can be evaluated. A hold on normal drive while docked does not itself
authorize departure. A safety fault must be resolved, not bypassed.

<a id="two-muxes-not-one"></a>
<a id="nav_command_mux-inside-nav2"></a>
<a id="cmd_vel_mux-the-main-arbiter"></a>
<a id="velocity-limits"></a>

## Arbitration and obstacle handling

Default topic names are below `/input/`. Timeouts release a mux slot; they are
not braking times. Values come from `ros2_ws/src/patrolbot_navigation/config/nav2_params.yaml`
and `ros2_ws/src/patrolbot-launch/param/defaults/mux.yaml`.

| Selector | Inputs in descending priority (priority / timeout in seconds) | Next stage |
|---|---|---|
| `nav_command_mux` | `docking` 9/0.25, `nav_behavior` 7/0.25, `nav_controller` 5/0.25 | Nav smoother → Collision Monitor → `navi` |
| `cmd_vel_mux` | `safety_controller` 10/0.2, `undock_turn` 9/0.25, `joy` 8/0.5, `teleop` 7/1, `switch` 6/1, `navi` 5/1 | Final smoother → `/cmd_vel` → bridge |

<a id="collision-monitor"></a>
<a id="settings-that-must-not-change"></a>
<a id="what-this-chain-does-not-protect-against"></a>

The switch slot has no established producer in the standard launch. The bridge
uses the docking input and observes collision-filtered output for the guarded
turn. Manual sources join **after** Collision Monitor. They do not inherit its
spatial protection. The monitor uses velocity-selected zones, scan and sonar
source timeouts of 0.5 s and front/rear minimum point counts of 8/1. A sparse
front return may not reach the threshold. Exclusive reverse relies on the SBC's
own rear checks, not the ROS polygon.

The SBC uses mapped contact bits: front blocks positive translation, rear blocks
negative translation, either blocks rotation. The separate ROS watchdog bumper
option is disabled in the supplied YAML. An invalid SBC mapping cannot provide
this directional check; never infer a clear path from missing contact data.

<a id="safety-watchdog"></a>
<a id="hardware-e-stop"></a>

## Watchdogs and emergency stop

For original physical controls and switched power see the
[guide, Ch. 2, §5.2 and §6.4](../reference/hardware-manuals.md#guide).
The source cannot verify the wiring or electrical isolation of this unit.

- `patrolbot_safety_watchdog` evaluates at 10 Hz. Defaults: scan and odometry
  0.5 s, battery 1 s, base state 0.75 s. Invalid hardware or voltage, voltage
  **below** 23 V, faults or E-stop can assert a zero. Recent trusted
  `/patrolbot/manual_sensors_ready` evidence can substitute for scan/odom
  timestamps for 0.25 s, not battery or base health. Clearing reasons stops
  renewal of the hold. It does not restore a lost owner.
- The bridge suppresses ordinary motion during separation and restricts a
  managed turn to authorized pure rotation. On ordinary input loss the **SBC**
  commands stop after a gap over 750 ms. Disconnect additionally disables motors.
  Departure has a separate watchdog (250 ms in the supplied profile).
- A physical E-stop indication blocks enable and ordinary nonzero drive.
  Software cannot reset the physical device. The July profile records both
  stall bits during a press with motors already disabled. That observation
  establishes neither electrical isolation nor a universal restart sequence.
  Distinguish a physical inspection from clearing a software fault.

## Evidence and verification

At the [paired revisions](../architecture/overview.md#source-revisions), inspect:

- Robot `hardware/patrolbot_hw_server/`: `protocol.cpp` (`classifyDrive`,
  `bumperBlocksDrive`, `motorEnableAllowed`), `patrolbot_server.cpp`
  (`startControl`, `updateControl`, client loop), `undock.cpp` and `undock_profile.conf`.
- Robot `ros2_ws/src/patrolbot_bridge/patrolbot_bridge/`: `bridge_node.py`
  (`_control_service_guarded`, `cmd_vel_callback`), `manual_active.py`,
  `manual_undock.py`, `undock_turn.py`. Watchdog and input policies:
  `ros2_ws/src/patrolbot_navigation/scripts/` (`safety_policy.py`,
  `patrolbot_safety_watchdog.py`, `patrolbot_joy_teleop.py`).
- Dashboard `server/app/commands/gates.py` and `ros2_ws/src/patrolbot_web_bridge/patrolbot_web_bridge/commands.py`
  add request checks; they do not replace the robot predicates.

Runtime review needs correlated request IDs, competing publisher identities,
effective limits, sensor ages, contact mappings, measured stopping distances,
power observations and terminal outcomes across loss and reconnection.
