---
title: Controller manual undocking
description: Start-button departure controls, safety and recovery conditions, release requirements, and dated observations.
---

# Controller manual undocking { #controller-manual-undocking }

Use this workflow only on a matched release commissioned for the robot and
dock. See the [Safety Chain](../safety/safety-chain.md) for motion authorization
and [managed departure](../internals/state-machines.md#managed-departure) for
the dashboard path.

## Controls and sequence { #controls-and-sequence }

With the [Logitech F710 in XInput mode](../devices/interfaces.md#logitech-gamepad-manual-override),
release all buttons and triggers and center both sticks and the D-pad. With
the robot stationary, confirmed docked, and actively charging, hold **Start
for one second** with RB released. The gesture dispatches once.

The SBC disables motors for charger release, verifies release, enables for
reverse, then stops and verifies separation before an encoder-controlled
counterclockwise half-turn. The reviewed profile specifies a 0.53 m reverse
at 0.10 m/s and a turn capped at 0.70 rad/s with a 20 s deadline. On success,
the robot stops with motors enabled. Release all controls, then press RB
anew for manual driving. A prior goal or localization seed stays retired.

Release Start after the initial hold, then press it again to request
cancellation. The release itself and controller disconnect leave the operation
running. If reconnecting with Start held, release it before pressing again.
Use the physical E-stop in an emergency.

## Independence and safeguards { #independence-and-safeguards }

The SBC turn uses local encoder and scanner evidence, independent of AMCL,
map selection, and Nav2 readiness. Admission requires a current hardware
session, known encoder origin, fresh finite motion and scanner evidence,
and a commissioned profile. A competing or unresolved owner blocks
admission. Ordinary joystick input and the LiDAR-power gesture are
suppressed during departure.

The phase checks cover release, travel, clearance, sonar, faults, stalls,
E-stop and deadlines. The independent SBC lease watchdog supervises motion.
The turn checks its front laser zone and rear sonar, within the documented
[sensor coverage limits](../reference/limitations.md). An initially dock-held
front bumper panel is tolerated until that panel releases. New contact stops
the operation. Either bumper group blocks the turn.

### Motor-on recovery is conditional { #motor-on-recovery-is-conditional }

After proven full separation, a confirmed recoverable obstacle or bumper
stop, or a Start cancellation, can retain existing motor power if hardware
conditions permit. Clear the input and use a fresh RB press for any authorized
manual handoff. Front contact blocks forward drive, rear contact blocks
reverse, and either blocks rotation.

Incomplete clearance, unknown results, stale hardware evidence, critical
faults, stalls, or E-stop require fail-safe handling. Recovery never powers
disabled motors. Verify actual rest and contact, then follow
[fault-specific recovery](../internals/state-machines.md#faults-reset-and-interrupted-work)
before issuing another request.

## Implementation and deployment boundary { #implementation-and-deployment-boundary }

The bridge owns gesture admission, dispatch, cancellation correlation, and
manual handoff. The SBC advertises `MANUAL_UNDOCK_V1` and performs the full
maneuver. The bridge requires this capability before dispatch. The joystick
and feedback run in bringup.

Coordinate SBC, Pi image, launch and Compose changes, plus generated interfaces
and their consumers when fault readback changes. Check for duplicate joystick
publishers and use [Updates](../deployment/updates.md#decide-what-must-move-together)
for compatibility and rollback. See [dashboard reset and readback](../deployment/remote-operation.md#reset-and-readback)
for operator acknowledgement.

<a id="fault-recovery-follow-up-2026-10-27-not-deployed"></a>

### Historical fault-recovery observation (2026-10-27) { #historical-fault-recovery-observation-2026-10-27 }

A supervised attempt reversed about 0.56 m and stopped before completing
the half-turn with `turn_path_blocked`. A fresh 0.168 m rear sonar return
was observed after the stop, inside the commissioned 0.20 m near-field floor. The robot was later returned to the charger, so that attempt's
clearance evidence expired.

The follow-up distinguished a fresh near-field return from missing or stale
evidence when deciding whether existing motor power could be retained after
proven separation. A near return still blocks the automatic turn. It also
added correlated fault readback and guarded operator acknowledgement. Deployment
and physical acceptance of the follow-up remained unverified in that record.

## Verification boundary { #verification-boundary }

Before enabling this workflow, use the
[deployment verification](../deployment/robot-deployment.md#deployment-verification)
and [supervised acceptance](../development/testing.md#supervised-resilience-acceptance)
criteria for the installed release. Verify departure, obstacle and E-stop
handling, cancellation, stopped completion, and manual handoff on the
commissioned hardware.
