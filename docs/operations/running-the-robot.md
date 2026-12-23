---
title: Running the Robot
description: Operator workflow for startup, readiness, manual driving, departure, navigation, and controlled shutdown.
---

# Running the Robot { #running-the-robot }

Use this workflow on an authorized, commissioned robot. Review the
[Safety Chain](../safety/safety-chain.md) and [Limitations](../reference/limitations.md)
before commanding motion. For development, start with the
[offline first run](../getting-started/quickstart.md).

## Check readiness first { #check-readiness-first }

From the deployed robot checkout on the Pi, collect the
[readiness report](../development/debugging.md#pi-5-status-and-logs).
Container health establishes process availability. Check fresh hardware
evidence, actual rest, and who owns motion before issuing an operation.
The status report infers SBC availability from odometry, which can also be
missing when a live link delivers [rejected samples](../devices/sensors.md#wheel-motion-gyro-and-odometry).

## Bring the stack up { #bring-the-stack-up }

Follow the [Pi startup procedure](../deployment/robot-deployment.md#raspberry-pi).
Bringup hosts the joystick, mux, final smoother, and watchdog. The bridge
owns the SBC connection. Navigation runs the composed Nav2 stack. The web
bridge is optional. Use [deployment verification](../deployment/robot-deployment.md#deployment-verification)
and [staged activation](../architecture/execution-flow.md#nav2-staged-activation)
to determine readiness.

## Bring the stack down { #bring-the-stack-down }

Follow [controlled shutdown](../deployment/robot-deployment.md#controlled-shutdown).
Confirm physical rest and disabled motors locally and reconcile outstanding
operations before stopping services. For emergencies, use the physical
[E-stop](../safety/safety-chain.md#watchdogs-and-emergency-stop).

## Verify the data path { #verify-the-data-path }

Check that accepted odometry and scan samples advance, the hardware session
is current, and `odom → base_link` is available. Verify `map → odom`, map
identity, and localization separately when the operation requires them.
Follow [topic and TF diagnostics](../development/debugging.md#missing-or-stale-topics).

## Manual driving { #manual-driving }

Use the [gamepad controls](../devices/interfaces.md#controls) and check
[motion ownership](../internals/state-machines.md#manual-takeover). An RB press
requests goal cancellation. A canceled goal stays canceled. Manual input
joins the velocity chain after Collision Monitor. Maintain physical clearance
and consult the [remaining checks](../safety/safety-chain.md#arbitration-and-obstacle-handling).

## Enabling motors { #enabling-motors }

Motor enable is a separate operation from ordinary driving. Check the
[authorization matrix](../safety/safety-chain.md#command-by-state) and
[service contract](../ros2/services.md) for request IDs and outcome handling.
Use the guarded departure workflow for charger release and separation.
Resolve uncertain results against fresh hardware evidence before retrying.

## Undocking { #undocking }

Use the manager's `/patrolbot/undock` action for
[managed departure](../internals/state-machines.md#managed-departure).
Verify the installed profile matches the physical dock. The SBC supervises
charger release and reverse using local evidence, including rear sonar and
contact. After a verified stopped handoff, the bridge supervises a bounded
Nav2 Spin. Establish valid localization separately before navigation.

[Controller manual undocking](controller-undocking.md) uses an SBC-owned
turn and requires a matched, commissioned release. For either path,
reconcile clearance and physical rest after partial or uncertain outcomes.
Use the [fault-specific recovery](../internals/state-machines.md#faults-reset-and-interrupted-work).

## Navigation goals { #navigation-goals }

Check the active map revision, current localization, and navigation
readiness before submitting a goal. Use the surveyed dock pose only at the
matching confirmed dock and floor. Use an authorized pose for the actual
location elsewhere.

See [dashboard command admission](../deployment/remote-operation.md#command-boundary)
and the [ROS action contracts](../ros2/actions.md) for single destinations,
ordered poses, and waypoint patrols. Follow the [goal execution trace](../internals/state-machines.md#navigate-and-stop)
to interpret feedback, recovery motion, and completion.

## Monitoring { #monitoring }

Use the [dashboard or authorized Pi-side diagnostics](../deployment/remote-operation.md#supported-observation-path).
Check the freshness of base state and diagnostics when interpreting faults,
stalls, motor enable, and E-stop. Use [Troubleshooting](../troubleshooting/symptoms.md)
to identify the failing boundary.

<!-- SPDX-License-Identifier: Apache-2.0 -->
