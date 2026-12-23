---
title: Troubleshooting
description: Symptom-first checks for motion holds, controller feedback, Nav2, telemetry, departure, and deployment.
---

# Troubleshooting { #troubleshooting }

Capture the symptom, time window, and current hardware session before
changing anything. Start with [Pi status and logs](../development/debugging.md#pi-5-status-and-logs).
For build or sign-in issues, use the [build triage](../development/debugging.md#docker-and-build-failures)
or [dashboard diagnostics](../development/debugging.md#dashboard-and-authentication).

## The robot does not move { #the-robot-does-not-move }

### Motors are disabled { #motors-are-disabled }

Check fresh `/patrolbot/base_state` and diagnostics. `DRIVE` cannot enable motors.
Do not issue a power request to diagnose a hold. Check the
[authorization matrix](../safety/safety-chain.md#command-by-state).

### The E-stop is latched { #the-e-stop-is-latched }

Software reports E-stop but cannot clear the physical device. Verify local
recovery, motor state and outstanding operation ownership independently.

### The safety watchdog is holding a stop { #the-safety-watchdog-is-holding-a-stop }

Check the hold reason and the age of scan, odometry, battery, and base state.
A lost SBC link can stale several inputs at once. Exclusive SBC motion has
a separate lease watchdog. See [watchdog behavior](../safety/safety-chain.md#watchdogs-and-emergency-stop).

### The robot is docked { #the-robot-is-docked }

Ordinary nonzero `DRIVE` requires confirmed clearance. A charge bit alone
does not establish contact or clearance. For departure see
[Running the Robot](../operations/running-the-robot.md).

## The F710 does not vibrate for a blocker { #the-f710-does-not-vibrate-for-a-blocker }

Confirm the F710 is in XInput mode, its input device is present, and
`/joy` is fresh. The `joy_node` message `No haptic (rumble) available`
points to the force-feedback device path. Check the bringup input mount,
permissions, and feedback logs. See [blocker rumble](../devices/interfaces.md#blocker-rumble).

The handheld's Vibration button can suppress rumble even when Linux reports
successful playback. Check local acknowledgement and the AA batteries
before changing ROS or container settings. Observe feedback during an
already authorized operation with a reported blocker.

## The robot freezes mid-doorway { #the-robot-freezes-mid-doorway }

Compare localization and clearance against the inflated costmap. Then trace
controller output through Collision Monitor and the final mux. The configured
controller disables internal collision detection; the downstream monitor
can still stop the robot. See [obstacle layers](../packages/patrolbot_navigation.md#obstacles-in-a-changing-building).

## Every Nav2 node died at once { #every-nav2-node-died-at-once }

Nav2 components share one process. Inspect the first exit in the
[navigation logs](../development/debugging.md#pi-5-status-and-logs), then
compare scan and TF timestamps across the restart. The supplied navigation
configuration disables `base_shift_correction` after a historical reconnect
failure involving a scan older than the rebuilt TF cache.

## Nav2 came back empty after the SBC returned { #nav2-came-back-empty-after-the-sbc-returned }

Distinguish absent components from configured but inactive ones. Check the
[launch group](../ros2/launch-system.md), `odom → base_link`, current epoch,
map identity, seed acceptance and pending lifecycle calls. A transform tolerance
is not a component loading deadline. A returned socket does not release a
[localization hold](../internals/state-machines.md#amcl-and-origin-recovery).

## Goals abort with "Failed to make progress" { #goals-abort-with-failed-to-make-progress }

Compare measured displacement to the configured progress checker. Trace the [velocity chain](../development/debugging.md#robot-wont-move-under-navigation-but-localization-is-fine).
An obstacle, a hold and a hardware refusal can all prevent progress.

## Goals abort with "Costmap timed out waiting for update" { #goals-abort-with-costmap-timed-out-waiting-for-update }

Compare actual scan, TF, and costmap update latency with the installed
control and update rates. See [topic and TF checks](../development/debugging.md#missing-or-stale-topics).

## Goals are rejected immediately { #goals-are-rejected-immediately }

Locate the rejecting layer: dashboard session or owner, map revision and
localization, or navigation lifecycle. Odometry rejection can occur on a live link.

## `/odom`, `/scan`, `/sonar` and `/battery` all went silent together { #odom-scan-sonar-and-battery-all-went-silent-together }

Check `link_connected`, session changes and bridge liveness. The common
socket is one failure point, but a stopped bridge or DDS mismatch can look
similar. Compare [session and topic evidence](../development/debugging.md#missing-or-stale-topics).

!!! warning "Do not open a second client"
    Only one bridge client is expected on port 7272. Opening another to "check the protocol"
    disturbs the session the robot is using.

## The robot drifts or jumps while undocking { #the-robot-drifts-or-jumps-while-undocking }

Distinguish measured chassis motion from a changed `map → odom` estimate.
Inspect encoder progress, lateral drift, yaw, clearance and the hardware
session before attributing a jump to AMCL. [Managed departure](../internals/state-machines.md#managed-departure)
uses local evidence; a global estimate is not a substitute for clearance.

## Undock refuses with `HARDWARE_PROFILE_UNCOMMISSIONED` { #undock-refuses-with-hardware_profile_uncommissioned }

The server did not accept its hardware profile for this operation. Check
installed profile validity and measured mappings. The file in Git cannot
identify a different physical dock or prove the installed settings.

## Undock stops immediately with `SENSOR_BLOCKED` { #undock-stops-immediately-with-sensor_blocked }

Exclusive reverse uses SBC rear checks. Inspect channel age, near-field validity
and minimum range. A fresh close echo differs from a missing reading. See
[sonar acquisition](../devices/sensors.md#sonar).

## The dock state is stuck at `FAULT_STOPPED` { #the-dock-state-is-stuck-at-fault_stopped }

Inspect the physical fault and fresh stationary evidence before considering
`/patrolbot/dock_reset`. This is distinct from acknowledging a manual operation
or restarting software. Check the [reset predicates](../internals/state-machines.md#faults-reset-and-interrupted-work).

## RViz or `ros2` CLI on a laptop sees nothing { #rviz-or-ros2-cli-on-a-laptop-sees-nothing }

The deployed discovery policy confines DDS to the Pi. Use the
[dashboard or authorized Pi-side ROS diagnostics](../deployment/remote-operation.md#supported-observation-path).

## The robot reports front bumper contact while docked { #the-robot-reports-front-bumper-contact-while-docked }

Verify actual contact and the installed panel mapping. A docked indication
alone cannot explain a pressed panel. The SBC applies independent
[directional checks](../safety/safety-chain.md#arbitration-and-obstacle-handling).

## A deployment change had no effect { #a-deployment-change-had-no-effect }

Compare the running image ID and installed files with the intended revision.
The bridge reads a mounted parameter file; installed code can still be older.
Check effective startup state, mounts, overlay order and role recreation in
the [candidate review](../deployment/updates.md#review-a-candidate).

<!-- SPDX-License-Identifier: Apache-2.0 -->
