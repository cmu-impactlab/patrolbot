---
title: FAQ
description: Answers about the SBC and Pi, remote observation, navigation, deployment, and robot limitations.
---

# FAQ { #faq }

## Architecture { #architecture }

**Why are there two computers?**
: ARIA implements the embedded controller's packet protocol; Nav2 runs on ROS 2 Jazzy.
  PatrolBot keeps ARIA + hardware on the **SBC** and the whole ROS 2 stack on the **Pi**, joined by
  one TCP socket. See [Overview → Design philosophy](architecture/overview.md#design-philosophy).

**Does the SBC run ROS 2?**
: No. It runs one C++ ARIA program (`patrolbot_server`) and streams text over TCP. The Pi is the
  only ROS 2 machine. See [Communication Architecture](architecture/communication-architecture.md).

**Can I `ros2 topic echo` something from the SBC?**
: No — there are no SBC topics. The SBC's data only becomes ROS topics after the bridge republishes
  it on the Pi (`/odom`, `/scan`, `/sonar`, `/battery`, `/diagnostics`).

**Why TCP text instead of a ROS 2 bridge over DDS?**
: The SBC uses a versioned text protocol without joining DDS. Port 7272
  accepts one client reserved for the Pi bridge. See
  [Communication → why a TCP text protocol](architecture/communication-architecture.md#why-a-tcp-text-protocol-and-not-a-ros-2-bridge).

## "It's not working" { #its-not-working }

**RViz shows nothing / "Frame map does not exist."**
: DDS discovery stays on the Pi. From a laptop, use SSH for ROS diagnostics
  or the dashboard. Verify `/scan` and provide a pose only through an authorized
  interface. See [Remote Operation](deployment/remote-operation.md) and
  [Debugging](development/debugging.md#frame-map-does-not-exist--blank-map-in-rviz).

**I changed `patrolbot-launch` and nothing happened.**
: Compare the resolved launch path, installed package, source mounts, and startup revision. See [Updates](deployment/updates.md).

**The robot localizes but won't drive to a goal.**
: Walk the `cmd_vel` chain. Check `teleop_velocity_smoother` activation and
  navigation lifecycle state at goal admission. See
  [Debugging](development/debugging.md#robot-wont-move-under-navigation-but-localization-is-fine).

**The laser scan looks mirrored.**
: Compare the installed laser flip setting and static transform with known wall
  geometry. See [scan and TF diagnostics](development/debugging.md#missing-or-stale-topics).

**`/odom` and `/scan` stopped.**
: Check hardware connectivity, sample rejection and DDS delivery separately.
  Compare session and origin before assuming [pose recovery](internals/state-machines.md#amcl-and-origin-recovery).

**Nav2 restarted itself.**
: Expected if `nav2_container` died — the launch tears down and Docker restarts
  a fresh service container (a component-container respawn would come back empty). See
  [Software Architecture](architecture/software-architecture.md#crash-handling-tear-down-dont-respawn).

## Operations { #operations }

**How do I see what's going on?**
: Use [authorized remote access](deployment/remote-operation.md#remote-access) and
  [Pi status and logs](development/debugging.md#pi-5-status-and-logs).

**How long until the robot is ready after boot?**
: The map/localization services load first; navigation services follow after staged activation.
  Localization requires accepted pose evidence for the current map and odometry origin. See
  [Startup Sequence](internals/startup-sequence.md).

**Does the robot keep running if I lose my dashboard/SSH connection?**
: A running goal can continue after the observer disconnects. The onboard
  [safety chain](safety/safety-chain.md) remains authoritative. If a command
  outcome is uncertain, reconcile current state before retrying. See
  [remote queues and loss](deployment/remote-operation.md#queues-and-loss).

**What speed does navigation request?**
: The supplied RPP configuration requests 0.22 m/s and the Nav2 smoother
  limits linear velocity to 0.26 m/s. See the
  [velocity arbitration chain](safety/safety-chain.md#arbitration-and-obstacle-handling).

**Why is the battery percentage `NaN`?**
: The bridge converts nonnegative controller percentages to fractions. An
  unavailable reading becomes `NaN`. The dashboard's voltage trend is a
  separate estimate. See
  [Sensors → Battery](devices/sensors.md#battery).

## Development { #development }

**Why are there two velocity smoothers?**
: One inside `nav2_container` (smooths RPP output to `cmd_vel_smoothed`) and one in the mobile base
  (`teleop_velocity_smoother`, the final stage before the bridge). The overlapping topic names come
  from remaps. See
  [Software Architecture → cmd_vel chain](architecture/software-architecture.md#the-cmd_vel-arbitration-chain).

**Why can't I just run Nav2 as separate processes?**
: The selected launch composes Nav2 and couples its restart behavior to that
  process. Separate-process behavior needs its own validation. See
  [Software Architecture](architecture/software-architecture.md#the-composed-nav2_container-and-why-composition-is-mandatory).

**Is `rosaria2` used?**
: The standard source profile uses the SBC server and Pi bridge. Direct ARIA through
  the legacy driver requires exclusive hardware access.
  See [rosaria2](packages/rosaria2.md).

**What can't the robot do?**
: It senses obstacles in a single laser plane, so low and overhanging objects are invisible to
  it. Sonar does not populate the planning costmaps and rear coverage is sparse.
  Normal undocking requires a commissioned profile, and E-stop recovery is
  physical. See [Limitations](reference/limitations.md).
