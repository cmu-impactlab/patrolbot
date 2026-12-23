---
title: Architecture decisions
description: Why PatrolBot separates hardware, motion, localization and dashboard ownership, and what each choice costs.
---

# Architecture decisions

These notes explain the [reviewed source pair](overview.md#source-revisions).
They distinguish reasons recorded in source or engineering history from
trade-offs inferred from the design. The linked references own the current
interfaces and limits.

## Keep one hardware owner

The [legacy direct driver](../packages/rosaria2.md) combined ARIA and ROS.
The SBC now owns the controller and laser; one Pi client translates the
[hardware protocol](../reference/wire-protocol.md) into ROS. This isolates
the SDK from the Pi build but concentrates loss of base observations in one
session. That trade-off follows from the topology; it does not establish
the original hardware selection criteria.

## Prefer fresh samples to a backlog

Slow ROS publication previously put pressure on socket processing.
[Separate publication queues](communication-architecture.md) let the
reader continue processing replies while workers publish the newest
measurements. Intermediate samples can disappear. A continuous stream at
the receiver cannot establish continuous acquisition; check source ages
and repeated controller packets.

## Recover processes at the right level

Respawning a lifecycle smoother leaves it unconfigured. Respawning a
component container alone leaves it empty. The [launch system](../ros2/launch-system.md)
uses a persistent manager for the smoother and tears down the navigation
launch on container exit. Manual input runs outside that failure domain.
It still depends on fresh local evidence and its own interlocks.

## Bind pose to the frame that produced it

A pose can survive a transport reconnect and still be wrong after the
odometry origin changes. A seed can arrive before AMCL has produced a
matching transform. [Localization recovery](../internals/state-machines.md#amcl-and-origin-recovery)
checks identity and observation order instead of relying on elapsed time.
The [Nav2 overlay](../deployment/docker.md#nav2-overlay) supplies specific
readiness and consumption evidence for this baseline. Reassess each patch
when upgrading; reducing warning frequency does not extend freshness.

## Separate navigation recovery from departure

The [navigation tree](../internals/state-machines.md#navigate-and-stop)
can reuse a valid path and tries `BackUp` before rotating. This addresses
apparent dead ends from scan/map disagreement and avoids starting recovery
with a turn against a nearby wall. It does not release a charger.

Charge indications can reassert during separation, and unequal wheel travel
can twist the base. The SBC owns [exclusive departure](../internals/state-machines.md#managed-departure)
so progress, clearance, deviation and faults are evaluated together.
Ordinary `DRIVE` **including zero** is refused during that operation.
The [controller gesture](../operations/controller-undocking.md) has its own
turn and cancellation path. Neither departure grants permission to navigate.

## Keep authority separate from connectivity

Manual recovery can remain possible during a localization hold. A takeover
requests cancellation of both navigation owners; releasing the deadman
must not silently restore a goal. See [motion authorization](../safety/safety-chain.md).

The dashboard serves a paired map catalog rather than depending on a live
robot for each map view. A visible map therefore does not prove the robot
has that revision. [Sessions, leases and bounded queues](../deployment/remote-operation.md)
limit stale control and isolate slow clients, but an inbound command queue
can evict Stop. Delivery and physical stopping need independent evidence.
An earlier interface mismatch also showed why [matching bridge builds](../deployment/docker.md)
matter even when shared schema files agree.

## Retain startup state without runtime writes

Earlier tuning work included mutation controls. Removing runtime writes
did not erase stored limits or resolve interrupted jobs. Resetting to
packaged values could silently raise a limit. Compare
[startup selection](../reference/configuration.md#startup-versus-readback)
with [read-only tuning](../advanced-tuning.md) before interpreting a value.

For dated findings and superseded procedures see the [historical index](../changelog.md).
