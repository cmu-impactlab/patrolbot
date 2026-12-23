---
title: Maintenance
description: Routine storage, rollback, log, battery, and platform checks for an authorized PatrolBot installation.
---

# Maintenance { #maintenance }

For physical service use the [hardware guide, chapter 7](../reference/hardware-manuals.md#guide).
Before planned maintenance, follow [controlled shutdown](../deployment/robot-deployment.md#controlled-shutdown).

## Disk and Docker images { #disk-and-docker-images }

Use `df -h` and `docker system df` to check the host filesystems and Docker
storage. Allow room for the candidate, running image and rollback artifacts.
Identify image IDs and their roles before targeted cleanup. Preserve the
[rollback set](../deployment/updates.md#capture-the-rollback-set) and reclaim
only artifacts confirmed to be disposable or reproducible.

## Backups { #backups }

Use the [rollback procedure](../deployment/updates.md#capture-the-rollback-set)
for scope and verify archive integrity, access, and off-host availability.
Treat snapshots as private configuration. Retain the outgoing rollback set
through acceptance of its replacement. Verify retention against the deployment
policy.

## Container logs { #container-logs }

The supplied Compose configuration rolls Docker's `json-file` logs at
10 MB with up to five files per configured container. Check the installed
limits and separately account for mounted application logs. See
[status and bounded log collection](../development/debugging.md#pi-5-status-and-logs).

## Battery { #battery }

Review [battery telemetry](../devices/sensors.md#battery) and the
[watchdog voltage threshold](../safety/safety-chain.md#watchdogs-and-emergency-stop).
A low-voltage hold indicates a protection threshold, while capacity requires
separate evidence. For missing voltage, trace controller input, `AUX` parsing,
and ROS delivery.

## The SBC clock { #the-sbc-clock }

Check clock offset and synchronization after a cold boot. Account for the
offset when correlating SBC and Pi logs. If the clock has jumped, use file
hashes to establish artifact identity.

## The SBC platform { #the-sbc-platform }

Verify the installed OS, architecture, service configuration, ARIA libraries,
and access controls before an update. See the
[SBC deployment model](../deployment/robot-deployment.md#sbc-services) and
[platform limitations](../reference/limitations.md).

## Power loss { #power-loss }

After unexpected power loss, inspect physical condition and persistent state.
Re-establish fresh hardware evidence, operation ownership, and localization
as applicable before resuming. See [interrupted work](../internals/state-machines.md#faults-reset-and-interrupted-work)
and [readiness checks](../operations/running-the-robot.md#check-readiness-first).

## Routine checks { #routine-checks }

| When | Check |
|---|---|
| Before operation | Readiness, current hardware and sensor evidence, and transforms required by the operation |
| During routine upkeep | Filesystem and Docker usage, mounted logs, and verified backup retention |
| On redeploy | Running image identity, source digest, and rollback set using [deployment verification](../deployment/robot-deployment.md#deployment-verification) |

<!-- SPDX-License-Identifier: Apache-2.0 -->
