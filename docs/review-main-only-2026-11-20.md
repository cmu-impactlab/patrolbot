---
title: "History: paired safety review (2026-11-20)"
description: How departure guards and command ownership changed across the robot and dashboard.
search:
  exclude: true
---

# Paired safety review — 2026-11-20 { #fixes-only-review-backport-to-main }

**Historical summary.** See [motion authorization](safety/safety-chain.md)
and [dashboard integration](deployment/remote-operation.md) for the reviewed source pair.

## Scope

The review separated fixes to departure, command handling and recording
from changes to configuration. Unsupported gimbal interfaces were removed
rather than presented as a device capability.

## Acceptance boundary

Results from a broader change set could not establish compatibility for
the smaller one. The review compared the selected source and both consumers.

## Source disposition

Checking departure deviation only during reverse left the transition to
clearance and handoff uncovered. The shared guard was extended across that
transition. Manual turning retained independent odometry bounds.

## Scope audit

The paired review checked matching teleoperation and tuning contracts and
map data. Matching files alone do not verify the installed ROS types.

## Completed portable evidence

Portable tests exercised the departure logic and command contracts without
the base. See the [current test selection](development/testing.md).

## Native and browser evidence

The historical isolated runs exercised ROS and browser paths. Native lint
was excluded and teardown warnings were observed. The subsequent
[CI repair](ci-first-tranche-2026-11-20.md) addressed fixture and discovery differences.

## Independent review

Stop could race registration of an undock result callback. The correction
preserved the original operation ID for cancellation and covered callback
failure and motor-disable orderings. An acknowledgment alone cannot confirm
rest. See [interrupted work](internals/state-machines.md#faults-reset-and-interrupted-work).

## Release boundary { #main-merge-acceptance }

A source compatibility check does not approve deployment. Use the
[release evidence requirements](contributing/release-process.md).
