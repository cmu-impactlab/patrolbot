---
title: Legacy components
description: Distinguish retained source, dormant packages and removed experiments from active PatrolBot inputs.
---

# Legacy components

Compare [what is built](../packages/package-overview.md) with
[what is launched](../ros2/launch-system.md) before inferring capability.

## Retained but inactive { #maybe-kept-not-active }

| Component | Boundary in the standard profile |
|---|---|
| [`rosaria2`](../packages/rosaria2.md) | Source only. The direct driver conflicts with the hardware bridge and transform owners. |
| `lms200_sanitizer.py` | Packaged header repair utility. The active stack supplies no `/bad_scan` input. |
| `patrolbot_nav.rviz` | Optional visualization layout, not a runtime process. |
| `patrolbot_docking_plugins` and docking YAML | The plugin is built; no generic dock-in server is launched. |

## Retained active components

- `/input/docking` is used for guarded **departure**. Both velocity muxes
  matter; see [arbitration](../safety/safety-chain.md#arbitration-and-obstacle-handling).
- Both [catalog floors](../deployment/floor-maps.md) are selectable.
  The map validator is shared across repositories.
- `RuntimeGuard` holds a process-lifetime lock even when no later code reads
  its attributes. The [tuning store](../advanced-tuning.md) can constrain
  startup even though runtime writes are unavailable.

## Removed components { #known-dead-code--cleanup-candidates }

Earlier cleanup removed an empty component container, `readlidar.py`, an
unused EKF reference and alternate driver, teleoperation, smoother and
LiDAR launch experiments. Removing a launch file did not remove the
`rosaria2` package. See the [dependency review](../bloat-audit-2026-11-21.md)
for the unused mux file and the [paired review](../review-main-only-2026-11-20.md)
for removed gimbal interfaces.

## How to reclassify a component { #why-this-page-exists }

Trace installation, launch includes, remaps and consumers. Check competing
owners and rejection paths before changing the [component index](component-breakdown.md).
A past installation or a file in Git is not a rollback plan.
