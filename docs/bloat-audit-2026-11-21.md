---
title: "History: dependency cleanup (2026-11-21)"
description: Why removing an unused mux file left two active velocity arbiters and why packaging tests moved.
search:
  exclude: true
---

# Dependency cleanup — 2026-11-21 { #narrow-core-bloat-cleanup-2026-11-21 }

**Historical report.** For current component status see [Legacy components](internals/legacy-components.md)
and the [launch map](ros2/launch-system.md).

## Audited scope and evidence

The review followed package installation, launch includes and consumers.
Navigation used the custom joystick node and catalog maps with AMCL. Neither
`teleop_twist_joy` nor `slam_toolbox` had a direct launch consumer there.

## Actual changes

The cleanup removed the direct dependencies, four private helpers and an
unloaded `twist_mux.yaml`. It did **not** remove the main velocity mux or
Nav2's `nav_command_mux`. Guarded departure uses docking and turn inputs even
without an automatic dock-in server. See [motion arbitration](safety/safety-chain.md).
Removing direct dependencies alone establishes no image-size saving.

## Retained and deferred

No callers in one checkout does not prove that an exported API is unused.
The review kept `FixedOperationPlan`, `HOST_SERVICES`, `plan=` injection,
`RevisionStore.require_initialized` and the packaged laser sanitizer.
Both catalog floors remained selectable.

## Local verification

Portable tests covered exports, strict parsing, readiness refusal, package
selection and mux inputs. One assumption about test files escaped that run.

### Packaging test placement correction

The native image did not copy the floor-validation recipe. Assertions that
read Dockerfiles moved to `contracts/test_native_build_sources.py`, where
the whole checkout is available. Navigation tests retained the launch,
dependency and installation checks that fit the native fixture.

## Remaining gates

Source checks do not verify a built image. Use the [test tiers](development/testing.md)
and [image checks](deployment/docker.md) for the revision under review.
