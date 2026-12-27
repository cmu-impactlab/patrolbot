---
title: "History: CI fixture repair (2026-11-20)"
description: Why selected ROS tests depended on patch files, local packages and test discovery rules.
search:
  exclude: true
---

# First CI remediation tranche — 2026-11-20

**Historical report.** Use [Testing](development/testing.md#native-ros-functional-gate)
for the current image, suite selection and evidence requirements.

## Changes

Tests passed in a checkout but needed additional files in the isolated
image. The recipe included Nav2 patches, navigation and its docking-plugin
dependency for dependency resolution, and the timeout plugin. Supplying a
source fixture did not launch a docking server. Renaming bridge test factories
from `setup` to `make_*` avoided accidental test hooks without disabling
discovery globally.

## Validation

Portable regressions checked build inputs and test selection. The focused
42-test run used a cached toolchain and a staged fixture layout. It did not
establish a clean image rebuild.

## Limits

Review both the files copied **into** an image and the tests actually run
**inside** it. See also [packaging test placement](bloat-audit-2026-11-21.md#packaging-test-placement-correction)
and [native fixture teardown](development/native-fixture-cleanup.md).
