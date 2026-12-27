---
title: Historical tuning code readiness
description: Record the retired write design and retained startup and recovery invariants.
search:
  exclude: true
---

# Historical tuning code readiness { #advanced-tuning-codeunit-readiness-not-deployment-acceptance }

This October 2026 source and unit-stage record describes an earlier design whose
runtime write path has been superseded. See [current tuning](advanced-tuning.md)
and [dashboard readback](deployment/remote-operation.md#reset-and-readback).

## Retained startup and recovery invariants { #implemented-paths }

The design separated durable desired records, committed ACTIVE artifacts and
verified running parameters. Immutable revisions, digest-checked startup files
and a durable job journal preserve that distinction across restarts. An
unsettled job can still hold motion. A policy hold and a job hold are tracked
independently, so restoring policy cannot clear an unsettled job.

A completed historical configuration job can still have pending navigation
admission. That record survives a bridge-only restart. Recovery requires a
fresh operator pose seed and acknowledgment that the global costmap consumed
the selected map. Manual control retains its own safety gates. See
[localization and map recovery](internals/state-machines.md#localize-on-a-map)
and [motion authorization](safety/safety-chain.md).

## Retired runtime write design { #configuration-remains-opt-in }

The earlier design separated saving from activation and used fixed-node
lifecycle reload with exact parameter verification. Retained artifacts and old
capability fields document that design. The current service refuses runtime
mutations even with legacy credentials or flags.

## Offline guard and recovery design { #local-operator-tools-implementation-only-do-not-run-on-the-robot-yet }

The root-local clean-install initializer requires reviewed registry, defaults
and generated configuration digests. A durable initialization marker makes
deleted or damaged prior state distinguishable from a clean install. The
startup wrapper holds consumer locks to exclude initialization or recovery
while guarded consumers run.

Offline last-good recovery binds the exact job, revision and digest with
guarded consumers stopped. It changes startup and journal state while preserving
desired revisions and history. Runtime verification remains unknown until measured. See
[configuration ownership](reference/configuration.md#startup-versus-readback)
and [interrupted work](internals/state-machines.md#faults-reset-and-interrupted-work).

## Unit-stage verification { #unit-stage-verification }

In the bridge package, `test_tuning_initialize.py` and
`test_tuning_recover.py` cover initialization and recovery guards, including
exclusion of running consumers. `test_epoch_tuning_hold.py`,
`test_tuning_policy_hold.py` and `test_tuning_map_gate.py` cover motion holds
and navigation admission. The historical
[baseline import](tuning-baseline-import.md),
[bootstrap preflight](tuning-bootstrap.md) and
[observation notes](live-tuning-readback.md) point to their focused checks.

## Outstanding acceptance evidence { #deferred-gates-do-not-mistake-unit-success-for-these }

Native ROS behavior at pinned versions, installed image and mount provenance,
publisher ownership and physical motion acceptance require independent
evidence. See [deployment verification](deployment/remote-operation.md#verification-boundary)
and [safety evidence](safety/safety-chain.md#evidence-and-verification).
