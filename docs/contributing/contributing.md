---
title: Contributing
description: How to contribute to PatrolBot — the two-machine mental model, where code lives, the read-only-on-the-robot rule, and the documentation-in-sync expectation.
---

# Contributing

Start changes in an [isolated workspace](../development/workspace-setup.md).
Identify the affected robot and dashboard consumers before choosing a test.

## Before you start

1. Read the [Architecture Overview](../architecture/overview.md) and
   [Communication Architecture](../architecture/communication-architecture.md). Almost every change
   touches the SBC↔Pi seam in some way.
2. Know [where code lives](../internals/repository-structure.md): the two source
   repositories are distinct from the deployment targets.
3. Skim [Limitations](../reference/limitations.md) so you don't "fix" something that is
   intentionally the way it is (or re-introduce a bug a comment is preventing).

## Ground rules

| Rule | Why |
|---|---|
| **Read-only on the robot unless the change is the task.** | Investigation and docs work must never modify the running robot. |
| **Don't run `rosaria2` alongside the bridge.** | TF and cmd_vel conflicts — see [rosaria2](../packages/rosaria2.md). |
| **Keep `base_shift_correction: False`, `bond_timeout: 0.0`, `MAGICK_THREAD_LIMIT=1`.** | Each prevents a specific crash/OOM. Don't remove "defaults that look removable." |
| **Identify affected artifacts.** | Check installed packages, mounts, overlays and [rollback requirements](../deployment/updates.md). |
| **Keep docs in sync.** | Distinguish source behavior and verified installations. See [Documentation Standards](documentation-standards.md). |

## Workflow

```mermaid
flowchart LR
    A["Pick up an issue / gap"] --> B["Branch in the right repo"]
    B --> C["Reproduce and change the owning layer"]
    C --> D["Build and test in isolation"]
    D --> E["Identify separate integration and physical checks"]
    E --> F["Update README + docs"]
    F --> G["Open PR"]
```

1. **Branch** in the owning repository and record the paired revision.
2. **Make the change** following [Coding Standards](../development/coding-standards.md). Comment any
   value whose reason isn't obvious.
3. **Test** — run the appropriate [test tiers](../development/testing.md).
   Keep physical evidence separate from portable and native results.
4. **Document** — update the package `README.md` and this site for any structural or factual change.
5. **Open a PR** — see [Pull Request Process](pull-request-process.md).

## Good first contributions

The lowest-risk, highest-value kinds of change:

- Add a rejection case to an existing portable test.
- Trace a status field through the mock, server and browser.
- Check launch and package inventory against the selected build.
- Correct documentation against a pinned source or a dated observation.

## Things that need hardware

Hardware timing, wiring and actual stopping require
[supervised acceptance](../development/testing.md#supervised-resilience-acceptance).
The protocol, simulated departures and many interruption paths have
offline tests.
