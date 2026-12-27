---
title: Changelog and engineering history
description: Historical documentation corrections and engineering reports, with links to current implementation and release evidence.
---

# Changelog

This is a historical index. For current behavior start at the
[reviewed revisions](architecture/overview.md#source-revisions) and
[architecture decisions](architecture/decisions.md). For an installation,
compare the [release evidence](contributing/release-process.md). A report
date or calendar version does not identify a running image.

## 2026.08

The August documentation introduced safety, operations, maintenance,
troubleshooting and reference pages. It corrected three common misreadings:

- Rear sonar can stop a filtered automatic command. It does not add obstacles
  to the global plan. The ROS bumper option does not switch off SBC checks.
- The automatic and final smoothers are different stages. See
  [motion arbitration](safety/safety-chain.md#arbitration-and-obstacle-handling)
  for the paths that traverse them and the limits that apply.
- The backup directory and checksum files previously described could not be
  assumed to exist. [Verify the recovery set](deployment/updates.md) directly.

## Engineering reports

These are dated observations or superseded plans, not additional releases.

| Record | Why it matters |
|---|---|
| [Pi layout](deployment/pi-home-layout.md) | Separating diagnostics from bind mounts and rollback data |
| [October 2026 tuning design](tuning-code-readiness.md) | Earlier mutation design versus the current read-only contract |
| [2026-10-27 controller recovery](operations/controller-undocking.md#fault-recovery-follow-up-2026-10-27-not-deployed) | Why clearance affects recovery |
| [2026-11-20 paired review](review-main-only-2026-11-20.md) | Departure handoff and Stop ordering |
| [2026-11-20 CI repair](ci-first-tranche-2026-11-20.md) | Test discovery and isolated image inputs |
| [2026-11-21 dependency cleanup](bloat-audit-2026-11-21.md) | Unused files versus active channels |
| [2026-11-22 V1 acceptance plan](operations/v1-deployment-acceptance-20261122.md) | Limits of earlier localization and release evidence |

For new entries follow the [history policy](contributing/documentation-standards.md#versioning-and-history).
