---
title: "History: V1 acceptance plan (2026-11-22)"
description: What the historical V1 plan distinguished about software tests, installed evidence and physical acceptance.
search:
  exclude: true
---

# V1 deployment acceptance — 2026-11-22

**Superseded plan, not a commissioning record.** Start with the
[release review](../contributing/release-process.md). The old network settings
and dashboard prerequisites are not instructions for the current profile.

## Evidence boundaries and release binding

The plan separated offline tests, isolated native tests, stationary inspection
and supervised physical trials. Each answers a different question. Results
belong to a particular robot and dashboard revision pair, images, maps,
configuration and hardware profile.

## Historical review matrix { #matrix-for-recent-merged-work }

### Robot { #core-6986 }

The plan distinguished manual departure from managed departure and both
from ordinary deadman driving. Receiver loss during an automatic maneuver
is not equivalent to releasing the deadman. Compare the
[controller path](controller-undocking.md) and [managed sequence](../internals/state-machines.md#managed-departure).

### Dashboard { #dashboard-3043 }

The review tracked Stop during delayed acceptance, loss of ownership,
reconnect and persistent faults. A missing result leaves the outcome
unknown. Correlate the original operation before recovery; a new session
does not settle it. See [commands and queues](../deployment/remote-operation.md#command-boundary).

## Offline and isolated native tests { #reproducible-offline-and-isolated-native-gates }

<a id="43-source-and-current-contract-parity-in-its-supported-locked-test-environments"></a>
Portable contract checks could detect schema drift. They could not show
that the installed middleware delivered the same messages. The
[test guide](../development/testing.md) separates those checks.

## Stationary evidence { #stationary-procedures-separate-deployed-observation-authority }

A historical docked observation retained localization validity for about
90 minutes under one map, seed and origin. It did not measure moving
accuracy, continued scan convergence or endurance away from the dock.
Verify discovery against the [network profile](../deployment/network-setup.md).

## Physical evidence { #motion-procedures-explicit-separate-authority-required }

The plan required separate supervision and independent evidence of clearance,
rear coverage, stopping and rearming. A zero request, a timeout or a simulated
fault cannot establish physical rest. See [motion authorization](../safety/safety-chain.md).

## Limits of the evidence { #remaining-open-issue-closure-evidence }

An isolated recovery sequence did not establish natural recovery from a
stalled navigation goal. Sensor alignment, moving pose accuracy and power
integrity each required measurements beyond software test results.

## Localization and departure { #paired-dashboard-change-is-required-for-missing-amcl }

An earlier dashboard gate tied undock to a fresh AMCL pose. In the
[reviewed pair](../architecture/overview.md#source-revisions), managed
departure does not require an AMCL refresh. Local safety, readiness and
ownership checks still apply. Successful departure neither seeds a pose
nor authorizes global navigation, which requires trusted localization.

## Recovery { #current-blockers-requiring-honest-triage }

After interruption, distinguish the operation result, motor state and
measured motion. Follow [fault and reset semantics](../internals/state-machines.md#faults-reset-and-interrupted-work)
and [rollback requirements](../deployment/updates.md) for the selected revision.
