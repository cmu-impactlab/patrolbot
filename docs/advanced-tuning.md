---
title: Advanced tuning
description: Inspect current tuning, startup revisions and historical job status.
---

# Advanced tuning { #advanced-tuning-contract-and-read-only-runtime-foundation }

The robot service `/patrolbot/tuning` supports **read and status only**. Save,
apply, redeploy and restore were removed from the runtime. Legacy keys and
enablement flags cannot bring those operations back. The snapshot reports the
restriction in `write_disabled_reason`, with compatibility write and activation
flags set to false.

| Question | Where to look |
| --- | --- |
| What did startup select? | [Configuration ownership and startup selection](reference/configuration.md#startup-versus-readback). When stored state is required, boot selects the committed ACTIVE revision. A retained DESIRED revision can still describe pending changes. Missing or corrupt expected state fails closed. |
| What is running now? | [Dashboard readback and job status](deployment/remote-operation.md#reset-and-readback). Distinguish observed parameters, verified active values and packaged YAML starting values. |
| Why is motion or navigation still held? | An unsettled historical job can hold motion across restart. A pending navigation-admission record can also survive a completed job. Consult [interrupted work](internals/state-machines.md#faults-reset-and-interrupted-work) and [motion authorization](safety/safety-chain.md). |
| How should a source value be interpreted? | [Tuning parameter rules](tuning-parameter-rules.md) covers packaged YAML, the versioned registry and Nav2 Jazzy domains. |

The [historical readiness record](tuning-code-readiness.md) explains durable
recovery and points to the archived notes on observations, baseline import and
bootstrap preflight.

## Evidence boundary { #evidence-boundary }

Check the exact revision, generated digest and fresh parameter values before
calling a committed revision active at runtime. A status reply cannot release a
hold or re-arm motion. The ordinary Pi drive envelope is **0.30 m/s and
0.70 rad/s**. Lower producer limits still apply, and usable lower speed bounds
require commissioning evidence. See the [safety evidence requirements](safety/safety-chain.md#evidence-and-verification).

The portable schema, registry, validator and fixtures live in `contracts/`.
Check byte-for-byte parity of the shared artifacts on the paired revisions.
Source and unit checks leave installed package versions, native parameter
behavior and physical acceptance open. See [paired contract checks](development/testing.md#dashboard-and-paired-contracts).
