---
title: Historical tuning baseline import
description: Record the exact-match rules for importing a local configuration baseline.
search:
  exclude: true
---

# Historical tuning baseline import { #baseline-aware-initialization-unit-tested-foundation }

This historical note records the local library design behind
`RevisionStore.initialize_from_baseline`. It provides context for reviewing
[configuration provenance](reference/configuration.md#startup-versus-readback).
Current [dashboard tuning](deployment/remote-operation.md#reset-and-readback)
is read and status only.

## Explicit baseline bundle { #explicit-baseline-bundle }

The version-1 JSON contract `patrolbot-tuning-baseline` binds canonical UUIDs
`capture_id` and `source_session_id` to the reviewed `registry_digest` and
`defaults_digest`. It requires `observed_values` for every applicable editable
non-protected ID and complete `observed_artifacts` for `bringup.yaml` and
`navigation.yaml`, including protected settings and producer-specific limits.

The parser rejects missing or extra fields, malformed types, non-finite values,
duplicate JSON or YAML keys and incompatible provenance. The generator must
reproduce both consumer configurations exactly. Partial observations and
unrepresentable slower limits are refused because falling back to packaged
values could increase speeds. Bundle contents establish provenance for
comparison. Freshness and authority require separate evidence.

## Persistence behavior { #persistence-behavior }

The trusted local API validates the administrator actor, bounded reason and
bundle before creating state. The single-writer lock, immutable checksummed
revisions, fsynced atomic writes and audit records protect revision 1.
Generation and defaults digests are rechecked before writing. Imports preserve
the observed values and provenance. Existing state is refused, and an
interruption leaves an explicit recovery problem. On reopen, the committed
ACTIVE pointer selects startup configuration.

## Verification boundary { #verification-boundary }

The bridge's `test_tuning_baseline.py` and `test_tuning_baseline_store.py` cover
strict parsing, lower-speed preservation, actor refusal, input immutability,
reopen behavior, interrupted initialization and competing writers with synthetic
bundles and temporary directories. A real baseline still requires verified
capture, provenance and authority on the installed system. See the
[historical clean-state preflight](tuning-bootstrap.md).
