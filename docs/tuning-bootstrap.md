---
title: Historical tuning bootstrap preflight
description: Explain the offline preview's clean-state checks and candidate digests.
search:
  exclude: true
---

# Historical tuning bootstrap preflight { #tuning-bootstrap-preflight-read-only }

This historical note records the design of the offline preview. For the current
selection of configuration at boot, see
[startup versus readback](reference/configuration.md#startup-versus-readback).

## Preview inputs { #command }

The bridge module `config_bootstrap.py` takes explicit registry and state
directory paths. It inspects the store and generates a candidate without
creating state, acquiring a writer lock or contacting ROS.

## Report { #report }

The `patrolbot-tuning-bootstrap/1` report distinguishes
`clean_uninitialized`, `already_initialized`, `damaged` and `refused`
states. It includes durable parent-directory availability. A clean preview
describes candidate revision 1, the packaged YAML defaults digest and the
generated consumer configuration digest. Write, activation, live readback and
migration eligibility are all reported as false.

## Fail-closed behaviour { #fail-closed-behaviour }

The preview reuses `RevisionStore.state()` for clean-state classification.
An existing initialized store is refused, as are damaged markers or manifests
and symlinked state directories. The registry reader requires a bounded regular
file and rejects final symlinks, FIFOs and duplicate JSON keys. Missing
packaged inputs, invalid registry structure and oversized reports also cause
refusal. See the bridge's `test_config_bootstrap.py` for the source checks.

## Interpreting candidate digests { #honesty-notes }

Generation clamps producer targets to the effective ceiling and records such
cases under `clamped_producers`. Digests identify the local packaged inputs and
generated artifacts. Commissioning must establish whether the installed
baseline matches those inputs. Unknown existing deployments may have lower
limits that packaged values would raise. See the
[exact-match baseline import design](tuning-baseline-import.md).
