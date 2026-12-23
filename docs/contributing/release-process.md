---
title: Release review
description: Bind a robot and dashboard release to source, images, test evidence and a rehearsed restore.
---

# Release review

<a id="release-process"></a>
<a id="versioning"></a>

The [documentation changelog](../changelog.md) uses calendar versions. A release name,
ROS package version and running image ID answer different questions.
Keep the paired source and artifact evidence together.

```mermaid
flowchart LR
    A["Pin both source trees"] --> B["Portable and native checks"]
    B --> C["Review paired artifacts"]
    C --> D{"Restore rehearsed?"}
    D -->|No| E["Hold release"]
    D -->|Yes| F["Review installation evidence"]
    F --> G["Separate supervised acceptance"]
```

## What a release pins

<a id="cutting-a-release"></a>
<a id="3-confirm-the-load-bearing-configuration"></a>
<a id="5-record-the-environment"></a>
<a id="package-metadata"></a>

Record both SHAs and dirty status, target platform, resolved dependencies,
build commands, base and final image IDs, source and patch digests, installed
interface definitions, map revisions, hardware profile identity, selected
configuration and prior recovery set. Attach dated test reports with
skips and unresolved failures. Keep private values out of published notes.

## Rehearse a source comparison

<a id="4-tag"></a>

In `patrolbot-dashboard/` with the historical Git tag available:

```bash
python3 -B scripts/verify_release.py infrastructure/releases/observed-20261015.json \
  --source-ref deployed/dashboard-20261015
```

The [checker](https://github.com/cmu-impactlab/patrolbot-dashboard/blob/ed352b20bdab79df5bdc095cc06a5177bf59b201/scripts/verify_release.py)
compares 62 historical files at that ref. Look for `passed: true`,
`live: false`, `physical_acceptance: false`. This example demonstrates
comparison, not which revision to deploy. For another release use its
reviewed manifest and matching source ref. Omitting the ref compares
the worktree. The separate live option contacts hosts and public assets;
keep it out of offline review.

## Acceptance record

<a id="1-verify-the-deployed-state"></a>
<a id="2-run-the-test-set"></a>
<a id="6-write-the-changelog-entry"></a>
<a id="documentation"></a>

Check [portable and native results](../development/testing.md), the
[Nav2 overlay](../deployment/docker.md), [map package](../deployment/floor-maps.md)
and a [restore rehearsal](../deployment/updates.md) before handing off.
Record host verification and physical approval separately. Maintain the
previous recovery set until those results are accepted. A successful
documentation build or merge supplies none of that runtime evidence.
