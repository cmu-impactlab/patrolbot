---
title: Updates, backup and rollback
description: Determine what must change together and how to verify a recoverable robot and dashboard release.
---

# Updates, backup and rollback

<a id="updates"></a>

Review a change as a matched set. A previous Git commit cannot recover
the installed binary, site profile, state volume or dashboard database.
Keep deployment evidence and backups private.

## Capture the rollback set

<a id="updating-the-sbc-server"></a>
<a id="1-capture-the-rollback-artifact-the-binary-not-the-source"></a>

Before rollout, resolve the **actual** running state. Preserve a verified
off-host copy and test restoration in isolation. Record recovery owner,
timestamp, hashes, free space and the point after which new writes would
be lost. Keep both current and previous images available by immutable ID.

| Boundary | Save | Verify on a disposable restore |
|---|---|---|
| SBC | Running executable and hash, libraries, controller/relay configuration, measured profile, wrapper and user unit | Target ABI, executable and profile hashes, file owner, permissions and unit paths |
| Pi | Running image IDs, private environment, Compose inputs, mounted source files, installed package hashes, Nav2 patch digest, web checkout and reset-supervisor state | Correct prefixes and message types; compare startup selection to expected active revision |
| Durable robot state | Quiesced full `patrolbot-state` volume including `active-map.json`, tuning pointers, revisions and historical holds | Both map IDs/revisions and expected startup state read successfully; never create an empty substitute |
| Dashboard | Server and proxy images, configuration, private identity settings, TLS recovery details, UI and map artifacts, full dashboard volume | Compatible schema, recent event, recording and layout records readable, map content and frontend hashes match |

For a consistent cold snapshot, use [controlled shutdown](robot-deployment.md#controlled-shutdown)
and ensure no writers remain. Snapshot the complete volume with metadata,
including SQLite sidecar files if present. Do not copy a changing database
file alone. Compare the archive and restored contents before relying on
them. Restore sensitive state only into an isolated environment with external
integrations disabled. The repository does not provide one cross-host
atomic restore tool.

## Decide what must move together

<a id="update-map"></a>
<a id="updating-a-pi-5-package"></a>
<a id="patrolbot_bridge-patrolbot_navigation-patrolbot-launch"></a>
<a id="updating-the-map"></a>

- **Interface or wire:** coordinate SBC, robot image, web derivative, web
  source and protocol readers. Compare [compatibility evidence](../development/workspace-setup.md#follow-a-field-across-both-repositories).
- **Navigation:** rebuild the [native overlay](docker.md#nav2-overlay)
  for changed patches. Rebuild installed robot packages for launch, plugin
  or code changes. A bind mount under `src/` does not replace `install/`.
- **Maps:** use [paired map packaging](floor-maps.md) and a compatible
  selection snapshot. A changed revision can invalidate the saved state.
- **Parameter change:** identify the [startup owner](../reference/configuration.md).
  Verify effective values and running limits. Dashboard readback is not an
  apply path.

## Review a candidate

<a id="2-stage-the-exact-repository-revision-on-the-sbc"></a>
<a id="3-build-and-test-in-the-staging-directory-nothing-installed-yet"></a>
<a id="keep-the-docs-in-sync"></a>

1. Compare both clean source revisions, tests and actual build inputs with
   the [release record](../contributing/release-process.md). Reject unknown
   image provenance. Inspect the installation, not just the tag or label.
2. For the specific robot candidate tool, follow
   [docker/ROLLOUT.md](https://github.com/cmu-impactlab/patrolbot/blob/f0ab9ee72b3a341d11c8343b275c774dd23a0a4d/docker/ROLLOUT.md).
   `deploy_candidate.py` requires a matching manifest, payload, Pi mount
   and completed eight-hour soak. The checked-in issue 60 example describes
   a historical candidate. Its default validation is not an offline tutorial.
3. Check layout compatibility before relying on the tool. For example,
   `rollout_docker.py` probes `/opt/patrolbot_ws/source-tree-digest.sh`.
   `Dockerfile.ros-overlay` places it there; the base recipe uses `docker/`
   and `/usr/local/bin/` instead. Do not bypass a failed probe.
4. The tool's apply path locks, snapshots, checks images and stationary
   evidence, replaces declared files and image selection, then recreates
   and checks the three core roles. It does not coordinate the SBC,
   dashboard or full state backup. For those use the corresponding
   [host procedures](robot-deployment.md). Keep remote commands suspended
   until pairing and verification are complete.

## Roll back on failed verification { #rolling-back }

<a id="4-install-atomically-with-the-robot-stationary-and-motors-disabled"></a>
<a id="5-verify-stationary"></a>
<a id="post-update-verification"></a>
<a id="rolling-back-the-sbc-server"></a>

1. Keep the system stationary and held. Preserve failure logs and the
   post-failure state. If transport failed mid-apply, inspect `.deployment.lock`,
   the corresponding `.deployment-state-<snapshot>.json`, recorded process,
   actual file hashes and running images. Never delete a lock or start a
   competing restore merely because SSH timed out.
2. For the scoped tool, check whether its automatic restart/postflight
   rollback already restored the previous source and environment. Its
   generated snapshot `rollback.py` requires a new stationary preflight.
   Verify the specific snapshot before considering deliberate restoration.
3. For a coordinated restore, stop affected writers, reconcile any data
   since the snapshot and restore the matching persistent state and
   configuration before starting readers. Replace the SBC executable
   while stopped with the verified previous binary and profile. Restore
   the paired Pi and dashboard image IDs, mounts, web bridge, UI and
   catalogs. Recreating from a moving tag or rebuilding current source
   is not restoration.
4. Repeat [stationary verification](robot-deployment.md#deployment-verification).
   Reconcile any prior command or departure outcome and require fresh
   localization. Do not replay the interrupted request. If an image,
   database or map cannot be reconciled, retain the hold and escalate
   with the last known matching set.
