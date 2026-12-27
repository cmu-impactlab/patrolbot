---
title: Coordinated floor maps
description: Prepare floor assets, verify robot and dashboard catalogs and trace map selection and rollback.
---

# Coordinated floor maps

<a id="coordinated-floor-map-candidate-66"></a>

The [map transaction](../internals/state-machines.md#localize-on-a-map) uses
paired robot and dashboard interfaces. The source package describes a
candidate; verify hardware acceptance separately.
Do not deploy one half independently. No automatic floor detection, elevator
handling, or between-floor navigation is implemented.

## Create or revise a floor offline

The [catalog reader](https://github.com/cmu-impactlab/patrolbot/blob/f0ab9ee72b3a341d11c8343b275c774dd23a0a4d/ros2_ws/src/patrolbot_bridge/patrolbot_bridge/map_catalog.py)
accepts **exactly** `cmuq-floor1` and `cmuq-floor2`, with Floor 2 the
default and dock map. A third floor requires coordinated validator, UI,
mock and behavior changes. There is no generic upload or mapping launch
in the selected profile. To revise one of the supported floors:

1. Obtain an approved, scaled occupancy survey. In a scratch tree, export
   an 8-bit **binary P5 PGM** with maximum 255, one header separator after
   that maximum and exactly width × height raster bytes. Verify orientation
   and scale against two known landmarks, including occupied and free space.
   Do not treat an unscaled floor-plan image as a navigation map.
2. In `ros2_ws/src/patrolbot_navigation/maps/` keep the image beside its
   simple YAML descriptor. Use the existing name for that floor. A working
   example from `second_map.yaml` is shown below. Supply the surveyed metres
   per pixel, `[x, y, yaw]` in metres and radians, polarity and thresholds
   for **your** raster. Use an unquoted filename and JSON-compatible array.

```yaml
image: second_map.pgm
resolution: 0.075000
origin: [-1, -1, 0.000000]
negate: 0
occupied_thresh: 0.65
free_thresh: 0.196
```

From `patrolbot/`, compute metadata using the implementation itself:

```bash
PYTHONPATH=ros2_ws/src/patrolbot_bridge python3 -B - <<'PY'
from pathlib import Path
from patrolbot_bridge.map_catalog import describe_map
root = Path('ros2_ws/src/patrolbot_navigation/maps')
print(describe_map(root / 'second_map.yaml'))
PY
```

### Update both catalogs

1. Transfer the returned geometry, thresholds, dimensions, `revision` and
   `image_sha256` into the matching `catalog.json` entry. Keep schema 1,
   unique ID, label and YAML name. The revision covers normalized metadata
   and raster bytes, while `image_sha256` covers the entire file. Never
   derive the revision from the filename. For the pinned Floor 2 expect
   3192 × 2205, revision prefix `sha256:6c0b66e5`.
2. Mirror the catalog, YAML and PGM under dashboard `server/maps/catalog/`.
   Update `MAP_REVISIONS` in `mock-robot/mock_robot/map_context.py` and
   check spatial fixtures and any surveyed dock pose. Verify robot
   installation via `patrolbot_navigation/CMakeLists.txt`. Rebuild both
   packages/images and review the existing durable selection before rollout.

## Behavior and interface

- Browsing Floor 1 or Floor 2 sends no robot command. Set location sends a
  `LocalizeOnMap` action via the existing dashboard command.
- `map_context_v1`, catalog map ID, and content revision are required for spatial
  commands. Old clients and bridges are explicitly rejected.
- Map-server readback and AMCL consumption confirm activation separately from
  fresh localization. Only the confirmed active floor is red.
- The existing bridge motion guard holds the shared `/cmd_vel` path through
  lifecycle reset, map loading, one pose seed, localization, and costmap refresh.
  Navigation starts configured but inactive to avoid waiting for a seed while
  holding the lifecycle-manager service needed by that seed transaction.
- A bounded no-motion scan update can refresh localization after slow costmap
  activation. The transaction never republishes its pose seed.
- Cancellation, disconnected transport, stale/moving base telemetry, timeout,
  or partial failure retain the hold. No automatic rollback or old-goal resume.
  A **new explicit** authorized Set location request can replace a failed
  transaction after its service calls have definitively settled and current
  transport/origin, idle navigation and fresh stationary hardware are proven.
  It restarts the full pause/inspect/reset/map-readback sequence under a
  continuous hold; it does not require a previous AMCL pose, a ready map or
  disabled motors. Entering an estimate is not localization verification.
  Pending calls retain ownership, even after timeout/cancel. An exceptional
  mutation response/dispatch, or an unconfirmed negative lifecycle response,
  is an unknown outcome and still requires separate
  operator stack recovery; waiting longer does not clear it.
  Request IDs, including refused/busy attempts, are single-use for the bridge
  process lifetime. Retrying requires a fresh request ID and operator action.
  The request history is bounded and never evicts old IDs. If it fills, the
  bridge refuses new localization requests until explicit stack recovery.
- A missing map catalog or a settled localization failure still blocks
  autonomous navigation, but does not alone disable F710 manual drive. The
  controller still requires fresh deadman and hardware evidence; pending or
  unknown mutations, exclusive undock, and physical safety interlocks retain
  their existing authority. Ordinary deadman drive cannot enable motors;
  Start initiates a [separate departure](../operations/controller-undocking.md).
- Non-busy admission refusals use the existing action's terminal `REJECTED`
  result and concrete `message`, with `localized=false` and
  `map_activated=false`, without publishing a seed or invoking any mutation.
  ROS goal acceptance here acknowledges result delivery, not acceptance of a
  physical pose. The existing dashboard forwards this terminal message.
  A concurrent map action still receives ROS goal rejection (no result payload);
  its dashboard wording should say “map localization action busy; wait for its
  terminal result, then explicitly retry”, not generic “preconditions”.
- The durable `patrolbot-state` volume stores `active-map.json` atomically. An
  absent selection in an available volume defaults to Floor 2. Corrupt state,
  missing volume, unknown maps and changed revisions fail closed. Restart always
  requires fresh localization. Never delete state to bypass a failed readback.
- Dock coordinates and guarded initialization belong to Floor 2 only.

## Reproducible offline checks

`docker/Dockerfile.floor-validation` targets pinned Nav2 1.3.12 with the complete
local patch series, typed interfaces, bridge, dock manager/plugin and navigation.
Run it only as an isolated validation image, not on the production robot.
`docker/tests/integration_floor_maps.py` asserts network-none isolation and uses
synthetic scan rays against the canonical rasters with a loopback fake SBC.
Its poses and covariance are test fixtures, not commissioning measurements.

The floor fixture expects `PATROLBOT_ISOLATED_TEST=1`, only loopback in
`/sys/class/net`, an isolated state directory and a clean robot source
tree available at `/validation` for test helpers and diagnostics. Never
substitute the live state volume. This validation recipe builds Nav2
before the robot workspace, unlike the scoped production overlay. Patch
0017 adds `find_package(patrolbot_interfaces REQUIRED)` to the navigator.
The recipe does not first install that package. Treat clean build closure
as unverified; if configuration stops there, report the missing underlay
rather than removing the patch.

From `patrolbot-dashboard/`, check both catalogs and validator parity:

```bash
server/.venv/bin/python scripts/verify_floor_maps.py --robot-root ../patrolbot
```

From `patrolbot/`, package clean Git worktrees into a new external directory:

```sh
python3 docker/package_floor_release.py \
  --dashboard ../patrolbot-dashboard \
  --output ../floor-candidate
```

The two archives and manifest include source HEADs, dirty-worktree indicators,
per-file SHA-256 hashes, archive hashes, map revisions and source rollback
references. Inspect both `dirty` flags and verify archive hashes and file
inventories. `package_floor_release.py` checks map revisions, validator
bytes and mock identity. It includes selected prefixes and can include
untracked files. It omits inputs such as top-level `contracts/`; its recorded
backup paths are not verified snapshots. Keep full sources and independent
[backups](updates.md#capture-the-rollback-set).

## Deployment and rollback gates

Before a separately authorized deployment, capture the actually running robot
and dashboard image digests, compose configuration, and a backup of the durable
state volume. Record those concrete rollback references privately.
Build both images from the manifest sources with matching interfaces and verify
catalog parity during dashboard packaging. The robot candidate build must
include the updated docking plugin as well as the bridge/interface packages.

On a failed rollout, retain the hold. An authorized rollback restores the
coordinated robot/dashboard image pair and the matching catalog/state snapshot;
it does not assert physical localization survived. Require fresh localization
again. Never overwrite the persisted revision merely to pass startup.

Hardware acceptance, once the SBC is available and the operator authorizes it:
read back each map, check physical scan/map alignment, verify fresh localization,
prove the stationary hold with motors enabled, and test same-floor navigation.
Offline success cannot close this acceptance.
