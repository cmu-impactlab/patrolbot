---
title: Docker builds and image selection
description: Inspect Compose inputs, image dependencies, the ordered Nav2 patch series and the separate web bridge build.
---

# Docker builds and image selection

<a id="docker-deployment"></a>

Run build examples in a clean, disposable **builder** from the stated
repository root. They need package and base-image access unless all inputs
are staged. No deployment credentials or device access are needed.
Record base image IDs, platform, package versions and logs. A pinned
checkout alone does not freeze package repositories.

## Validate Compose without starting services

From `patrolbot/`, the [portable CI workflow](https://github.com/cmu-impactlab/patrolbot/blob/f0ab9ee72b3a341d11c8343b275c774dd23a0a4d/.github/workflows/robot-tuning-contract.yml)
uses placeholders for interpolation only:

```bash
PATROLBOT_IMAGE=patrolbot:ci-only PATROLBOT_REVISION=ci-only \
  PATROLBOT_RESET_GID=65532 docker compose -f docker/docker-compose.yml \
  --profile web-bridge config --quiet
```

<a id="health-and-readiness"></a>

This does not check image existence, bind mounts, credentials or running
services. The numeric group here is **not** an installation value.

## Build the Pi base

<a id="relationship-to-the-old-ros-1-docker-layout"></a>
<a id="build-and-run"></a>

From the robot root, in one Bash session, check `git status --short` first.
Use a fresh tag per build and stop on any nonzero exit.

```bash
rev=$(git rev-parse HEAD)
src=$(bash docker/source-tree-digest.sh)
base="patrolbot:base-${rev:0:12}"
docker build -f docker/Dockerfile -t "$base" \
  --build-arg PATROLBOT_REVISION="$rev" \
  --build-arg PATROLBOT_SOURCE_SHA256="$src" .
```

The [base recipe](../getting-started/building.md#ros-2-jazzy-workspace)
installs Jazzy dependencies and builds six packages in `/opt/patrolbot_ws`.
It copies contracts and hardware source as fixtures. The digest covers those
inputs and selected packages with exclusions, not the Dockerfiles, Nav2 patches
or dashboard. A supplied digest is recomputed during the build. Compose
`build navigation` selects **this base**, not the following overlay.
Do not use it to overwrite a reviewed patched tag.

## Nav2 overlay

The [scoped recipe](https://github.com/cmu-impactlab/patrolbot/blob/f0ab9ee72b3a341d11c8343b275c774dd23a0a4d/docker/Dockerfile.nav2-fixes)
requires installed Jazzy AMCL and costmap packages with upstream version
**1.3.12**. Verify both on the chosen base. The moving ROS package index
can produce a newer version. Treat a mismatch as a blocked build.

**Check the archive.** Use the recipe's `ADD` URL and literal SHA-256 for
the Navigation2 1.3.12 archive. For offline review, stage those bytes as
`../nav2.tar.gz`. From the robot root in Bash, verify the checksum before
extracting anything:

```bash
sha256sum ../nav2.tar.gz
```

Expect `bcdf575c86250d63007595c992b9c5785c3ec907e897b79abfb4fc7eacbd1129`.
Stop on a mismatch.

**Rehearse the patch series.** The [consumer inventory](../ros2/launch-system.md#patched-interfaces)
identifies the behavior to test. Extract and patch only a scratch copy:

```bash
scratch=$(mktemp -d)
tar xzf ../nav2.tar.gz -C "$scratch" --strip-components=1 \
  navigation2-1.3.12/{nav2_core,nav2_amcl,nav2_costmap_2d,nav2_behaviors,nav2_behavior_tree,nav2_bt_navigator,nav2_route,nav2_regulated_pure_pursuit_controller,nav2_lifecycle_manager}
for f in docker/nav2-patches/*.patch; do
  patch --batch -d "${scratch:?set scratch to extracted Nav2 sources}" -p1 < "$f" || exit 1
done
```

At the reviewed pins all 19 applied, but `0018` used offsets and fuzz
in the navigator header. Inspect the actual admission check and test
rejections before trusting the result. Do not rerun on a patched tree.

**Build from the original robot checkout.** The recipe independently
fetches and patches fresh sources. Compute the patch label as sorted
basename, NUL and file bytes for each patch, as in `docker/rollout_docker.py`.

```bash
patches=$(python3 - <<'PY'
from pathlib import Path
import hashlib
h = hashlib.sha256()
for p in sorted(Path('docker/nav2-patches').glob('*.patch')):
    h.update(p.name.encode() + b'\0' + p.read_bytes())
print(h.hexdigest())
PY
)
core="patrolbot:nav2-${rev:0:12}"
docker build -f docker/Dockerfile.nav2-fixes -t "$core" \
  --build-arg PATROLBOT_BASE_IMAGE="$base" \
  --build-arg PATROLBOT_NAV2_PATCH_SHA256="$patches" .
```

The recipe installs nine selected packages under `/opt/patrolbot_nav2`
with tests disabled. Its entrypoint sources the robot workspace **then**
the overlay. Confirm effective prefixes in an isolated candidate:

```bash
docker run --rm --network=none --ipc=private "$core" ros2 pkg prefix nav2_amcl
docker run --rm --network=none --ipc=private "$core" ros2 pkg prefix nav2_bt_navigator
```

Both must resolve inside `/opt/patrolbot_nav2/install`. The label is
caller-supplied; compare the actual patch bytes too. `Dockerfile.ros-overlay`
instead checks an inherited patch set and rebuilds robot packages on that
base. It **cannot install new native patches**. Keep the [test images](../development/testing.md)
separate from both paths.

## Web bridge and dashboard images

From `patrolbot/`, derive the Pi web image from the **same final core**
used by the three robot roles:

```bash
docker build -f docker/Dockerfile.web-bridge \
  --build-arg PATROLBOT_BASE_IMAGE="$core" \
  -t "patrolbot-web-bridge:${rev:0:12}" .
```

This adds WebSocket and resource dependencies. The node comes from the
**dashboard checkout mount**. Compare both installed `BaseState` definitions
and the mounted revision. An old type can silently lose telemetry.

From `patrolbot-dashboard/`, a separate server builder can run:

```bash
docker compose -f infrastructure/docker-compose.local.yml --profile mock config --quiet
docker build -f infrastructure/Dockerfile.server -t patrolbot-dashboard:review .
```

<a id="services"></a>
<a id="rollback"></a>
<a id="operational-safeguards"></a>

The [server image](https://github.com/cmu-impactlab/patrolbot-dashboard/blob/ed352b20bdab79df5bdc095cc06a5177bf59b201/infrastructure/Dockerfile.server)
uses Node 22 with `npm install` and Vite, then Python 3.12 with
`server/constraints.txt`, packaged UI, shared data, contracts and maps.
It instantiates the catalog during build. Run the separate frontend
type/tests and [pairing checks](../development/testing.md#dashboard-and-paired-contracts).
Local Compose uses host networking; the [loopback tutorial](../getting-started/quickstart.md)
is the isolated development path. Never combine mock and real device sessions.
See [deployment](robot-deployment.md) for the production profile.
