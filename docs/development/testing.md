---
title: Testing
description: Select portable robot tests, paired dashboard checks, native ROS fixtures and separate physical acceptance.
---

# Testing

Use a clean [workspace](workspace-setup.md) and record the suite, inputs,
exit status, failures and skips separately. Start with the portable gate;
native tests, patched-stack simulation and physical acceptance answer
different questions.

## Portable regression runner

<a id="unit-lint-tests"></a>

From `patrolbot/`, no robot, ROS installation or daemon required:

```bash
.venv/bin/python contracts/validate_robot_tuning.py
.venv/bin/python -B docker/run-portable-review-tests.py
```

The [runner](https://github.com/cmu-impactlab/patrolbot/blob/f0ab9ee72b3a341d11c8343b275c774dd23a0a4d/docker/run-portable-review-tests.py)
separates Python groups to avoid colliding stubs, excludes native and
live tests before collection, checks the warning-policy patch and runs
six independent ARIA-free binaries. Inspect each group, including failures
before the final binary. A bare repository-wide pytest run changes the scope.
Keep tests that read Docker recipes in the portable checkout unless the
native fixture explicitly includes those files. Check `contracts/test_native_build_sources.py`
when the image copy list changes.

## SBC server tests

For a C++-only iteration from `patrolbot/`:

```bash
make -C hardware/patrolbot_hw_server -B test
```

This exercises sonar telemetry, protocol, undock, scan timing, laser
power and encoder capture. Unlike the portable runner, Make can stop at
the first failure. The separate [ARIA test](../getting-started/building.md#sbc-server)
requires the SDK. A simulated encoder is not evidence of traction.

## Dashboard and paired contracts

In `patrolbot-dashboard/` with the [offline kit](../getting-started/installation.md)
and sibling robot test venv:

```bash
make test-server test-mock test-bridge
PATROLBOT_CORE_REPO=../patrolbot make test-tuning-contract-parity \
  TUNING_PY=../patrolbot/.venv/bin/python
cmp contracts/web-teleop.json ../patrolbot/contracts/web-teleop.json
server/.venv/bin/python scripts/verify_floor_maps.py --robot-root ../patrolbot
server/.venv/bin/python scripts/smoke.py
```

The parity tool checks five tuning JSON files, validator, tests and
requirements. Web teleop and [maps](../deployment/floor-maps.md) have
independent checks. Review optional NumPy, ROS and reset-isolation skips
before claiming bridge coverage. The smoke script uses a test WebSocket
client. Exercise [a real browser](../getting-started/quickstart.md) separately.

From `patrolbot-dashboard/frontend/`:

```bash
npm test -- --run
npm run build
npm run check-bundle
```

## Validate a Nav2 patch

For example, patch 0001 changes stale-warning cadence. From `patrolbot/`:

```bash
python3 docker/nav2-patches/test_patch_artifact.py
out=$(mktemp -d)
g++ -std=c++11 -Wall -Wextra -Werror -pedantic \
  docker/nav2-patches/test_stale_warning_policy.cpp \
  -Idocker/nav2-patches/nav2_costmap_2d/src -o "$out/policy"
"$out/policy"
```

Check the first warning, repeated stale observations and recovery.
The helper test and hunk check do not establish the running costmap's
freshness. Apply the **whole** [ordered series](../deployment/docker.md#nav2-overlay)
to a fresh upstream tree. Review the resulting diff, including offsets and
fuzz; rebuild the relevant overlay. Use `docker/tests/integration_scan_outage_soak.py`
for the outage path, or `integration_amcl_seed_ack.py` and
`integration_amcl_seed_scan_barrier.py` in the same directory for seed
changes. Review each fixture's isolation and image requirements first.
Retire a patch only after its replacement passes the same consumer and
failure cases. An accelerated test is not a wall-clock soak.

## Native ROS functional gate

From `patrolbot/` on a disposable builder, package access needed for build:

```bash
docker build -f docker/Dockerfile.ros-tests -t patrolbot-ros-tests:review .
docker run --rm --network=none --ipc=private --cap-drop=ALL \
  --security-opt=no-new-privileges --user 65534:65534 --read-only \
  --tmpfs /tmp:rw,nosuid,nodev,size=512m --env HOME=/tmp \
  patrolbot-ros-tests:review
```

For retained evidence follow the [native workflow](https://github.com/cmu-impactlab/patrolbot/blob/f0ab9ee72b3a341d11c8343b275c774dd23a0a4d/.github/workflows/native-test-image.yml):
mount only an empty results directory writable by 65534 at `/evidence` and
set `PATROLBOT_TEST_EVIDENCE=/evidence`. Otherwise evidence under `/tmp`
disappears on exit. `run-ros-tests.sh` selects domain 101, local discovery
and integration flags. `native_ci_gate.py` checks inventory, required tests,
setup through teardown, skips and surviving processes. The full gate permits
no skips; the three excluded lint files are separate checks. See
[fixture cleanup](native-fixture-cleanup.md).

<a id="what-is-not-covered"></a>
<a id="suggested-additions-future"></a>

This gate tests fake peers and installed ROS components. Use the separate
[floor validation image](../deployment/floor-maps.md#reproducible-offline-checks)
for map transactions. Neither image is a release candidate.

## Supervised resilience acceptance

<a id="resilience-tests-the-important-ones"></a>

**Physical review only.** Separate from every command above. Require
an authorized local safety lead, independent means of stopping, a controlled
area and a recorded recovery plan. Start with the actual installation
and [stationary evidence](../deployment/robot-deployment.md#deployment-verification).

| Review | Evidence needed before acceptance |
|---|---|
| Electrical and contact | Physical emergency stop, power state, mapping of each panel, charge sensing and release under supervision |
| Sensing and motion | Measured footprints and blind zones, encoder fidelity, rear coverage, stopping distances and loss-of-command behavior |
| Navigation | Fresh pose and scan alignment on each map, holds through interruption, cancellation and restart; no unintended resume |
| Dock | Release, re-latch, travel, turn, final motor state and fault recovery for each departure owner |
| Dashboard | Real identity, permission refusals, session replacement, delivery loss, command outcome reconciliation and durable restore |

Stop on contradictory or unknown state. A validation-mode departure can
[exceed its initial request](../internals/state-machines.md#interpreting-the-reverse-trace).
Neither a reset nor a timeout proves rest.
