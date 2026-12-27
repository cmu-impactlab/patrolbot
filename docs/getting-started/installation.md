---
title: Installation and offline kit
description: Check out matching robot and dashboard revisions and prepare Python and browser dependencies for offline development.
---

# Installation

<a id="what-runs-where"></a>
<a id="access-to-the-machines"></a>

Start on a Linux workstation with a clean shell and a new working directory.
The [first run](quickstart.md) needs neither the robot nor ROS, containers,
an identity provider or lab credentials. Fetch dependencies once on a connected
machine, then repeat the install and run offline.

## Select a toolchain

<a id="pi-prerequisites"></a>
<a id="sbc-prerequisites"></a>
<a id="documentation-toolchain-this-site"></a>

| Task | Prerequisites | Evidence |
|---|---|---|
| Simulated telemetry | Git, Bash, Python 3.12 with venv and pip; dashboard projects require ≥3.11 | [Dashboard CI](https://github.com/cmu-impactlab/patrolbot-dashboard/blob/ed352b20bdab79df5bdc095cc06a5177bf59b201/.github/workflows/ci.yml) tests Python 3.11–3.14 |
| Browser development | Node 22, npm, Chromium or another modern browser | `frontend/package-lock.json`, `frontend/package.json` |
| Robot portable review | Python 3.12, Make, g++ with C++11, GNU utilities; patch for overlay review | [Robot CI](https://github.com/cmu-impactlab/patrolbot/blob/f0ab9ee72b3a341d11c8343b275c774dd23a0a4d/.github/workflows/robot-tuning-contract.yml) |
| Native builds | Jazzy and colcon, or a separate Docker builder with Compose and BuildKit; matching ARIA SDK for the SBC binary | [Build profiles](building.md) |

## Get the reviewed pair

From an empty parent directory, create siblings. These detached checkouts
let you compare against the [documented revisions](../architecture/overview.md#source-revisions)
without switching an existing development tree.

```bash
git clone https://github.com/cmu-impactlab/patrolbot.git patrolbot
git -C patrolbot switch --detach f0ab9ee72b3a341d11c8343b275c774dd23a0a4d
git clone https://github.com/cmu-impactlab/patrolbot-dashboard.git patrolbot-dashboard
git -C patrolbot-dashboard switch --detach ed352b20bdab79df5bdc095cc06a5177bf59b201
```

Confirm each `git rev-parse HEAD` and inspect `git status --short` before
installing. Record deviations. Use full sources including maps, shared schemas,
contracts and lockfiles. If taking snapshots offline, retain Git metadata
for release tooling. No production `.env`, databases or ROS startup scripts
belong in this workspace.

## Prepare the offline kit

In `patrolbot-dashboard/`, with package downloads available:

```bash
python3.12 -m venv server/.venv
server/.venv/bin/python -m pip wheel --wheel-dir ../wheels \
  './server[dev]' './mock-robot[dev]' -r ../patrolbot/contracts/requirements-test.txt
```

For the browser, run in `patrolbot-dashboard/frontend/`:

```bash
npm ci --cache ../../npm-cache --no-audit --no-fund
```

Keep the two clean source trees, `wheels/` and `npm-cache/` together. Match
OS, architecture, Python ABI and Node/npm versions on the offline host.
Record versions and hashes of the actual kit: development requirements allow
multiple resolutions. Use a fresh wheel directory per revision; rebuilt local
projects can share the same package version. Recreate virtual environments
on the destination rather than copying them.

## Install without a registry

In `patrolbot-dashboard/`, create the venv if absent:

```bash
python3.12 -m venv server/.venv
server/.venv/bin/python -m pip install --no-index --find-links ../wheels \
  'patrolbot-dashboard-server[dev]' 'patrolbot-mock-robot[dev]'
```

In `patrolbot-dashboard/frontend/`, for browser work:

```bash
npm ci --offline --cache ../../npm-cache --no-audit --no-fund
```

<a id="next"></a>

Missing artifact? Refill the kit on the matching connected builder and retry
in a fresh environment. Use `npm ci` only in a disposable dependency tree.
Continue to [simulated telemetry](quickstart.md), then [workspace setup](../development/workspace-setup.md).
