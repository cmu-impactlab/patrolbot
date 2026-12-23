---
title: "First run: simulated telemetry"
description: Run the mock robot and dashboard locally, inspect a pose stream and observe a disconnect without robot access.
---

# First run: simulated telemetry

**Goal:** see a changing pose in a local dashboard, then distinguish loss
of the simulated robot from loss of the server. All endpoints are loopback.
The mock generates data directly; there is no SBC, ROS graph or motion output.

Use the [offline install](installation.md#install-without-a-registry) in an
isolated workspace with external networking disconnected and loopback available.
Start with no inherited deployment variables, `.env` files or proxy for localhost.
Reserve ports 8123, 8000 and 5173. If one belongs to another session, stop here
and choose an isolated environment.

## 1. Verify the data path

In `patrolbot-dashboard/`:

```bash
server/.venv/bin/python scripts/smoke.py
```

The [smoke script](https://github.com/cmu-impactlab/patrolbot-dashboard/blob/ed352b20bdab79df5bdc095cc06a5177bf59b201/scripts/smoke.py)
starts a local server with a temporary database and a `calm` mock on the
`/ws/robot` route. A test client opens `/ws/ui`. Look for:

- `server up`, then `pose stream OK`: a `server.snapshot` followed by at
  least 15 `telemetry.pose` frames at over 5 Hz.
- `/api/health OK`, `/api/map OK` and `/api/layouts OK`: connected robot,
  decoded run lengths totaling width × height, and three named presets.
- `SMOKE OK` and exit code zero. The script signals its children on exit.

This checks neither a browser nor battery values. WebSocket disconnect
exceptions were observed during teardown even on a passing run. Keep stderr
and check for surviving processes. A disconnect **before** the assertions
complete is a failed run. For a port conflict set `SMOKE_PORT` to an unused
local port; never point the mock at another server.

## 2. Open a live development session

Use three terminals. The mock and server use matching development defaults;
no deployment credential is needed. The server binds only to loopback,
unlike `make server`.

**A · `patrolbot-dashboard/server/`** — keep the database disposable:

```bash
lab=$(mktemp -d)
PATROLBOT_DATABASE_PATH="$lab/lab.db" \
  .venv/bin/uvicorn app.main:app \
  --host 127.0.0.1 --port 8000
```

Open `http://127.0.0.1:8000/api/health`. The HTTP service can be healthy
with `robot_connected` false.

**B · `patrolbot-dashboard/`** — start the simulated device:

```bash
server/.venv/bin/python -m mock_robot \
  --server ws://127.0.0.1:8000/ws/robot \
  --scenario calm
```

Look for `connected to` and refresh health. `robot_connected` should now
be true. The mock can log a deprecated query-token warning.

**C · `patrolbot-dashboard/frontend/`** — run the UI:

```bash
PATROLBOT_DEV_BACKEND=http://127.0.0.1:8000 \
  npm run dev -- --host 127.0.0.1 \
    --port 5173 --strictPort
```

Open `http://127.0.0.1:5173/` in a fresh browser profile. Look for
`patrolbot-01`, **Live** and changing Robot Status data. In browser network
tools inspect `/ws/ui` for the snapshot, pose and base state. The
[development proxy](https://github.com/cmu-impactlab/patrolbot-dashboard/blob/ed352b20bdab79df5bdc095cc06a5177bf59b201/frontend/vite.config.ts)
also routes `/api` and `/auth`. A status such as **Motors Enabled** is
synthetic; simulated speeds and charging behavior are not hardware limits.

## 3. Break one link and clean up

Stop **B** with Ctrl+C. Check that pose updates cease and health returns
`robot_connected: false` while A still answers. A retained display is not
fresh evidence. Restart B and confirm new frames, then stop B, C and A.
Close the browser. Discard only your temporary lab data after the server
exits; the smoke script also leaves a `patrolbot-smoke-*` temporary directory.

If a step fails, [isolate the failing boundary](../development/debugging.md).
Next, [trace one field](../development/workspace-setup.md#follow-a-field-across-both-repositories)
or [compare the simulation with the real bridge](../deployment/remote-operation.md#verification-boundary).

## Superseded robot quickstart

<a id="quickstart"></a>
<a id="1-power-on"></a>
<a id="2-confirm-deployed-health"></a>
<a id="3-operator-access"></a>
<a id="4-localization"></a>
<a id="5-before-commanding-motion"></a>
<a id="if-something-is-wrong"></a>

The original robot quickstart has been superseded. For current operating
procedures, see [Running the Robot](../operations/running-the-robot.md).
