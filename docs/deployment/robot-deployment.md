---
title: "Deployment: SBC, Pi and dashboard"
description: Identify service prerequisites, image and mount selection, readiness evidence and controlled shutdown.
---

# Deployment: SBC, Pi and dashboard

<a id="robot-deployment"></a>

This is the repository-defined layout and a review procedure for an authorized
installation. It does not attest to any installed image or host. For development
use the [simulated first run](../getting-started/quickstart.md).

## Deployment model

```mermaid
flowchart TD
    Inputs["Pinned sources, maps, configuration and rollback copies"] --> H["SBC binary and profile"]
    Inputs --> P["Core image plus Nav2 overlay"]
    Inputs --> D["Server image, SQLite and proxy"]
    P --> Roles["Pi bringup, bridge and navigation"]
    P --> W["Derived web image and dashboard mount"]
    H --> Check["Verify stationary evidence"]
    Roles --> Check
    D --> Check
    W --> Check
    Check -->|"Mismatch"| Hold["Keep hold and reconcile or roll back"]
    Check -->|"Matched"| Review["Separate physical acceptance"]
```

<a id="operational-caveats"></a>

Before changing a running system, capture [recovery artifacts](updates.md),
confirm local supervision, stationary base, motors disabled, released input
and no outstanding operation. Suspend remote command sources. Keep a fault
or uncertain outcome under review; restarting is not a way to clear it.

## SBC services

1. Verify the controller, serial relay, user manager at boot and
   [dedicated address](network-setup.md). These are host prerequisites.
2. Stage the [tested target binary](../getting-started/building.md#sbc-server),
   matching ARIA libraries, measured `undock_profile.conf` and executable
   `systemd/start-server.sh` from `hardware/patrolbot_hw_server/`. The user
   unit in that `systemd/` directory expects the wrapper at the **root** of
   its working directory. Compare `WorkingDirectory` and `ExecStart` in
   the supplied unit with the actual installation and verify file permissions.
3. Register `patrolbot-server.service` with the service account's user
   manager, reload changed units and verify enablement under `default.target`
   and startup without an interactive login. Start only after confirming
   exclusive controller ownership. Never start a probe concurrently.
4. In that user context inspect `systemctl --user status patrolbot-server.service`
   and `journalctl --user -u patrolbot-server.service`. The wrapper waits
   up to 20 s for the relay listener. Exit 75 suppresses automatic retry:
   restore the relay prerequisite before a supervised start. Other exits
   use `Restart=always` with a 3 s delay. Verify real packets, profile and
   one hardware session, not just the unit state.

## Raspberry Pi

<a id="managing-the-pi-5-runtime"></a>

Stage the [reviewed images](docker.md), matching source checkouts and
private `docker/.env`. Check `PATROLBOT_ROOT`, `PATROLBOT_IMAGE` (final
patched image), `PATROLBOT_REVISION`, `PATROLBOT_SOURCE_SHA256` and real
`PATROLBOT_RESET_GID`. Verify `/dev/input` permissions, writable role log
directories, the identity of the `patrolbot-state` volume and its active
map and tuning state. The bridge writes; bringup and navigation read.
Verify mounted source **and** installed files.

From the robot checkout on the prepared host, validate first, then start
only the selected core roles using the prebuilt image:

```bash
docker compose --env-file docker/.env -f docker/docker-compose.yml config --quiet
docker compose --env-file docker/.env -f docker/docker-compose.yml \
  up -d --no-build bringup bridge navigation
./docker/status.sh
```

<a id="boot-timing-and-readiness"></a>

There is no prescribed Compose start order among these three. Check the
[staged navigation startup](../architecture/execution-flow.md) rather than
waiting a fixed number of seconds. The 30 s process checks with a 90 s
start period in Compose inspect expected command lines, not ROS readiness.

## Dashboard host and Pi web bridge

From the dashboard tree, use the [production Compose definition](https://github.com/cmu-impactlab/patrolbot-dashboard/blob/ed352b20bdab79df5bdc095cc06a5177bf59b201/infrastructure/docker-compose.production.yml)
and `infrastructure/nginx/README.md`. Prepare DNS, certificate files,
renewal webroot and private `infrastructure/.env`. Match the TLS name
in the proxy and identity provider. Configure robot and session secrets,
OIDC issuer, client ID, client secret, HTTPS callback, allowed origins,
login domain or allowlist and explicit operator/admin assignments.
Confirm volume `patrolbot-dashboard-data` backs `/data/patrolbot.db`.

```bash
docker compose --env-file infrastructure/.env \
  -f infrastructure/docker-compose.production.yml config --quiet
docker compose --env-file infrastructure/.env \
  -f infrastructure/docker-compose.production.yml up -d --build
docker compose --env-file infrastructure/.env \
  -f infrastructure/docker-compose.production.yml ps
```

This source procedure **builds on the host**. Record and compare the
resulting image ID and served assets; it need not reproduce a prior
workstation build. The server checks production settings, initializes
storage and serves health before nginx starts. Check browser identity and
observer permissions independently of the robot connection.

On the Pi set `WEB_BRIDGE_ROOT`, `WEB_BRIDGE_IMAGE`, `WEB_BRIDGE_SERVER_URL`
and `WEB_BRIDGE_TOKEN`. Confirm `/run/patrolbot-system-reset` already exists
with the expected group; Compose refuses to create this bind source.
The separate host supervisor, socket ownership and durable state are
specified in `docker/system-reset/README.md`. A directory alone does not
provide reset. Keep both command and reset flags off for telemetry-only
operation: [enabling commands can also construct the reset adapter](remote-operation.md#reset-and-readback).
Start the optional role from the robot root:

```bash
docker compose --env-file docker/.env -f docker/docker-compose.yml \
  --profile web-bridge up -d --no-build web-bridge
```

## Deployment verification

<a id="first-time-deployment-checklist"></a>

| Evidence | Pass condition |
|---|---|
| Artifact identity | Running image IDs, files, labels, patch order, mounts, profile, interfaces and both catalogs match the reviewed set |
| Processes | Expected SBC user service and Pi roles remain up. Inspect `docker logs` for each and the host `logs/` mounts. The web bridge has no common health probe. |
| Acquisition | Current hardware session, valid flags, advancing accepted odometry, scan and rear evidence; stable local TF. Verify actual rest and motor state separately. |
| Navigation | Expected graph, active map revision and lifecycle state match the current startup phase. No trusted pose is assumed on restart. |
| Dashboard | HTTPS health, device connection, role-appropriate login, fresh frames, working map and storage without increasing write failures |

On mismatch [diagnose the first failing boundary](../development/debugging.md).
Keep physical commissioning in the [supervised queue](../development/testing.md#supervised-resilience-acceptance).

## Controlled shutdown

Confirm local physical rest and disabled motors first. Reconcile active goals,
departure, writes and recordings. In the Pi tree stop the optional role
if running, then the core services:

```bash
docker compose --env-file docker/.env -f docker/docker-compose.yml \
  --profile web-bridge stop web-bridge
docker compose --env-file docker/.env -f docker/docker-compose.yml \
  stop navigation bringup bridge
```

Check logs and stopped state after the configured 20 s grace period.
When retiring the SBC service, use `systemctl --user stop patrolbot-server.service`
under its user before host-specific relay shutdown. Confirm controller
state independently. On the dashboard host stop nginx then the server
with the same production Compose file and environment (`stop nginx`,
then `stop server`). Retain volumes. A stopped service, lost client or
silent dashboard is not proof of a physical stop.
