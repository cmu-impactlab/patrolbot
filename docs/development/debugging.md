---
title: Debugging by failed boundary
description: Isolate failures from container startup and sensor delivery through localization, motion and dashboard authentication.
---

# Debugging by failed boundary

<a id="debugging"></a>
<a id="symptom-cause-fix"></a>

Find the last correct observation and the first missing, stale or rejected
one. Capture the time window, revision pair, configuration, session, odometry
epoch, map revision and any command and goal IDs **before** restarting.
Use [symptoms](../troubleshooting/symptoms.md) for a shorter entry point.

## Docker and build failures

| Failure | Check next | Recovery criterion |
|---|---|---|
| Offline install fails | Python ABI, wheel directory, Node/npm versions, lockfile and cache completeness | Rebuild the [kit](../getting-started/installation.md) for the destination, repeat with registry access disabled |
| Missing colcon package or wrong `BaseState` | Look for the exact `patrolbot-launch` name, stale sourced workspaces, selected packages and generated interfaces | [Fresh six-package build](../getting-started/building.md), expected prefix and matched types |
| Docker `COPY` or source digest mismatch | Use repository root as context. Compare excluded files, generated binaries, maps, contracts and source digest | Clean input and digest agree inside and outside the image |
| Overlay version check, patch or compile fails | Compare both native package versions, upstream checksum, installed build tools, patch order and first failed hunk | Rebuild from the reviewed base; never remove the version guard or skip a patch |
| Compose interpolation fails | Check [required variables](../deployment/docker.md), profile, absolute source roots, reset group and directory | `config --quiet` succeeds, then verify actual mounts and image selection separately |
| Process exits repeatedly | Inspect the earliest exit and prior logs, memory pressure, launch exception, required startup state and map revision | Resolve the first cause; a fresh container cannot repair an incompatible persistent revision |

## Pi status and logs { #pi-5-status-and-logs }

<a id="whole-nav2-stack-restarted-itself"></a>
<a id="useful-raw-commands"></a>

The following are **observation examples for an authorized installation**
or an equivalent test graph. Never use a second client on the SBC socket.
From the Pi robot tree, collect a bounded log window:

```bash
./docker/status.sh
docker logs --tail 100 patrolbot-bridge
docker logs --tail 100 patrolbot-bringup
docker logs --tail 100 patrolbot-navigation
```

`status.sh` infers SBC availability from odometry. Compare bridge reconnect
messages with the SBC user journal and relay listener evidence. Exit 75
means the [wrapper's listener check](../deployment/robot-deployment.md#sbc-services)
failed. A listener without controller packets can still leave the bridge
without useful data. Check address, route and the single session on
[each network segment](../deployment/network-setup.md).

## Missing or stale topics

<a id="odom-and-scan-stopped"></a>

In a shell with the same ROS environment as the observed role, source the
installed workspaces in entrypoint order. Stop continuous observations
with Ctrl+C after a short sample.

```bash
ros2 topic info /odom --verbose
ros2 topic info /scan --verbose
ros2 topic info /patrolbot/base_state --verbose
ros2 topic hz /odom
ros2 run tf2_ros tf2_echo odom base_link
ros2 run tf2_ros tf2_echo map odom
```

1. **No endpoints:** check local discovery, domain, role process and launch.
   **Endpoints but no delivery:** compare [types and QoS](../ros2/topics.md),
   especially sensor data versus reliable readers. A CLI rate is what that
   subscriber received.
2. **All streams stale:** check session changes, controller receipt and bridge
   queues. **Only odometry stale:** compare SIP stamp, source age, plausible
   displacement and epoch. Duplicate stamps cannot refresh motion; a scan
   can still publish on the same frame.
3. **Scan missing:** inspect laser state, acquisition age and local queue
   delay. A current `BaseState` is not a current scan. **Mirrored scan:**
   compare the installed flip setting with the static roll of π. Verify known
   features before altering the transform.
4. **TF gap:** compare frame names and timestamps at the measurement time,
   not just the latest transform. The bridge can broadcast fresh-enough local
   TF faster than odometry arrives. Check [rejection and recovery](../devices/sensors.md#wheel-motion-gyro-and-odometry).

## Missing map frame or invalid localization { #frame-map-does-not-exist--blank-map-in-rviz }

<a id="scan-appears-mirrored-walls-on-the-wrong-side"></a>
<a id="client-side-rviz-noise-harmless"></a>

```mermaid
flowchart TD
    A{"Current odom to base_link?"} -->|No| B["Check session, epoch and rejected samples"]
    A -->|Yes| C{"Correct map consumed?"}
    C -->|No| D["Check catalog, map readback and AMCL lifecycle"]
    C -->|Yes| E{"Seed stamp acknowledged?"}
    E -->|No| F["Check TF at seed time and patched AMCL"]
    E -->|Yes| G["Check newer scan, pose, covariance and lifecycle resume"]
```

Match `/amcl/accepted_initial_pose` to the original stamp; `/initialpose`
alone is insufficient. Inspect map identity, origin association and pending
calls. When a mutation has an unknown result, retain the hold and reconcile
it before retrying. See [map recovery](../internals/state-machines.md#localize-on-a-map).

## Localized but navigation does not move { #robot-wont-move-under-navigation-but-localization-is-fine }

<a id="nav2-goal-aborts-no-valid-trajectories-costmap-timed-out"></a>

Check admission and lifecycle first. For an accepted goal, match its UUID,
planner result and path query. `/plan` alone cannot identify the goal.
Compare the controller or behavior input, `/cmd_vel_nav`, `/cmd_vel_smoothed`,
`/input/navi`, `/cmd_vel_out` and `/cmd_vel`. A change to zero locates
filtering, manual takeover, inactive smoothing or a watchdog. Check scan
and costmap ages, progress evidence and [recovery order](../internals/state-machines.md#navigate-and-stop).

For nonzero output without motion, check bridge holds, current SBC owner,
E-stop, motor and dock evidence and directional bumper bits against the
[matrix](../safety/safety-chain.md#command-by-state). No velocity receipt is
returned. Do not use enable or a test velocity to diagnose refusal.

## Departure or charging fault

Compare dock observer state, validity, rear channel ages and minimum range
with the child's phase and terminal code. Map the [child result](../ros2/actions.md)
to the manager's result. Separate a stopped reverse from a failed Spin
handoff; controller Start instead uses the SBC turn. In exclusive departure
ordinary zero `DRIVE` is ignored. On lost outcome, keep further requests
blocked, verify actual rest and contact locally, and use the
[fault-specific recovery](../internals/state-machines.md#faults-reset-and-interrupted-work).

## Dashboard and authentication

| Observation | Narrow the failure |
|---|---|
| No page or health | Check server startup validation and SQLite permissions, then nginx upstream health, certificate and routing. In development verify the Vite backend using `/api/health` on both ports. |
| Page loads but sign-in loops | Compare issuer, HTTPS callback, allowed user/domain, exact browser origin and session cookie. Separate an expired `/ws/ui` session from a missing WebSocket upgrade. |
| Browser online, robot offline | Check `/ws/robot`, matching device credential, outbound TLS and a competing session. Never log the credential or attach the mock to production. |
| Robot online, one panel stale | Compare ROS subscription, type identity, web normalizer, snapshot and subsequent frames. Check map revision and per-channel ages independently. |
| Command absent or timed out | Compare user role, capability, command switch, ownership, ACK, result and robot generation. The inbound queue can evict even a stop. Reconcile physical outcome before any retry. |

See [session and command evidence](../deployment/remote-operation.md).
Redact tokens, cookies, environment and user-identifying data from reports.
