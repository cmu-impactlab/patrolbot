---
title: Startup Sequence
description: The detailed boot-to-ready timeline for PatrolBot — SBC services, the three Pi 5 containers, and Nav2's staged composable-node activation.
---

# Startup Sequence

This is the fine-grained companion to [Execution Flow](../architecture/execution-flow.md): the
actual order of events and timings from power-on to a navigable robot.

## Timeline

```mermaid
sequenceDiagram
    autonumber
    participant SBC as SBC
    participant Br as Pi: bridge
    participant Bs as Pi: bringup (mobile base)
    participant Nav as Pi: nav2_container

    Note over SBC: power on
    SBC->>SBC: patrolbot-wired-ip.service keeps enp2s5 at 10.0.0.1/24
    SBC->>SBC: socat-boot.service opens /dev/ttyS0 → TCP:7000
    SBC->>SBC: patrolbot-server.service: ARIA connect base+laser, disable motors, enable sonar, listen :7272

    Note over Bs: Pi power on
    Bs->>Bs: patrolbot-bringup container: twist_mux + teleop_velocity_smoother
    Bs->>Bs: lifecycle_mgr.py: configure → activate smoother
    Br->>SBC: patrolbot-bridge container connects :7272
    SBC-->>Br: ODOM|LASER @20 Hz → /odom /scan + TF (50 Hz)

    Nav->>Nav: patrolbot-navigation container starts nav2_container
    Nav->>Nav: localization loads (map_server + amcl) — map + map→odom in a few seconds
    Note over Nav: TimerAction waits 20 s
    Nav->>Nav: navigation loads (costmaps, planner, controller, ...)
	    Note over Nav: costmaps inflate large map — goals become available after staged activation
```

## Stage-by-stage

### Stage 0 — SBC (before/independent of the Pi)

1. `patrolbot-wired-ip.service` (system) keeps `10.0.0.1/24` applied to `enp2s5`.
2. `socat-boot.service` (system) opens `/dev/ttyS0` and exposes it as `TCP:7000`.
3. `patrolbot-server.service` (user) passively waits at most 20 s for an IPv4
   listener on `127.0.0.1:7000` (or a wildcard bind), then runs `patrolbot_server -rh 127.0.0.1 -rrtp 7000`: ARIA
   connects to the base (via socat) and the SICK laser, disables motors, enables sonar, and listens
   on `:7272`. Missing relay or failed inspection exits 75 without automatic
   retry; investigate before an explicit stationary restart. System and user
   managers have no cross-manager ordering dependency. Listener inspection
   does not verify relay identity or hardware health.

If the SBC endpoint is temporarily unavailable when the Pi starts, nothing breaks — the bridge
just retries every 3 s.

### Stage 1 — Pi mobile base (`patrolbot-bringup` container)

1. `mobile_base.xml` starts a `component_container` and `twist_mux` (`cmd_vel_mux`).
2. `smoother.xml` starts `teleop_velocity_smoother` (with the cmd_vel remaps) and `lifecycle_mgr.py`.
3. `lifecycle_mgr.py` calls `configure` then `activate` on the smoother. **Until this completes,
   `/cmd_vel` is not published** and navigation output can't reach the bridge.

### Stage 2 — Pi bridge (`patrolbot-bridge` container)

1. Connects to the SBC at `:7272`.
2. Begins publishing `/odom`, `/scan` (~20 Hz), `/sonar`/`/battery`/`/diagnostics` (~5 Hz), and TF
   `odom→base_link` (50 Hz).

### Stage 3 — Pi Nav2 (`patrolbot-navigation` container)

1. Sets env (`ROS_DOMAIN_ID=0`, `MAGICK_THREAD_LIMIT=1`, `OMP_NUM_THREADS=1`).
2. Starts `nav2_container` and registers the `OnProcessExit → Shutdown` handler.
3. **Localization loads immediately** — `map_server` + `amcl`. AMCL does not assume map origin;
   `map→odom` remains invalid until an operator supplies a pose or the commissioned dock-pose
   initializer converges.
4. **A 20 s `TimerAction` delays navigation** so costmap inflation doesn't starve localization
   during the container's sequential composable-node loading.
5. Navigation loads — costmaps, planner, controller, behaviors, collision monitor. After the
   boot-time network-wait fix, *Nav2 Goal* is expected around ~70 s from power-on; older cold-boot
   measurements were around ~3 min. *Nav2 Goal* becomes available here.
6. `joy_node`, `patrolbot_joy_teleop`, the safety watchdog, fail-closed dock manager, and
   `laser_static_tf` also start in this container.

## Readiness checkpoints

| You can… | As soon as… |
|---|---|
| See `/odom`, `/scan` | the bridge connects (Stage 2) |
| See the map, provide an authorized initial pose | localization activates (Stage 3.3, seconds) and a local command interface is available |
| Drive with the joystick | the mobile base + bridge are up (Stages 1–2) |
| Send a *Nav2 Goal* | navigation fully activates (Stage 3.5, roughly ~70 s expected after the boot-time network-wait fix) |

## Why the ordering matters

- **Smoother activation before goals:** an unactivated `teleop_velocity_smoother` silently drops
  navigation output — the robot localizes but won't drive. `lifecycle_mgr.py` exists to prevent
  this.
- **TF before scans:** the bridge's 50 Hz TF timer guarantees `odom→base_link` is buffered before
  any scan reaches a costmap message filter, avoiding dropped-message churn at startup.
- **Localization before navigation:** staging lets `map→odom` lock in fast, then loads the heavy
  half — the difference between a usable map in seconds and a CPU-starved cold start.

The lifecycle transitions each Nav2 node goes through are on [State Machines](state-machines.md).
