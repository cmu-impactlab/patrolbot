---
title: Configuration ownership
description: Determine which source selected the effective robot and dashboard configuration.
---

<a id="configuration"></a>

# Configuration ownership

When a parameter differs from Git, record the role, image, mounts, selected
startup revision and observation time before comparing values. A desired value,
the revision selected at startup and a fresh observation may differ.

<a id="where-configuration-lives"></a>

| Boundary | Where to look | What can change the result |
|---|---|---|
| SBC | `hardware/patrolbot_hw_server/undock_profile.conf`, `patrolbot_server.cpp` | Installed profile, controller firmware and actual mapping; not a ROS parameter set |
| Pi services | `docker/docker-compose.yml`, `docker/Dockerfile`, `docker/Dockerfile.nav2-fixes` | Image, overlay, mounted sources, domain, role and shared state |
| Bringup | `ros2_ws/src/patrolbot-launch/launch/bringup.xml` | Mux file and the startup-resolved final smoother file are independent |
| Navigation and manual group | `ros2_ws/src/patrolbot_navigation/launch/` | Both consume navigation settings even though manual processes run in bringup |
| Web bridge | Dashboard `ros2_ws/src/patrolbot_web_bridge/patrolbot_web_bridge/bridge_node.py` | Node declarations and actual ROS arguments, not an assumed copy of example YAML |
| API and browser | Dashboard `server/app/settings.py`, `infrastructure/docker-compose.production.yml`, `/api/config` | Environment, session roles, advertised robot capabilities and map context |

## Bridge parameters

Start with `ros2_ws/src/patrolbot_bridge/patrolbot_bridge/bridge_node.py`,
then `ros2_ws/src/patrolbot_bridge/config/bridge_params.yaml`. Compare
[selected parameters](../ros2/parameters.md) to live readback. An invalid
hardware state can coexist with visible ROS topics. Confirm bumper masks
against physical switches, not the assumed position of a docked robot.

## Configuration by consumer { #settings-that-must-not-change }

<a id="nav2-parameters"></a>
<a id="localization-amcl"></a>
<a id="controller-regulated-pure-pursuit"></a>
<a id="use_collision_detection-false-controller-rpp"></a>
**Localization and controller.** Compare [Nav2 defaults](../ros2/parameters.md#nav2-confignav2_paramsyaml)
with the [parameter rules](../tuning-parameter-rules.md). Disabling the
controller's own collision detection does not remove the downstream monitor.

<a id="base_shift_correction-false-collision-monitor"></a>
<a id="source_timeout-05-collision-monitor"></a>
<a id="transform_tolerance-10-costmaps-and-collision-monitor"></a>
**Collision Monitor.** Check [observation timeouts and direction-dependent zones](../safety/safety-chain.md#arbitration-and-obstacle-handling)
and [TF recovery](../architecture/software-architecture.md#the-tf-tree).
Transform tolerance cannot make a stale observation fresh.

<a id="costmaps"></a>
<a id="footprint"></a>
<a id="always_send_full_costmap-true-local-costmap-only"></a>
<a id="cost_scaling_factor-inflation-layer"></a>
**Costmaps.** Review footprint, inflation and full-grid publication in each
costmap block of `patrolbot_navigation/config/nav2_params.yaml`. Compare
the resulting geometry with the [selected floor](../deployment/floor-maps.md).

<a id="bond_timeout-00-lifecycle-managers"></a>
**Lifecycle.** Review [composition and recovery](../architecture/software-architecture.md#the-composed-nav2_container-and-why-composition-is-mandatory)
before changing bond timeouts.

<a id="mux-priorities"></a>
<a id="velocity-smoothers"></a>
**Velocity.** Follow the [mux priority table](../safety/safety-chain.md#arbitration-and-obstacle-handling)
and the [final smoother](../ros2/parameters.md#final-velocity-smoother-smootheryaml).

## Review a parameter change

For example, to explain a speed limit, compare the controller's desired
speed, Nav2 smoother, final mobile-base smoother, bridge policy and
[independent SBC rejection bounds](../devices/actuators.md#scalability--tuning-notes).
Identify which role loads each file in the [launch graph](../ros2/launch-system.md).
For each consumer record the declared default, YAML and launch overrides,
selected startup file and fresh runtime readback. Check signs, units and
the limiting direction. A change to one layer may not change the output.

For a shared policy, check `contracts/` in both repositories and rerun
[contract and fixture checks](../development/testing.md#dashboard-and-paired-contracts).
For a map, use the [content revision](../deployment/floor-maps.md).
Review image and mount changes together with the [restore set](../deployment/updates.md).

## Startup versus readback

In `ros2_ws/src/patrolbot_bridge/patrolbot_bridge/`, `tuning_run.py` and
`tuning_startup.py` guard startup. Defaults alone are used when tuning is
disabled **and** no state is expected. Existing state markers can require a
validated load even with the flag off. A mismatch between the startup pointer
and active revision can refuse startup rather than silently falling back.
The selected scope is merged over defaults for the consumer.

The bridge writes shared state; navigation and bringup mount it read-only.
`tuning_store.py` retains revisions and job records. `tuning_service.py` exposes
**read and status** only. Neither a persisted job nor activation code in the
source tree establishes an available runtime write API. `tuning_readback.py`
expires observations after 3 s or a generation change. Report missing or
expired evidence as unknown, not as an applied default.

See [launch dependencies](../ros2/launch-system.md#patched-interfaces) and
[motion authorization](../safety/safety-chain.md) before interpreting a
runtime setting as an enforced movement limit.
