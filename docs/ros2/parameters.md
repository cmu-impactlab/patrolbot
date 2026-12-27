---
title: ROS 2 Parameters
description: Trace declarations, YAML defaults, fixed software cutoffs and effective startup values.
---

# ROS 2 parameters

These are source defaults at the [reviewed revisions](../architecture/overview.md#source-revisions).
Use [configuration ownership](../reference/configuration.md) to determine which
file, launch argument or retained revision supplied a running value. Package
paths below start at `ros2_ws/src/`.

<a id="bridge-constants-bridge_nodepy"></a>

## Bridge

`patrolbot_bridge/patrolbot_bridge/bridge_node.py` declares ROS parameters;
Compose supplies `patrolbot_bridge/config/bridge_params.yaml` for selected overrides.

| Name | Baseline | Interpretation |
|---|---|---|
| `server_ip`, `server_port` | SBC endpoint, TCP 7272 | Connection target, independent of DDS discovery |
| `connect_timeout`, `receive_timeout`, `reconnect_delay`, `control_timeout` | 5, 3, 3, 6 s | Four separate timers; none establishes physical rest |
| `odom_tf_timeout`, `odom_expected_period` | 0.5, 0.05 s | Fresh transform lifetime versus expected sample period |
| `odom_max_linear_speed`, `odom_max_angular_speed` | 0.30 m/s, 1.20 rad/s | Odometry plausibility limits, not desired cruise speeds |
| `bumpers_mapped`, `front_bumper_mask`, `rear_bumper_mask` | true, 32256, 126 in YAML | Pi interpretation, separate from SBC masks and watchdog enable |
| `SCAN_RANGE_MIN` | 0.10 m | **Code constant**, not a ROS parameter. See [laser filtering](../devices/sensors.md#sick-lms-200-laser). |

<a id="joystick-teleop-patrolbot_joy_teleoppy"></a>

## Joystick

`patrolbot_navigation/scripts/patrolbot_joy_teleop.py` declares `max_linear`
and `max_linear_cap` at 0.30 m/s. `max_angular` and `max_angular_cap` default
to 0.70 rad/s; `min_angular` is 0.10 rad/s. `rate` is 30 Hz. Neither trim nor
the deadman changes downstream bounds.

<a id="amcl-localization"></a>
<a id="controller-rpp-controller_server-followpath"></a>
<a id="costmaps"></a>
<a id="collision-monitor"></a>
<a id="nav2-internal-velocity-smoother"></a>
<a id="launch-time-environment-variables-bringuplaunchpy"></a>

## Nav2 configuration { #nav2-confignav2_paramsyaml }

`patrolbot_navigation/config/nav2_params.yaml` is shared by multiple consumers.

| Consumer | Selected settings | Consequence |
|---|---|---|
| AMCL | `likelihood_field_prob`, differential model, beam skipping, 1,000–4,000 particles, `set_initial_pose: false` | Loading a map does not seed a pose. Recovery may override reset parameters. |
| Planner | `GridBased`, NavFn, `use_astar: false`, `allow_unknown: true` | A planned route is not evidence that unknown space is free. |
| Controller | 5 Hz, Regulated Pure Pursuit, `desired_linear_vel: 0.22`, reversing and internal collision detection disabled | A recovery behavior can still reverse. Collision Monitor is downstream. |
| Progress and goal checkers | 0.25 m in 10 s; goal tolerances 0.25 m and 0.50 rad | A progress failure differs from arrival within tolerance. |
| Costmaps | Local rolling 0.1 m; global configured 0.2 m | Distinguish configured grid resolution from source map pixels and actual loaded grid. |
| Navigation smoother | Open loop, 20 Hz, ±0.26 m/s and ±1.0 rad/s | Feeds `/cmd_vel_smoothed`, not the final hardware bridge |
| Collision Monitor | `base_shift_correction: false`, source timeouts 0.5 s | Inspect actual TF and observation ages on reconnect. |

### Docking and hardware-readiness gates

`patrolbot_dock_manager` uses `dock_id: main_charger` and
`dock_pose_configured: true`. This is not physical survey evidence. The
configured sensor timeout is 0.5 s, precheck timeout 5 s, reverse request
0.53 m at 0.10 m/s and maximum duration 45 s. Handoff defaults to 4 s
in `patrolbot_dock_manager/patrolbot_dock_manager/dock_manager.py`.
The turn requests π radians with `spin_timeout: 20.0`. The 5 s dock pose
initialization timeout belongs to **explicit localization**, not a mandatory
post-undock AMCL refresh. Hardware limits in
`hardware/patrolbot_hw_server/undock_profile.conf` are independently enforced.

<a id="final-velocity-smoother-smootheryaml"></a>

## twist_mux (`mux.yaml`)

Compare `patrolbot-launch/param/defaults/mux.yaml` with the navigation mux in
the Nav2 YAML. The [priority table](../safety/safety-chain.md#arbitration-and-obstacle-handling)
is the reference for both. `patrolbot-launch/param/defaults/smoother.yaml`
sets the final smoother to 20 Hz, ±0.30 m/s and ±0.70 rad/s, with a 0.5 s
velocity timeout. Check the effective startup file and lifecycle activation.
