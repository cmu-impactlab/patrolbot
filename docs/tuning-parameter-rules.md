---
title: Tuning parameter rules
description: Compare packaged YAML values, Nav2 Jazzy domains and PatrolBot policy.
---

# Tuning parameter rules { #tuning-inputs-current-yaml-first-documented-domains-second }

Use the robot repository's packaged YAML for starting values.
For an installed robot, compare [configuration ownership and startup selection](reference/configuration.md#startup-versus-readback)
with [dashboard readback](deployment/remote-operation.md#reset-and-readback).

- `ros2_ws/src/patrolbot_navigation/config/nav2_params.yaml` — AMCL, RPP,
  navigation smoother and behavior server.
- `ros2_ws/src/patrolbot-launch/param/defaults/smoother.yaml` — final ordinary
  drive ceilings.

Examples: `alpha1=0.05`, particles `1000–4000`, `sigma_hit=0.2`, desired cruise
`0.22 m/s`, final-approach minimum `0.08 m/s`, final ceilings `0.30 m/s` and
`0.70 rad/s`. These examples describe source values. See
[advanced tuning](advanced-tuning.md) for current read and status behavior.

## Validation policy { #validation-policy }

For source and contract review, check the intersection of the parameter's
documented domain, type and dependencies with the robot's narrower policy.
The retained registry defines inclusive and exclusive endpoints and the
dependency groups. An example default supplies a starting value. Use an upper
bound only where the documented domain or reviewed policy specifies one.

| Family | Documented domain / relationships | Additional robot policy |
| --- | --- | --- |
| AMCL motion noise, update thresholds | Finite values with nonnegative noise/movement semantics; docs do not publish universal upper bounds | Existing reviewed ranges remain local tuning budgets, not ROS limits |
| Particles / beams | Integer counts; particle minimum cannot exceed maximum; beam sampling needs multiple beams | Existing CPU/resource budgets are retained and labeled as robot policy |
| `sigma_hit` | Positive Gaussian-model standard deviation; zero produces a degenerate denominator | Upper edit limit `1.0` is local policy |
| `z_hit`, `z_rand` | Mixture weights; used likelihood-field weights sum to 1 | Both weights are validated as a coherent group |
| `pf_err`, `pf_z` | Positive population error/quantile multiplier, not arbitrary motion controls | `pf_z` has no invented upper bound; documented `2.33` is accepted while YAML starts at `0.99` |
| RPP approach minimum | Nav2 Jazzy explicitly requires `min_approach_linear_velocity > 0.01` | Must also fit the selected cruise/robot speed policy |
| RPP lookahead | Correct distance/time units and ordered minimum/maximum | Existing finite reviewed ranges remain local budgets |
| RPP approach scaling distance | Docs recommend less than half the local costmap width | Robot policy enforces `< 1.5 m` for the current YAML's `3 m` costmap; a source-consistency test binds the geometry |
| Speed/angular targets | Respect producer types and dependency groups | Retain lower producer settings within the [ordinary-drive envelope](advanced-tuning.md#evidence-boundary) |

The RPP rotate-to-heading target (`0.9 rad/s`) and the Nav2 smoother angular
target (`1.0 rad/s`) illustrate why source values must be traced through the
downstream cap. See [reviewing a parameter change](reference/configuration.md#review-a-parameter-change)
and [motion arbitration](safety/safety-chain.md#arbitration-and-obstacle-handling).

## Official references { #official-references }

Use the ROS 2 Jazzy/Nav2 documentation for parameter semantics.

- [AMCL](https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/others/configuring_amcl/)
- [Regulated Pure Pursuit](https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/controller_plugins/configuring_regulated_pp/)
- [Velocity smoother](https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/core_servers/configuring_velocity_smoother/)
- [Behavior server](https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/core_servers/configuring_behavior_server/)

The October 2026 source cross-check covered `nav2_amcl/src/pf/pf.c`, the laser
models' `2*sigma_hit*sigma_hit` denominator, RPP's `parameter_handler.cpp` and
`std::clamp` lookahead, and the smoother's configure-time sign checks.
[Nav2 1.3.12 source](https://github.com/ros-navigation/navigation2/tree/1.3.12)

Local validation sources include `contracts/robot-tuning.registry.json`,
`contracts/test_robot_tuning_sources.py` and the bridge's
`test_tuning_documented_bounds.py`. Installed parameter behavior and live
mutability require independent evidence.
