---
title: Launch System
description: Resolve Compose roles to ROS processes, package owners, lifecycle dependencies and the Nav2 overlay.
---

# Launch system

Use [execution flow](../architecture/execution-flow.md) for startup order. This
page maps a missing process or interface to the files that should provide it.
Links below target the [reviewed revision](../architecture/overview.md#source-revisions).

<a id="the-three-entry-points"></a>
<a id="retired-launch-fragments"></a>

## From image to process

The [base Dockerfile](https://github.com/cmu-impactlab/patrolbot/blob/f0ab9ee72b3a341d11c8343b275c774dd23a0a4d/docker/Dockerfile)
selects six robot packages. `patrolbot_interfaces` generates types, not nodes.
`patrolbot_docking_plugins` supplies a library, not a running docking server.
The other four supply the executable paths below. The legacy `rosaria2` tree
is excluded. `patrolbot_web_bridge` is separate dashboard source.

<a id="manual-launch-development"></a>

[Compose](https://github.com/cmu-impactlab/patrolbot/blob/f0ab9ee72b3a341d11c8343b275c774dd23a0a4d/docker/docker-compose.yml)
starts `bridge_node` directly but selects bringup and navigation through
[tuning_run.py](https://github.com/cmu-impactlab/patrolbot/blob/f0ab9ee72b3a341d11c8343b275c774dd23a0a4d/ros2_ws/src/patrolbot_bridge/patrolbot_bridge/tuning_run.py).
Trace read-only mounts and startup configuration as well as the image. Directly
launching a package can bypass these choices.

## Mobile-base launch { #mobile-base-launch }

[`patrolbot-launch/launch/bringup.xml`](https://github.com/cmu-impactlab/patrolbot/blob/f0ab9ee72b3a341d11c8343b275c774dd23a0a4d/ros2_ws/src/patrolbot-launch/launch/bringup.xml)
includes three separate roots:

| Include | Ownership and failure boundary |
|---|---|
| [mobile_base.xml](https://github.com/cmu-impactlab/patrolbot/blob/f0ab9ee72b3a341d11c8343b275c774dd23a0a4d/ros2_ws/src/patrolbot-launch/launch/mobile_base.xml) | Respawning `cmd_vel_mux` selects the final source. |
| [smoother.xml](https://github.com/cmu-impactlab/patrolbot/blob/f0ab9ee72b3a341d11c8343b275c774dd23a0a4d/ros2_ws/src/patrolbot-launch/launch/smoother.xml) | `teleop_velocity_smoother` and persistent `lifecycle_mgr.py`. The latter checks holds and manages reactivation after respawn. |
| [manual_control.launch.py](https://github.com/cmu-impactlab/patrolbot/blob/f0ab9ee72b3a341d11c8343b275c774dd23a0a4d/ros2_ws/src/patrolbot_navigation/launch/manual_control.launch.py) | `joy_node`, teleop, controller feedback and safety watchdog. Teleop remaps `/cmd_vel_joy` to `/input/joy`. These programs come from the navigation package but run in **bringup**. |

<a id="the-laser-static-tf"></a>

## Navigation launch { #navigation-launch-patrolbot_navigationlaunchbringuplaunchpy }

[bringup.launch.py](https://github.com/cmu-impactlab/patrolbot/blob/f0ab9ee72b3a341d11c8343b275c774dd23a0a4d/ros2_ws/src/patrolbot_navigation/launch/bringup.launch.py)
owns `nav2_container`, `laser_static_tf` and the separately respawning dock manager.
[Localization](https://github.com/cmu-impactlab/patrolbot/blob/f0ab9ee72b3a341d11c8343b275c774dd23a0a4d/ros2_ws/src/patrolbot_navigation/launch/patrolbot_localization_launch.py)
loads first. [Navigation](https://github.com/cmu-impactlab/patrolbot/blob/f0ab9ee72b3a341d11c8343b275c774dd23a0a4d/ros2_ws/src/patrolbot_navigation/launch/patrolbot_navigation_launch.py)
loads the remaining components after a 20 s timer and starts the separate
`nav_command_mux`. Neither group launches `docking_server`. Process exit of
the component container ends the launch; component lifecycle inactivity is a
different fault. Check the [TF owners](../architecture/software-architecture.md#the-tf-tree)
and lifecycle state separately.

<a id="why-local-copies-of-the-nav2-launches"></a>

## Patched interfaces

[Dockerfile.nav2-fixes](https://github.com/cmu-impactlab/patrolbot/blob/f0ab9ee72b3a341d11c8343b275c774dd23a0a4d/docker/Dockerfile.nav2-fixes)
pins Navigation2 **1.3.12**, checks AMCL and costmap package versions, applies
the [patch series](https://github.com/cmu-impactlab/patrolbot/tree/f0ab9ee72b3a341d11c8343b275c774dd23a0a4d/docker/nav2-patches)
and sources its overlay after the core workspace.

| Patch numbers | Consumer and diagnostic question |
|---|---|
| 0001, 0002, 0003, 0005, 0009, 0012, 0016 | AMCL / bridge epoch recovery: is seed TF ready, was the seed accepted and has a subsequent scan arrived? Warning cadence does not establish freshness. |
| 0004, 0006–0008 | Behavior, BT and plugin owners: did deactivation or repeated loading leave valid component lifetimes? |
| 0010, 0011, 0015 | Lifecycle managers: is configure-only startup honored before bridge-mediated resume? |
| 0013, 0014, 0018 | Map and command owners: has the map been consumed, is navigation idle and is admission permitted? |
| 0017 | Dashboard path polling: does the returned path belong to the active navigation goal? |
| 0019 | Controller output cap support. A patch being present does not enable the optional cap. |

To establish parity, compare installed package and source revisions, overlay
order, effective parameters, loaded components, actual endpoint types and
publisher counts with the selected launch. A Docker tag or a successful docs
build cannot establish reproducibility of the robot image.
