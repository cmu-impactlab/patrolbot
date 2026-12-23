---
title: patrolbot-launch
description: Mobile-base input ownership, command remapping and recovery of the final velocity smoother.
---

# patrolbot-launch

<a id="purpose"></a>
<a id="example-usage"></a>

`ros2_ws/src/patrolbot-launch/` owns the last velocity selection before the
hardware bridge. Follow the [three includes](../ros2/launch-system.md#mobile-base-launch)
from `launch/bringup.xml`. Removing the navigation container does not remove
the gamepad processes. Losing bringup can remove both manual control and the
ROS protective zero path.

<a id="dependencies"></a>
<a id="package-layout-active-files"></a>
<a id="public-interfaces"></a>
<a id="internal-architecture-the-remaps-that-matter"></a>

| File | Contract |
|---|---|
| `param/defaults/mux.yaml` | Priorities and expiry times for all six [input slots](../safety/safety-chain.md#arbitration-and-obstacle-handling) |
| `launch/mobile_base.xml` | `cmd_vel_mux` selects a `Twist` on `/cmd_vel_out` |
| `launch/smoother.xml` | Remaps the smoother's input `/cmd_vel` to `/cmd_vel_out` and output `cmd_vel_smoothed` to `/cmd_vel`; reversing these creates the wrong consumer graph |
| `param/defaults/smoother.yaml` | Default open-loop 20 Hz smoothing, 0.5 s input timeout. `PATROLBOT_SMOOTHER_PARAMS_FILE` can select resolved startup settings. |
| `lifecycle_mgr.py` | Checks maintenance and persistent holds before configuring and activating the smoother. Respawning the executable alone leaves it unconfigured. |

<a id="where-to-read-more"></a>

When `/cmd_vel_out` is active but `/cmd_vel` is silent, inspect lifecycle state,
holds, remaps and the actual publisher identity. If both are active, move to
[bridge admission](patrolbot_bridge.md). Confirm achieved rates and behavior
after a restart on the target image. The packaged `patrolbot-sh.p` is a model
profile, not proof of hardware geometry or the active ARIA configuration.
