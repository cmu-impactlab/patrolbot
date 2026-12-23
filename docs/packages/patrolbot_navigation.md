---
title: patrolbot_navigation
description: Navigation package sources, launch consumers, policy dependencies and diagnostic boundaries.
---

# patrolbot_navigation

<a id="purpose"></a>
<a id="dependencies"></a>
<a id="example-usage"></a>

This package installs configuration and launch files for Nav2 **and** Python
programs used outside the Nav2 process. In `ros2_ws/src/patrolbot_navigation/`,
start with `CMakeLists.txt` for installed programs and the
[launch map](../ros2/launch-system.md) for what actually runs.

<a id="package-layout"></a>
<a id="public-interfaces"></a>
<a id="internal-architecture"></a>

| Package path | Consumer |
|---|---|
| `launch/manual_control.launch.py` | Mobile-base bringup includes joystick, feedback and watchdog. All four processes are outside `nav2_container`. |
| `scripts/patrolbot_joy_teleop.py`, `joystick_policy.py` | Manual activity, takeover cancellation and priority-8 input; [controller details](../devices/interfaces.md) |
| `scripts/patrolbot_safety_watchdog.py`, `safety_policy.py` | Protective zero on priority 10; [watchdog limits](../safety/safety-chain.md) |
| `launch/bringup.launch.py` | Static laser TF, dock manager, localization and delayed navigation includes |
| `maps/catalog.json` and `maps/` | Map identity, occupancy data and geometry shared with bridge and dashboard |
| `config/nav2_params.yaml` | AMCL, planners, controller, costmaps, monitor, manual components and dock manager. A parameter section alone does not instantiate a node. |
| `config/behavior_trees/` | Single-goal and through-poses navigation policies |

If a goal is accepted but motion never starts, distinguish an inactive controller
from a stale costmap, a mux hold and a final drive rejection. Compare the
[action lifecycle](../ros2/actions.md) with [actual topic flow](../ros2/topics.md).
The installed overlay, plugin versions, map identity and active parameter
sources determine whether this configuration can run as written.

<a id="the-map-and-the-large-map-decisions"></a>

## Obstacles in a changing building

| Layer | Inputs and source settings | What can go wrong |
|---|---|---|
| Global costmap in `map` | Static map, scan obstacle layer and inflation. Configured 1 Hz updates. | A recent cart or pedestrian can be absent from the current route. Map geometry or origin mismatch displaces every obstacle. |
| Local costmap in `odom` | Rolling 3 × 3 m window, 0.1 m cells, scan obstacles and inflation, 5 Hz updates. | Bad local transforms, stale scans or delayed updates can stall following even if the global plan is valid. |
| Both inflation layers | Radius 0.40 m, scaling factor 3.0 in the source YAML. | Tight clearances depend on footprint and localization uncertainty. Cost is not measured stopping distance. |
| Velocity filtering | Direction-selected stop polygons use forward scan and rear sonar after smoothing. | Sparse objects can miss point thresholds. Neither costmap uses sonar. Manual commands bypass these polygons. |

<a id="where-to-read-more"></a>

A moving person can obscure fixed features used by AMCL. A low curb or
overhanging obstacle may never intersect the laser plane. Repeated clearing
can erase recent observations without removing the physical obstruction.
Compare the scan, transforms, costmap update times, action feedback and selected
velocity for the same interval. See [goal execution and recovery](../internals/state-machines.md#navigate-and-stop).
