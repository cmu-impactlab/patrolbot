---
title: Building
description: Select a build for the ROS workspace, SBC server or dashboard and verify which artifacts it produces.
---

# Building

Choose the smallest build that exercises your change. The
[dashboard tutorial](quickstart.md) needs no native build. Use clean,
disposable builders without robot devices, live networking to the robot or
deployment environments.

## ROS 2 Jazzy workspace

<a id="pi-colcon-workspace"></a>

Start in `patrolbot/ros2_ws/` with a fresh Bash environment. Match
[docker/Dockerfile](https://github.com/cmu-impactlab/patrolbot/blob/f0ab9ee72b3a341d11c8343b275c774dd23a0a4d/docker/Dockerfile):
Jazzy ROS base, colcon common extensions, CMake, build-essential, Python YAML,
Nav2 bringup, twist mux, joy, tf2_ros, rclcpp_components and urg_node.
Installed drivers need not be launched. Resolve manifest dependencies and
use a compatible system Python; a dashboard venv is not the ROS underlay.

```bash
source /opt/ros/jazzy/setup.bash
colcon list
colcon build --packages-select patrolbot_interfaces patrolbot_bridge \
  patrolbot_dock_manager patrolbot_docking_plugins patrolbot-launch patrolbot_navigation
```

Use the exact hyphen in `patrolbot-launch`. Exclude `rosaria2`. Review
failed or aborted packages before using any resulting install. In a **new**
shell in the same workspace:

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 pkg prefix patrolbot_bridge
ros2 interface show patrolbot_interfaces/msg/BaseState
```

<a id="verifying-the-build"></a>
<a id="clean-rebuild"></a>

Check that the prefix belongs to this install and the definition includes
`session_generation` and `lidar_scan_age`. For a leaf-only edit build
that package against already installed dependencies. For an interface,
toolchain or branch change rebuild all six in a fresh tree. Changes to
launch, YAML and plugins must reach the install rules and effective runtime
paths. This workspace alone does not supply the [patched Nav2 overlay](../deployment/docker.md).

## SBC server

<a id="sbc-aria-server"></a>

On an ABI-compatible **build host**, `hardware/patrolbot_hw_server/Makefile`
expects `/usr/local/Aria/{include,ArNetworking/include,lib}`, Aria,
ArNetworking and pthread. From `patrolbot/`:

```bash
make -C hardware/patrolbot_hw_server -B all
make -C hardware/patrolbot_hw_server test-aria
```

<a id="running-linttests"></a>

`-B` forces recompilation. The resulting `patrolbot_server` is a build
artifact. `test-aria` exercises the SIP fixture, not controller hardware.
Check target architecture and linked library versions. Without ARIA, use
the [portable suites](../development/testing.md) instead. Never run a
commissioning probe alongside the server.

## Dashboard and containers

<a id="docker-image-for-the-pi-5"></a>

From `patrolbot-dashboard/frontend/` after [installation](installation.md):

```bash
npm run build
npm run check-bundle
```

<a id="next"></a>

Check TypeScript and Vite output, then the initial download budget. The
production image has its own build recipe. Continue to [image construction](../deployment/docker.md),
[testing](../development/testing.md) or [diagnosing a build failure](../development/debugging.md).
