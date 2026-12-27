---
title: Coding Standards
description: The conventions PatrolBot's code follows — ament linters, ROS 2 idioms, the defensive parsing style in the bridge, and the documentation-as-you-go expectation.
---

# Coding Standards

PatrolBot is a small codebase maintained by a small team. The standards below are partly enforced
by tooling (ament linters) and partly conventions visible in the existing code. New code should
read like the code around it.

## Language and framework conventions

| Area | Convention |
|---|---|
| **Pi nodes** | Python for the bridge, teleop and mobile-base lifecycle helper; C++ for Nav2 components and the docking plugin |
| **SBC** | C++ against ARIA; built with `make` |
| **ROS 2 version** | Jazzy idioms (composable nodes, lifecycle, `geometry_msgs/Twist` velocity) |
| **Frames** | `map` → `odom` → `base_link` → `laser_frame`; never invent parallel frame names |
| **Topics** | keep the documented [topic graph](../ros2/topics.md); the `cmd_vel` chain naming is load-bearing |

## ament linters (separate checks)

<a id="ament-linters-the-enforced-part"></a>

The `ament_python` packages ship the standard test templates
(`test_copyright.py`, `test_flake8.py`, `test_pep257.py`) and the `ament_cmake` packages use
`ament_lint_auto` + `ament_lint_common`. So:

- **Python:** PEP 8 (flake8) and PEP 257 docstrings.
- **C++:** the ament lint set (uncrustify-style formatting, cpplint).
- Run them with `colcon test` — see [Testing](testing.md).

## Defensive-parsing style (the bridge)

The bridge sets the tone for how PatrolBot handles untrusted input from the wire. Follow it when
touching any parsing path:

- **Never let a bad line crash the node.** Every parse path is wrapped so a malformed message is
  skipped, not fatal.
- **Isolate independent data.** Navigation (`ODOM|LASER`) and auxiliary (`AUX`) data are parsed
  independently; a sonar/battery glitch must never affect `/odom` or `/scan`.
- **Decouple timing from delivery.** TF is published on its own 50 Hz timer, not when a scan
  arrives. Consumers still need to handle missing transforms and stale input.
  Test malformed fields explicitly and preserve diagnostic evidence of rejection.

## Configuration and "magic numbers"

- Robot-specific tunables live in **config**, not code: `nav2_params.yaml`, `mux.yaml`,
  `smoother.yaml`. Prefer adding a parameter to hard-coding.
- Where a constant *is* in code (e.g. the bridge's `SCAN_RANGE_MIN`),
  give it a name and a comment explaining the *why*, as the existing code does.
- Any value with a non-obvious reason (e.g. `base_shift_correction: False`, `bond_timeout: 0.0`,
  `MAGICK_THREAD_LIMIT=1`) **must** carry a comment explaining the failure it prevents. These
  comments are the difference between "looks removable" and "load-bearing."

## Comment the failure modes, not the obvious

The existing config files are heavily commented where a setting prevents a specific failure
(costmap timeout, container SIGABRT, bond starvation, OOM). Keep this up: a future maintainer who
changes `base_shift_correction: False` needs the historical reconnect case to test.

## Keep written docs in sync with the reviewed sources { #keep-written-docs-in-sync-with-the-live-system }

A recurring problem in this project is **docs drifting from the running code** (the laser TF, the
map resolution, the launch mode). When you change a structural fact:

1. Update the relevant package `README.md`.
2. Update this site under [`docs/`](../index.md) and the affected paired contract.
3. Verify installation separately before describing a change as deployed.

Drift is the failure mode this project actually suffers from: the laser TF, the map resolution,
and the launch mode each went stale in the docs while the robot moved on. See
[Documentation Standards](../contributing/documentation-standards.md).

## Git hygiene

- Core Pi packages share the robot repository. The optional web bridge
  belongs to the [dashboard repository](../internals/repository-structure.md).
- Remove editor temp files (`*~`, `#file#`) and dead experiments rather than committing them;
  several are already flagged as [legacy/dead](../internals/legacy-components.md).
