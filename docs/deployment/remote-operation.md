---
title: Remote Operation
description: Observe PatrolBot remotely while keeping DDS local to the Pi.
---

# Remote Operation

PatrolBot uses `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`, selected by the
single `x-patrolbot-config.ros_discovery_range` scalar in
`docker/docker-compose.yml`. The core stack and the web bridge communicate
over DDS on the Pi.

## Supported observation path

Use SSH for read-only status and logs:

```bash
ssh robot-pi2 'cd /home/ubuntu/patrolbot-repo && ./docker/status.sh'
ssh robot-pi2 'docker logs --tail 100 patrolbot-navigation'
ssh robot-pi2 'docker logs --tail 100 patrolbot-bridge'
```

The optional web dashboard uses a separate application bridge on the Pi. It
does not open another SBC connection. Its command capability is a distinct,
explicit mode and must be reviewed independently; telemetry availability does
not imply permission to send a goal or initial pose.

## Remote access

```mermaid
flowchart LR
    subgraph PI["Pi host namespace"]
        CORE["bringup + bridge + navigation"]
        CORE <-->|"host-network DDS"| APP["optional reviewed app bridge"]
    end
    LAP["Operator laptop"] <-->|"authenticated dashboard"| APP
    LAP -->|"SSH management"| PI
```

For ROS topic and graph diagnostics, run the CLI on the Pi over SSH.

## Command boundary

- Read-only SSH checks are safe when they do not create a second TCP 7272 client.
- A navigation goal, initial pose, hardware-control service, or velocity is an
  explicit robot command even when sent through a dashboard.
- Velocity publication requires the operator to be told the exact topic,
  magnitude, direction, duration/distance, safety bounds, and stop conditions,
  followed by explicit approval.

See [Network Setup](network-setup.md) for the underlying topology and
[Limitations](../reference/limitations.md) for what the containment boundary
means in practice.
