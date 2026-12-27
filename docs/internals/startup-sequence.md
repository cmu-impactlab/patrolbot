---
title: Startup Sequence
description: Interpret startup observations by checking the next dependency rather than assuming a fixed boot timeline.
---

# Startup sequence

<a id="timeline"></a>
<a id="stage-by-stage"></a>
<a id="stage-0-sbc-beforeindependent-of-the-pi"></a>
<a id="stage-1-pi-mobile-base-patrolbot-bringup-container"></a>
<a id="stage-2-pi-bridge-patrolbot-bridge-container"></a>
<a id="stage-3-pi-nav2-patrolbot-navigation-container"></a>
<a id="why-the-ordering-matters"></a>

The [execution flow](../architecture/execution-flow.md) is the startup reference.
When reading a trace, find the last event supported by evidence and check what
still has to happen.

<a id="readiness-checkpoints"></a>

| Observed | Next question |
|---|---|
| Relay listening | Did [ARIA reach the controller](../architecture/execution-flow.md#sbc-from-relay-to-server)? |
| New TCP session | Are [fresh measurements](../architecture/data-flow.md#inbound-sensor-data) being accepted for this origin? |
| Map visible | Does the [transform chain](../architecture/software-architecture.md#the-tf-tree) include a valid map pose? |
| Navigation processes present | Did [configuration and activation](../architecture/execution-flow.md#nav2-staged-activation) complete? |
| Velocity published | Did it pass the [final mux, smoother and hardware checks](../architecture/software-architecture.md#the-cmd_vel-arbitration-chain)? |
| Dashboard connected | Is the [robot session](../architecture/data-flow.md#robot-to-dashboard-communication) current and advertising the requested capability? |
