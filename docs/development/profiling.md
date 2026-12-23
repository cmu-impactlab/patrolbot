---
title: Profiling
description: Distinguish resource pressure, queue delay and source age from configured ROS rates.
---

# Profiling

<a id="what-is-not-profiled"></a>

Measure a single workload at a time. Record the image and overlay, effective
map ID and dimensions, input rates, hardware, sample interval and observer.
Compare a cold start with a warm run separately. A mock browser timing
does not measure the ROS graph.

## The numbers that matter

| Source expectation | What to measure |
|---|---|
| Navigation include delayed by 20 s in `bringup.launch.py` | Time to load components, configure, accept a seed and activate; each has a different endpoint |
| SBC loop sleeps 50 ms, AUX every other pass | Accepted odometry, scan and AUX intervals, source age, dropped or repeated samples and delivery latency |
| Local TF timer 50 Hz | Time since the last accepted pose, not just broadcaster rate |
| Controller and local costmap configured for 5 Hz | Distribution of update and compute time against the 200 ms period; count missed cycles |

## Measuring runtime performance

Use the [same observation environment](debugging.md#missing-or-stale-topics)
before and after the change. On a test host running the corresponding roles:

```bash
docker stats --no-stream patrolbot-navigation patrolbot-bridge patrolbot-bringup
```

<a id="the-three-pi-constraints-that-shaped-the-design"></a>
<a id="1-memory-the-large-map-ooms"></a>
<a id="2-file-descriptors-dds-port-exhaustion"></a>
<a id="3-cpu-startup-contention"></a>
<a id="tuning-levers-and-their-costs"></a>

Capture memory peak during PGM decode and inflation, process file-descriptor
counts versus actual limits, CPU contention and component exit logs.
Review `MAGICK_THREAD_LIMIT`, `OMP_NUM_THREADS` and composition in the
selected launch. Prior resource pressure is a hypothesis; check current
limits and termination evidence before diagnosing an out-of-memory event.

For latency, correlate a stamped sensor sample with its consumer or a
command ID with its ACK and result. `/cmd_vel` is unstamped; capture local
receipt times on one clock. Account for clock offsets and observer overhead.
Report median, tail, worst gap and missing samples. Keep [safety thresholds](../safety/safety-chain.md)
fixed while measuring. See [test tiers](testing.md) before extrapolating
from an accelerated fixture.
