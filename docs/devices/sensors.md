---
title: Sensors and odometry
description: From ARIA acquisition through freshness checks, odometry validation and publication of laser, sonar and battery data.
---

# Sensors and odometry

<a id="sensors"></a>
<a id="sensor-data-path-summary"></a>

The [hardware evidence](../architecture/hardware-architecture.md) distinguishes
vendor design, configuration and dated readings. Here the question is whether
a **particular observation** can update ROS. The SBC reads ARIA; on the Pi,
`patrolbot_bridge` separates socket receipt from navigation and auxiliary
publication. The newest queued line can replace an older one.

## SICK LMS-200 laser

The [guide, §6.7, p. 32](../reference/hardware-manuals.md#guide) describes
the original scanner options. The following filters belong to this implementation.

`hardware/patrolbot_hw_server/patrolbot_server.cpp` reads the latest available
scan through ARIA. It sends metres and elapsed acquisition age, not the SBC
wall clock. Missing or old data can yield an empty `LASER` field with age −1.
The serial scanner session can fail independently of the base session.

```mermaid
flowchart TD
    L["LASER field with ranges"] --> A{"Age field?"}
    A -->|absent on older peer| Legacy["Arrival estimate only"]
    A -->|present| V{"One valid age plus queue delay at most 500 ms?"}
    V -->|no| Drop["Skip scan"]
    V -->|yes| S["Estimate acquisition stamp on Pi"]
    Legacy --> F["Filter normal ranges"]
    S --> F
    F --> P["LaserScan in laser_frame"]
```

`scan_timing.py` distinguishes absent metadata from malformed, duplicate or
negative ages. The latter are rejected. The age estimate omits unknown network
transit. A new publication timestamp cannot turn an old range into a fresh one.
On `/scan`, nonfinite readings and values **below 0.10 m** become infinity.
`range_max` is 8 m, the angular span is −π/2 to +π/2 and `scan_time` is 0.05 s
metadata. None of these certifies obstacle coverage. The configured static roll
corrects the flipped scanner; verify lateral alignment against known objects.

### Laser power and loss

<a id="failure-conditions"></a>

`lidar_power.hpp` and `lidar_state.py` distinguish support, requested power and
fresh readings. The controller chord is consumed once until released; the web
path calls the same `/patrolbot/set_lidar_power` service. Power control needs a
commissioned capability and [idle, fresh state](../safety/safety-chain.md#command-by-state).
OFF records a command, not an electrical measurement. ON enters `STARTING`;
the SBC attempts serial reconnection asynchronously at intervals of at least
5 s when allowed. Without a fresh scan within 60 s it can reach `FAULT`.
The bridge requires ready state and recent acquisition, with no pending power
change or hold. Restored ranges alone need not restore localization.

## Sonar

Compare [guide §6.6, p. 32 and §8.2, p. 54](../reference/hardware-manuals.md#guide)
with the [model file](../reference/hardware-manuals.md#aria) and the selected
departure channels below.

| Stage | Decision |
|---|---|
| Configuration | `hardware/patrolbot_hw_server/undock_profile.conf` selects rear indices **11, 12, 13** based on the 2026-07-29 capture. The 16 ARIA slots and the manufacturer's four rear units answer different questions. Rear-right coverage was incomplete. |
| Acquisition | `sonar_telemetry.hpp` checks every required index, timestamp and finite positive range. The profile allows up to 500 ms. A missing or invalid channel invalidates the group: no `SONAR` field and age −1. |
| Projection | Fresh ranges at least 4335 mm count as acquisitions but contribute no echo point. Otherwise add the sensor origin to range times its direction, then convert mm to m. The oldest required reading determines reported group age. |
| ROS | `sonar_timing.py` requires one data field and one valid age including local delay. The bridge publishes `/sonar` as `PointCloud2` in `base_link`. A fresh empty cloud differs from no fresh message. Neither proves rear clearance. |

Collision Monitor uses these points for automatic motion. Sonar is not a costmap
source. During exclusive reverse the SBC evaluates rear sensing itself; the
profile's 0.20 m near-field floor and 0.25 m rear stop distance are not laser
filters. Validate sensor mapping, no-echo behavior and swept coverage physically.

## Wheel motion, gyro and odometry

See [guide Ch. 9, pp. 57–60 and 72–73](../reference/hardware-manuals.md#guide)
for SIP fields and heading correction modes.

1. The embedded **µARCS** firmware (the name used in this PatrolBot guide and
   source) counts wheel encoder motion, controls velocity and can fuse an analog
   gyro into the pose reported by a server information packet (SIP). The
   [August readback](../architecture/hardware-architecture.md#what-is-known-about-this-base)
   is not an independent measurement of fusion or an IMU topic.
2. ARIA supplies pose and velocities. The SBC converts mm and degrees into
   SI units. The raw encoder pose used for departure progress and optional
   wheel diagnostics are separate from the ordinary navigation pose.
   `sip_odometry.hpp` carries controller sample timing; a socket read is not
   a new controller measurement.
3. `odom_epoch.py` checks session and origin. `odom_validation.py` checks
   source order, age, repeats, conflicting samples, finiteness, linear and
   angular speed, displacement and wrapped heading changes. Defaults in
   `config/bridge_params.yaml` include 0.30 m/s, 1.20 rad/s and expected
   period 0.05 s. A repeat cannot renew stale odometry. A usable scan may
   still publish when an odometry sample is rejected.
4. `odom_covariance.py` accumulates bounded pose uncertainty from displacement
   and yaw with separate twist noise. Accepted `/odom` samples populate history
   used to compare pose estimates. The bridge broadcasts `odom → base_link`
   immediately on recovery and on a **50 Hz timer** while fresh (default
   timeout 0.5 s). A timer tick is not an encoder sample.

The [other TF edges](../architecture/software-architecture.md#the-tf-tree) are
owned by AMCL and the navigation launch. A socket reconnect with the same
origin is different from a server restart with a new origin. In the latter
case the old alignment cannot be assumed valid. Inspect epoch, generation,
recovery stage and accepted seed in `/patrolbot/base_state`.

## Battery

See [PTLB p. 1, Batteries](../reference/hardware-manuals.md#ptlb) for nominal
ratings and [guide §6.3](../reference/hardware-manuals.md#guide) for charging.

The auxiliary `BATT` section carries voltage, state of charge (negative when
unavailable), controller charge code and temperature. The bridge records
`DOCK` before evaluating battery status, even though it appears later in the
frame. `/battery` and `/diagnostics` are interpreted outputs, not independent
contact switches. Compare them with [typed base state](controllers.md).

## Evidence and verification

<a id="calibration-mounting"></a>

Python module names above resolve under `ros2_ws/src/patrolbot_bridge/patrolbot_bridge/`;
the parameter file and `test/` are in the parent package. Start with
`bridge_node.py` and compare `hardware/patrolbot_hw_server/scan_timing.hpp`,
`sonar_telemetry.hpp` and `sip_odometry.hpp`. Check the robot's actual sample
ages, packet repeats, acquisition gaps, encoder scale, drift, covariance and
TF alignment. Nominal cadence cannot establish transport latency or calibration.
