# patrolbot_bridge

TCP-to-ROS 2 bridge between the Pi and the PatrolBot main PC.

## What it does

Connects to the SBC at `10.0.0.1:7272` over the dedicated Ethernet link. A
background thread continuously drains the socket into separate, bounded
latest-value navigation and AUX queues. Independent publisher workers translate
those lines into ROS 2 messages. This prevents a stalled DDS reader from filling
the SBC's TCP send buffer and interrupting both odometry and laser data. The
bridge also forwards ROS velocity commands and two explicit, idempotent
hardware-control requests back to the main PC.

The Pi 5 bridge container additionally sets
`RMW_FASTRTPS_PUBLICATION_MODE=ASYNCHRONOUS`. With `rmw_fastrtps_cpp`, this
keeps DDS network transmission in the middleware's background writer instead of
blocking a bridge publisher worker.

The SBC source loop is nominally 20 Hz; the 2026-07-15 live ROS observation was
about 25 Hz, so operational checks accept the 20–25 Hz range.

**Incoming from main PC:**
```
ODOM:x,y,th,vx,vth|LASER:r1,r2,...,rN\n
AUX:SONAR=x,y;...|SONAR_AGE_MS=age|BATT=volt,soc,chargeState,temp|FLAGS=flags,fault,stall,motors,estop\n
```

Rear sonar freshness requires a paired SBC server and Pi bridge release. The
server validates every mapped rear acquisition under the robot lock and reports
the oldest age. The tracked target profile requires indices 11/12/13, each at
most 500 ms old; this change does not commission coverage or change that profile.
Fresh readings at or above the existing 4335 mm no-echo threshold produce
`SONAR=|SONAR_AGE_MS=age` (a valid empty cloud). Missing, invalid or stale rear
acquisitions omit `SONAR` and emit `SONAR_AGE_MS=-1`; battery/flags still flow.
Near-field echoes remain points, including below the profile's 0.20 m reliable
floor; an empty cloud is never substituted for them.

The updated bridge requires one valid age field, adds local queue age, rejects
totals above 500 ms and subtracts that age from the cloud stamp. A cached
`DOCK.rear_usable` flag is not acquisition evidence. TCP transit and upstream
buffering delay remain unmeasured, so this is not a hard end-to-end age bound.

Mixed releases: a new bridge with an old SBC withholds `/sonar`, while other AUX
topics continue. With the tracked enabled sonar source and 0.5 s timeout,
Collision Monitor holds **all navigation output** on missing/stale sonar. A new
SBC with an old bridge omits unavailable sonar safely, but the old bridge still
arrival-stamps accepted readings: it can add another 0.5 s consumer timeout
after SBC expiry. Both components are required for acquisition-age enforcement;
mixed versions are not full acceptance. Upgrade both during a maintenance hold.

The watchdog directly watches scan/odom and hardware/battery state, not sonar.
Collision Monitor checks the cloud header stamp even for an empty cloud; its
`stop_pub_timeout` (default 1 s) eventually silences repeated zero output, rather
than resuming movement. This protects its navigation path; it does not add sonar
protection to manual paths that bypass it. Hardware undock retains its separate
rear checker. No deployment or physical coverage acceptance follows from the
offline tests.

Publishes:
- `/odom` (`nav_msgs/Odometry`) — robot pose and twist
- `/scan` (`sensor_msgs/LaserScan`, sensor-data BEST_EFFORT QoS) — SICK LMS-200
  scan (−90° to +90°, range 0.25–8 m)
- `/sonar` (`sensor_msgs/PointCloud2`, sensor-data BEST_EFFORT QoS), `/battery`,
  `/diagnostics` — lower-rate auxiliary state
- TF `odom → base_link` at 50 Hz from the latest pose

**Outgoing to main PC:**
```
DRIVE:linear:angular\n
CHARGE_RELEASE:request_uuid\n
MOTOR_ENABLE:request_uuid\n
```
Subscribed topics: `/cmd_vel` (`geometry_msgs/Twist`) — the command after Nav2,
collision monitoring, `twist_mux`, and final velocity smoothing — and the two
deadman-evidence topics, `/patrolbot/manual_active` (F710 joystick teleop) and
`/patrolbot/web_teleop_active` (dashboard on-screen teleop, relayed by the Pi
web bridge), `std_msgs/Bool` each. Fresh evidence from either admits nonzero
`DRIVE` while localization (recovery stage, Nav2 readiness, AMCL pose
freshness, map state) would hold autonomy.

Services:

- `/patrolbot/charge_release` (`patrolbot_interfaces/srv/ChargeRelease`)
- `/patrolbot/motor_enable` (`patrolbot_interfaces/srv/MotorEnable`)

Both require a caller-generated lowercase canonical UUID and return acceptance,
terminal success/code/message, the UUID, charge/motor/E-stop state, elapsed time,
and the process-local hardware `session_generation`. Charge release never sends
velocity or enables motors. `DRIVE` never enables motors; motor enable is a
separate deliberate operation with stationary, released, E-stop-clear,
fault-free, fresh-telemetry preconditions.

## How to run

```bash
ros2 run patrolbot_bridge bridge_node
```

## Dependencies

`rclpy`, `sensor_msgs`, `nav_msgs`, `geometry_msgs`, `diagnostic_msgs`,
`std_msgs`, `tf2_ros`

## Odometry reconnects

A TCP client reconnect advances the hardware control session and invalidates
pending control requests, but preserves the wheel-odometry covariance and
continuity reference. ARIA can keep running with the same origin while the
socket reconnects; reconnecting alone must not reset uncertainty to its floor.

The current SBC protocol carries no odometry epoch identifier. A real SBC/ARIA
restart therefore cannot be reliably distinguished from a link interruption.
Automatic origin-reset detection and recovery remain unimplemented. An origin
jump is subject to the normal elapsed-time continuity check; sufficiently small
jumps or long outages can pass that check, so it is not proof of epoch identity.
Do not use a TCP session number as evidence to reset odometry or localization.
A bridge process restart still creates a fresh accumulator; persistence across
process restarts is outside this fix.

### Scan age on the SBC link

New servers append `LASER_AGE_MS` to navigation frames. `/scan` and optional
unfiltered scans subtract this conservative ARIA scan age plus local queue
wait; `/odom` remains receipt-stamped. Invalid age metadata drops only the scan.
Legacy servers remain readable, with a throttled warning about missing age.
Transport latency is not measured by this extension. See the canonical
[wire protocol](../../../docs/reference/wire-protocol.md).


## LiDAR power service

`/patrolbot/set_lidar_power` (`SetLidarPower`) sends an explicit target and UUID
through the existing SBC socket. `BaseState` reports `lidar_state`,
`lidar_power_supported`, and `lidar_scan_age` in seconds (`-1` unavailable).
Fresh READY scans can be usable even when power control is uncommissioned.
OFF means commanded off; an accepted ON means STARTING until measured fresh
scans arrive. No electrical power readback is claimed.

Power changes require commissioned, fresh scanner state, fresh stationary base
telemetry, no active map/undock/hardware control, and a fresh navigation-idle
readback. The bridge establishes a motion hold and cancels old navigation
before sending power control. Timeout/disconnect retains the hold until an
explicit successful power recovery; cached or late replies cannot release it.
A power transition discards old localization evidence without resetting
odometry or stopping base telemetry. Fresh scans permit a new operator pose;
movement still requires fresh accepted localization and existing re-arm gates.
All nonzero DRIVE, motor-enable, undock and map admission share the scanner
gate. Stop and undock cancellation remain available.

Firmware boot-on, power wiring/readback, scanner serial reconnect and controller
mapping require commissioning and supervised live acceptance. See
`hardware/patrolbot_hw_server/README.md`; never enable the commissioning flag to
work around an unknown physical mapping.
