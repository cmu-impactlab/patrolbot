---
title: Wire Protocol
description: The complete line grammar of the SBC-to-Pi TCP link — telemetry frames, control requests, undock progress and result frames, and every status code.
---

# Wire Protocol

The SBC and the Pi meet at exactly one TCP socket. This page is the formal reference for what
crosses it. For why the seam exists at all, see
[Communication Architecture](../architecture/communication-architecture.md).
For the distinct controller-side packet protocol see the
[manufacturer guide, Ch. 9, pp. 57–64](hardware-manuals.md#guide).

The key words **MUST**, **MUST NOT**, and **SHOULD** are to be interpreted as described in
[RFC 2119](https://www.rfc-editor.org/rfc/rfc2119).

## Transport

| Property | Value |
|---|---|
| Endpoint | SBC TCP 7272 (bridge parameters `server_ip`, `server_port`) |
| Role | The SBC listens; `patrolbot_bridge` on the Pi connects |
| Encoding | ASCII, newline-terminated lines |
| Field separators | `:` between frame fields, `\|` between telemetry sections, `,` within a section |
| Scheduling | 50 ms sleep per server loop; `AUX` every second iteration. Nominal upper rates about 20/10 Hz before work. |
| Connect timeout | 5.0 s |
| Receive timeout | 3.0 s |
| Reconnect delay | 3.0 s |
| Control timeout | 6.0 s |

The link carries no authentication and no encryption. It **MUST** remain on the dedicated
point-to-point Ethernet segment between the two machines.

Only one bridge client is expected at a time. Opening a second client to the same port
disturbs the session the robot is using, so read-only investigation **MUST NOT** create one.

## Frames from the SBC

### `HELLO` — capability banner

```text
HELLO:PROTOCOL=2:FEATURES=UNDOCK,LIDAR_POWER,MOTOR_DISABLE,MANUAL_UNDOCK_V1,ODOM_SOURCE_TIMING_V1:ODOM_EPOCH=<uuid>
```

Sent when the SBC accepts a new client. `FEATURES` advertises optional capabilities; the
`UNDOCK` token declares that this SBC can execute the hardware undock. Without it the bridge
refuses undock goals outright rather than sending a command the SBC will never answer.

A malformed `HELLO` field is an error. Unknown feature tokens are ignored.

### `ODOM` / `LASER` — navigation telemetry

```text
ODOM:x,y,th,vx,vth|LASER:r1,r2,...,rN,|LASER_AGE_MS:age|ODOM_EPOCH:uuid|ODOM_SOURCE_MS:sip_ms,age_ms
```

| Section | Fields | Units |
|---|---|---|
| `ODOM` | pose `x`, `y`, heading `th`, linear velocity `vx`, angular velocity `vth` | m, m, rad, m/s, rad/s |
| `LASER` | `N` range readings, −90° to +90° | m; the Pi's normal scan declares 0.10–8.0 |

Accepted measurements feed `/odom` and `/scan`. Only the `odom → base_link`
transform has a separate 50 Hz timer, gated on a fresh pose.

A line missing either the `|` separator or either section label is rejected as malformed.

### `AUX` — auxiliary telemetry

```text
AUX:SONAR=x,y;x,y;...|SONAR_AGE_MS=age|BATT=volts,soc,charge_state,temp|FLAGS=flags,fault,stall,motors,estop|DOCK=...|LIDAR=state,supported,scan_age_ms
```

| Section | Fields | Publishes |
|---|---|---|
| `SONAR` | `x,y` pairs separated by `;`; empty for fresh no-echo data | `/sonar` (`sensor_msgs/msg/PointCloud2`, BEST_EFFORT) |
| `SONAR_AGE_MS` | Age of the oldest mapped rear reading, in ms; `-1` if unavailable (with `SONAR` omitted) | Acquisition stamp on `/sonar` |
| `BATT` | volts, state of charge, charge state, temperature | `/battery` (`sensor_msgs/msg/BatteryState`) |
| `FLAGS` | flags, fault, stall, motors enabled, E-stop pressed | `/diagnostics` |
| `DOCK` | 10 fields, see below | `/patrolbot/base_state`; the dock manager derives readiness separately |
| `LIDAR` | State, support flag and scan age (ms) | Base state and bridge readiness checks |

`DOCK` fields, in order:

`state`, `phase`, `phase_name`, `active`, `attempts`, `rear_range_m`, `rear_usable`,
`inhibited`, `inhibit_remaining_ms`, `profile_ok`

`DOCK` is emitted only by protocol 2 servers. Unknown sections are skipped.
The new bridge requires sonar age metadata before publishing a cloud. A legacy
SBC still supplies other telemetry, but Nav2 holds when its sonar source times out.

!!! info "Sections are parsed in isolation"
    The Pi catches individual section errors without discarding the entire
    line. Derived state still has dependencies: dock evidence affects the
    interpretation of battery status. Navigation uses a separate queue.

### `ACK` — request accepted

```text
ACK:<command>:<request_id>:<ACCEPTED|REPLAYED>
```

Exactly four fields. `REPLAYED` means the SBC recognised a repeated `request_id` and did not
perform the operation twice — the controls are idempotent by design.

### `RESULT` — terminal reply

```text
RESULT:<command>:<request_id>:<OK|ERROR>:<code>:<message>:<charge>:<motors>:<estop>
```

Exactly nine fields. `message` uses `_` in place of spaces on the wire. `charge` is an integer
charge state; `motors` and `estop` are `0` or `1`.

### `UNDOCK_EVENT` — phase transition

Twelve fields, one per phase transition during an undock:

`request_id`, `phase`, `phase_name`, `distance_traveled`, `lateral_error`, `heading_error`,
`charge_state`, `motors_enabled`, `minimum_rear_range`, `release_attempts`, `dock_state`

### `UNDOCK_RESULT` — terminal undock frame

Seventeen fields including the verb. Order matters:

```text
UNDOCK_RESULT:id:OK_or_ERROR:code:message:phase:phase_name:distance_m:lateral_m:heading_rad:charge:motors:estop:rear_m:attempts:dock_state:physically_clear
```

`UNDOCK_EVENT` and `UNDOCK_RESULT` use distinct leading verbs rather than overloading `RESULT`,
so a bridge that predates them ignores them instead of logging a parse error on every frame.

## Frames to the SBC

```text
DRIVE:<linear>:<angular>
CHARGE_RELEASE:<request_id>
MOTOR_ENABLE:<request_id>
MOTOR_DISABLE:<request_id>
DOCK_RESET:<request_id>
LIDAR_ON:<request_id>
LIDAR_OFF:<request_id>
UNDOCK:<request_id>:<clearance_m>:<speed_mps>:<timeout_s>:<validation_mode>
MANUAL_UNDOCK:<request_id>:<clearance_m>:<speed_mps>:<timeout_s>:<validation_mode>
UNDOCK_CANCEL:<target_request_id>
```

`DRIVE` carries the final request in m/s and rad/s. Automatic and manual
sources follow [different paths](../safety/safety-chain.md). During exclusive
departure the SBC ignores ordinary `DRIVE`, even zero.

!!! warning "`DRIVE` never enables motors"
    Motor power is a separate, deliberate operation independent of dock,
    localization, motion and LiDAR readiness. Enabling preserves the E-stop;
    controls serialize competing hardware operations and report actual readback.
    Outside exclusive departure, nonzero `DRIVE` with disabled motors requests zero. Enabling never releases
    charging or grants movement authority.

### Request identifiers

Every control request except `DRIVE` carries a caller-generated **canonical lowercase UUID**.
Non-canonical forms are rejected rather than normalized, because an ambiguous identifier
would break replay detection. A retained pending or completed key can yield
`ACK:...:REPLAYED`. The in-memory cache does not guarantee exactly-once
execution after eviction or a server restart.

`UNDOCK_CANCEL` is the exception to the id rule: its payload is the **target** operation's id,
not a new one. The SBC dispatches it outside its request tracker, which keys on command name
and would otherwise call a cancel of a pending `UNDOCK` "busy".

### Undock request bounds

`clearance_m`, `speed_mps`, and `timeout_s` **MUST** be finite and positive. Values are sent as
given: the SBC rejects anything outside its hard caps rather than clamping, so a bad goal
fails rather than silently becoming a different goal. The controller variant
requires 0.53 m, 0.10 m/s, 45 s and validation off. For ordinary `UNDOCK`,
validation mode still permits movement. Its **request** caps are 0.10 m and
0.05 m/s. [Clearance extension](../internals/state-machines.md#interpreting-the-reverse-trace)
uses a different bound.

## Status codes

`UNDOCK_RESULT` codes, mirroring `patrolbot::UndockCode`:

| Code | Name | Meaning |
|---:|---|---|
| 0 | `OK` | Completed |
| 1 | `INVALID_REQUEST` | Malformed or out-of-bounds request |
| 2 | `LINK_UNAVAILABLE` | Link to the base is unusable |
| 3 | `PRECONDITION_FAILED` | A required precondition did not hold |
| 4 | `BUSY` | Another operation is in progress |
| 5 | `TIMEOUT` | Exceeded the requested timeout |
| 6 | `SESSION_CHANGED` | Hardware session generation changed mid-operation |
| 7 | `PROTOCOL_ERROR` | Frame-level violation |
| 8 | `RELEASE_FAILED` | Charge release did not take effect |
| 9 | `MOTOR_STATE_FAILED` | Motors did not reach the required state |
| 10 | `MOTION_FAILED` | Commanded motion did not occur |
| 11 | `SENSOR_BLOCKED` | Rear sensing blocked or unusable |
| 12 | `SAFETY_FAULT` | A safety condition tripped |
| 13 | `CANCELED` | Cancelled by request |
| 14 | `HARDWARE_PROFILE_UNCOMMISSIONED` | Failed normal-mode [profile predicate](limitations.md#undocking-refuses-without-a-commissioned-hardware-profile) |

## State vocabularies

Dock states:

`UNKNOWN`, `DOCKED_CONFIRMED`, `DEPARTING`, `CLEAR_CONFIRMED`, `FAULT_STOPPED`

Undock phases:

`IDLE`, `PREPARING_UNDOCK`, `RELEASING`, `ENABLING_MOTORS`, `BACKING_OUT`,
`VERIFYING_CLEARANCE`, `HANDOFF_READY`, `STOPPING`, `MANUAL_TURN`, `MANUAL_SETTLING`

`DOCK_RESET` can return `FAULT_STOPPED` to `UNKNOWN`. Only `CLEAR_CONFIRMED`
admits ordinary nonzero drive. Neither dock state nor laser readiness is part of
the [motor-enable predicate](../devices/actuators.md#motors-and-enabling).

## Parsing rules

Control replies and undock frames have fixed field counts. Telemetry is
section-based; validate each known section rather than assuming a fixed line
length. Compare `hardware/patrolbot_hw_server/protocol.cpp` with
`ros2_ws/src/patrolbot_bridge/patrolbot_bridge/control_protocol.py` and
`undock_protocol.py` in the same package.

An unknown leading verb returns "not mine" rather than raising, which is what lets old and new
halves of the system share a link without one spamming parse errors about the other's frames.

<!-- SPDX-License-Identifier: Apache-2.0 -->

### Scan acquisition age (optional navigation extension)

Navigation frames may append `|LASER_AGE_MS:<milliseconds>` after `LASER:`.
The SBC sends the oldest ARIA reading age across the complete scan, measured
while holding the laser lock. Every beam must be present and have age 0–500 ms;
otherwise it sends no ranges and age `-1`. Using the oldest reading also covers
ARIA's alternating deinterlaced acquisition timestamps.

The bridge subtracts this age and its measured local receive-queue delay from
its ROS clock. SBC/Pi wall clocks need not agree. Transport/send-buffer delay
and the individual beam acquisition offsets remain unmeasured: this corrects
known age, not an exact synchronized acquisition timestamp. Malformed,
duplicate, negative, or over-limit metadata suppresses scan publication while
odometry continues. Missing metadata is legacy-compatible with a throttled
warning; it is not acquisition-time acceptance. Empty laser payloads remain
silent. Existing bridges ignore the added section.

### Explicit odometry origin identity

The server obtains one canonical UUID from Linux
`/proc/sys/kernel/random/uuid` before creating its `ArRobot`. It refuses startup
if that identity is unavailable. It repeats `ODOM_EPOCH=<uuid>` in every HELLO
and `|ODOM_EPOCH:<uuid>` after laser-age metadata in every navigation frame.
TCP client reconnects retain the UUID; a server process restart creates a new
one. This is an origin identifier, not a timestamp, TCP session generation or
physical-position correction. The current server exits on base disconnection
and has no in-process pose reset; any future reset or base reconnect must also
rotate the identity.

The HELLO decoder rejects malformed/duplicate identities and represents a
legacy missing identity as unknown. This wire change alone does not reset
covariance or make localization safe after an origin change. The
runtime below adds recovery gating; deployment still requires exact-image and
real-system acceptance.

The ROS-free `EpochRecovery` contract orders origin recovery as: accepted
origin, successful AMCL lifecycle reset, valid operator seed, then a newer
AMCL result. Its token includes a bridge-instance UUID and recovery generation
so a bridge restart or origin change invalidates in-flight acknowledgements.
ROS clock regression also invalidates recovery. Receipt order alone cannot
accept an old queued seed/result; source stamps must follow the relevant
barrier. Origin association does not waive existing covariance/freshness gates.
The runtime coordinator and consumers below implement these gates; the pure
contract itself never publishes a seed or releases navigation.

### Motor odometry sample timing (optional protocol-2 capability)

`ODOM_SOURCE_TIMING_V1` in HELLO requires one
`|ODOM_SOURCE_MS:<sip_ms>,<age_ms>` section per navigation frame. Both fields
are unsigned decimal milliseconds (1–16 digits, no leading zeroes except
`0`). `sip_ms` is ARIA's monotonic receive timestamp for the applied motor
SIP (`0x32`/`0x33`), adjusted by ARIA's configured kinematics delay. `age_ms`
is the elapsed time from that timestamp to SBC frame assembly. If the stamp
is unconfirmed, non-monotonic-clock-based or in the future, the SBC sends
`-1,-1` and the bridge rejects the navigation frame. This is not a controller
hardware clock or a synchronized SBC/Pi wall timestamp.

An already-accepted stamp with identical odometry does not refresh pose,
covariance, history or `/odom`; eligible scans on that frame can still publish
while the accepted pose is fresh. An identical pose with a new stamp is not a
duplicate. Conflicting payloads for the same stamp, regressed source/assembly
time and expired acquisition-plus-queue age fail closed. Continuity uses the
smaller of elapsed SIP time and elapsed Pi receipt time from the last distinct
accepted sample, with the existing one-period margin and unchanged speed
limits. Pose freshness discounts reported source age; TCP transit/short-write
delay is not measured, and ROS message timestamps remain on the existing
receipt-time path.

Timing mode stays fixed across TCP reconnects for the same `ODOM_EPOCH`.
Missing or malformed timing on an advertised stream never falls back to
receipt-time validation. An older SBC with an explicit epoch but without the
capability keeps receipt-time behavior; older bridges ignore the extension.

### Runtime recovery

The bridge now associates every queued navigation and auxiliary frame with its
TCP generation and serializes origin checks with pose/TF/publication. An
explicit origin change resets covariance/continuity once; reconnecting to the
same origin preserves both. Unknown/mismatched origins withdraw pose and close
the transport, invoking the SBC's existing stop/disable-on-client-loss path.

`BaseState` carries `odom_epoch`, its generation/validity, a recovery-required
flag, a recovery stage and `localization_seed_stamp_ns`. Physical hardware flags
remain separate. Ordinary autonomous velocity requires recovered localization.
Fresh manual evidence can permit a separate path. Power requests and departure
have their own guards; AMCL freshness alone is not a managed undock requirement.
See the [authorization matrix](../safety/safety-chain.md#command-by-state).

The coordinator first waits for the localization lifecycle manager to report
startup complete, avoiding concurrent lifecycle transitions. AMCL is then
deactivated, cleaned up and configured with `set_initial_pose=false`
and `always_reset_initial_pose=true`, then activated. Only after this sequence
may new-origin odometry/TF/scan flow for localization. The coordinator never
publishes a seed. The first new-origin odometry transform must exist before a
seed can be admitted. A valid operator seed must be acknowledged by patched AMCL
on `/amcl/accepted_initial_pose` with its original stamp after TF lookup and
particle initialization succeed. A matching acknowledgement and newer AMCL
result establish origin association, without waiving covariance/freshness
limits. Before restoring ordinary navigation, the navigation lifecycle manager must
successfully pause and resume, terminating prior navigation execution. A
failure or unresolved lifecycle request keeps recovery held.

The BaseState schema and AMCL acknowledgement require a coordinated rebuild of
all interface consumers, including the web bridge. Verify installed interface
and patch versions separately from the source comparison.
