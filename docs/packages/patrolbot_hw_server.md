---
title: patrolbot_hw_server (SBC)
description: The SBC's standalone C++ ARIA server — the hardware data source that streams telemetry to the Pi over TCP.
---

# patrolbot_hw_server (SBC)

The SBC hardware service runs `patrolbot_server`, a C++ program that speaks ARIA to the
hardware and a plain-text protocol to the Pi. It is **not a ROS package** — just a `Makefile`
project linked against ARIA.
Consult the [ARIA reference and installation notes](../reference/hardware-manuals.md#aria)
for library conventions and the [guide, Ch. 9](../reference/hardware-manuals.md#guide)
for the controller protocol.

The [source baseline](../architecture/overview.md#source-revisions) describes
the server implementation. Installed binaries and the active profile need independent verification.

| | |
|---|---|
| **Target** | **SBC**; one Pi hardware client on TCP 7272 |
| **Build** | `Makefile` (`g++ -I/usr/local/Aria/include -lAria -lArNetworking -lpthread`) |
| **Binary** | `patrolbot_server` |
| **Source** | `hardware/patrolbot_hw_server/` in the robot repository |
| **Runs ROS 2?** | **No** |

## Purpose

Be the robot's hardware data source. Connect ARIA to the Pioneer base and the SICK laser, enable
sonar, retain the existing motor state at startup, stream telemetry to the
Pi, and accept drive and bounded hardware-control requests back. Nothing on the SBC participates
in navigation — that all lives on the Pi.

## Interfaces

This program's "public interface" is the [TCP wire
protocol](../reference/wire-protocol.md), not ROS:

| Direction | Line | Rate |
|---|---|---|
| SBC → Pi | `ODOM`, `LASER`, age and origin | once per loop, nominal maximum about 20 Hz |
| SBC → Pi | `AUX` sonar, battery, flags, dock and laser state | every second iteration, nominal maximum about 10 Hz |
| SBC → Pi | Protocol 2 `HELLO` with features and origin | once, on accept |
| Pi → SBC | `DRIVE:linear:angular` | on demand |
| Pi → SBC | Charge release, motor enable/disable, dock reset, scanner power | correlated control requests |
| Pi → SBC | `UNDOCK:uuid:clearance:speed:timeout:validation` | the exclusive dock-departure operation |
| Pi → SBC | `MANUAL_UNDOCK` with the fixed controller profile | SBC-owned reverse and turn |
| Pi → SBC | `UNDOCK_CANCEL:target_uuid` | names the operation being cancelled |
| SBC → Pi | `ACK:...` / `RESULT:...` | correlated control response |
| SBC → Pi | `UNDOCK_EVENT:...` / `UNDOCK_RESULT:...` | undock progress and terminal frame |

## Dock departure

The SBC owns physical separation from the charger outright: charger release, motor enable,
reverse velocity, encoder displacement, charge-state recovery, stall detection, rear sonar and
bumper safety, and the completion decision. While an `UNDOCK` runs, ordinary `DRIVE` is refused
including zero. A new motor disable can interrupt the operation. Cancellation,
physical stop inputs and the independent watchdog remain relevant.

The machine lives in `undock.cpp`/`undock.hpp`, which include **no ARIA headers and perform no
I/O** — every decision is a pure function of an explicit hardware snapshot, so the whole thing is
unit-testable off the robot. `patrolbot_server.cpp` is the only translation unit that maps
`ArRobot` onto those structures and applies the resulting effects.

Check `undock_profile.conf` alongside the installed binary. The
[profile predicate](../reference/limitations.md#undocking-refuses-without-a-commissioned-hardware-profile)
checks flags and mappings, not the underlying measurements. See the
[dock observer and departure traces](../internals/state-machines.md#charging-and-the-dock-observer).

## Commissioning probe

`patrolbot_commission_probe` (built with `make probe`) can collect evidence for the profile.

**Even the default mode enables sonar.** The
[probe](https://github.com/cmu-impactlab/patrolbot/blob/f0ab9ee72b3a341d11c8343b275c774dd23a0a4d/hardware/patrolbot_hw_server/patrolbot_commission_probe.cpp)
opens a controller connection and records sonar geometry, range and age for
transducer identification. The default mode does not request velocity, change
motor enable or send a charge command. It is not a passive log reader.

`--allow-single-charge-release` is an **active** mode. It can issue at most one
µARCS `CHARGE 0` after a logged baseline, and only when reported motion is stably zero, the motors
are already disabled, the confirmation token is supplied, and no production server is running.
There is no motor-enable and no motion path in any mode, and `CHARGE 1` is never sent.

!!! danger "Single-owner hardware connection"
    The probe requires exclusive controller access and refuses a detected
    server or occupied port. It belongs to separately supervised commissioning
    with a stationary base and motors disabled. For diagnostics use the
    [existing startup logs](#read-only-base-motion-inventory); do not
    interrupt the hardware service to collect routine evidence.

Units are converted from ARIA's mm/deg to m/rad **before** sending.

## Internal architecture

```mermaid
flowchart TB
    subgraph SBC["SBC"]
        SOCAT["socat (boot service)\n/dev/ttyS0 → TCP:7000"]
        SERVER["patrolbot_server"]
        BASE["Pioneer base"]
        LASER["SICK LMS-200\n/dev/ttyS2"]
        BASE -- "serial" --> SOCAT
        SOCAT -- "TCP:7000" --> SERVER
        LASER -- "ARIA direct" --> SERVER
    end
    SERVER <-->|"TCP :7272"| PI["Pi bridge"]
```

- **ARIA connections:** `ArRobotConnector` to the base (routed through the socat TCP bridge with
  `-rh 127.0.0.1 -rrtp 7000`), `ArLaserConnector` to the SICK on `/dev/ttyS2`. Sonar is enabled and
  motor enable is neither requested nor forcibly cleared at startup.
- **Telemetry build:** navigation and auxiliary lines share the socket but have
  separate Pi publication queues. Check [timing and loss](../architecture/communication-architecture.md).
- **Server loop:** single-client. An outer `while (robot.isRunning())` loop wraps `accept()`, so
  the server re-accepts automatically after each Pi disconnect.
- **Send stalls:** the [server loop](https://github.com/cmu-impactlab/patrolbot/blob/f0ab9ee72b3a341d11c8343b275c774dd23a0a4d/hardware/patrolbot_hw_server/patrolbot_server.cpp)
  drops the session after 300 consecutive retryable send failures (`EAGAIN`,
  `EWOULDBLOCK` or `EINTR`). Progress resets the count. With a 50 ms loop
  sleep this is roughly 15 s plus processing, not a deadline. TCP keepalive
  and `TCP_USER_TIMEOUT` (5 s) are independent of this counter.
- **Command watchdog:** an ordinary `DRIVE` gap over 750 ms triggers zero.
  Exclusive departure has its own lease. Disconnect requests zero and motor disable.
- **Motor policy:** `DRIVE` never enables motors. See the [power predicate](../devices/actuators.md)
  and [motion matrix](../safety/safety-chain.md). Exclusive departure has its own enable phase.
- **Charge release:** when charging, `CHARGE_RELEASE` disables motors if needed,
  requests µARCS command 68/argument 0 and checks for stable charge state zero.
  An already released base with motors disabled can succeed without another
  controller command. Replay requires an entry still in the server cache.
- **Stale laser handling:** stale cached SICK readings are not streamed as live data. When the laser
  is disconnected or stale, the server emits an empty `LASER:` field so the Pi safety path detects
  sensor loss.
- **Diagnostics:** the `FLAGS` section includes motors-enabled and e-stop state; a latched hardware
  e-stop cannot be overridden in software.

## Why the serial bridge (`socat`)?

In the documented host layout, the relay owns the serial device and the
server connects to its local TCP listener. A listener on 7000 does not prove
that ARIA is receiving controller packets. See [startup dependencies](../architecture/execution-flow.md).

## Deployment

The repository supplies `patrolbot-server.service`. Host network setup,
relay service and user-service startup without a login are independent
installation checks.

### Read-only base motion inventory

After a normal server start, read the existing logs on the SBC:

```bash
journalctl -b _SYSTEMD_USER_UNIT=patrolbot-server.service --no-pager \
  | grep -E 'uARCS MOTION CONFIG:|ARIA MOTION LIMITS:'
```

`uARCS MOTION CONFIG` reports the firmware version and the controller-reported
speed, acceleration, and deceleration fields cached during connection.
`ARIA MOTION LIMITS` reports ARIA's effective host-side settings at startup.
Neither line changes or measures motion. The firmware ceiling is not a rated
operating speed or evidence of braking performance. If the packet was missing,
the server reports the inventory unavailable; do not substitute model defaults
for missing evidence. Do not restart the service or connect a second client
merely to obtain this log.

## Building the server { #building-on-the-sbc }

Run the [portable tests](../development/testing.md#sbc-server-tests),
then use the [target-compatible build](../getting-started/building.md#sbc-server)
and confirm the linked ARIA version.

Do not execute a candidate beside the live server: port 7272 and the ARIA/socat path are
single-owner resources. For a supervised update, preserve the [rollback set](../deployment/updates.md),
replace the verified binary atomically while stopped and check the
[service prerequisites](../deployment/robot-deployment.md#sbc-services).

## Where to read more

- The protocol in full: [Wire Protocol](../reference/wire-protocol.md).
- The Pi end: [`patrolbot_bridge`](patrolbot_bridge.md).
- What the SBC half cannot do: [Limitations](../reference/limitations.md).
