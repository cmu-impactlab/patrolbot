---
title: Communication Architecture (SBC ↔ Pi)
description: Follow one hardware TCP session, from the capability banner to telemetry, drive requests and recovery.
---

# Communication architecture: SBC ↔ Pi

<a id="communication-architecture-the-sbc-pi-seam"></a>

The Pi's `patrolbot_bridge` opens one TCP connection to `patrolbot_server` on
the SBC, port **7272**. It is the only Pi client the server handles at a time.
Port **7000** is a different connection, local to the SBC, for the controller
relay. The project network layout describes a dedicated Ethernet link between
the computers (`docs/deployment/network-setup.md`); the TCP implementation does
not establish the installed cabling or addressing. Neither port is a dashboard endpoint.

## Why a TCP text protocol (and not a ROS 2 bridge)?

<a id="the-wire-protocol"></a>
<a id="what-the-seam-is-not"></a>

The [two computers](overview.md#design-philosophy) need to agree on a small
set of measurements and commands. The SBC needs no ROS graph and the Pi needs
no ARIA installation for this path. TCP carries ordered bytes; the application
assembles newline-terminated records, including partial lines and multiple lines
per read. The protocol provides no application-level authentication or encryption.
The server accepting a connection is not a check of operator identity.

## One session

```mermaid
sequenceDiagram
    participant P as Pi hardware bridge
    participant S as SBC server
    participant A as ARIA
    P->>S: Connect to TCP 7272
    S-->>P: HELLO · version, features, odometry origin
    loop Sample telemetry iterations
        S->>A: Read latest controller and scanner data
        A-->>S: Pose, velocity, ranges and state
        S-->>P: ODOM and LASER with timing and origin
        opt Every second iteration
            S-->>P: AUX · sonar, battery, flags, dock, laser
        end
    end
    Note over P,S: Requests can interleave with telemetry
    P->>S: DRIVE · requested linear and angular velocity
    S->>A: Apply allowed velocity or stop
    P->>S: Hardware request with ID
    S-->>P: ACK · accepted request
    S-->>P: RESULT · outcome with same ID
```

<a id="6-capability-banner-hello-once-per-session"></a>

The diagram shows an ordinary drive and an accepted control request during a
session. The server advertises protocol version 2 and features such as motor
disable and manual undock. Capability means the peer understands an operation;
it says nothing about whether the base can perform it now.

## Measurement and command paths

<a id="1-navigation-line-odom-laser-20-hz"></a>
<a id="2-auxiliary-line-aux-45-hz"></a>
<a id="3-drive-command-drive-on-demand"></a>
<a id="4-hardware-control-requests-and-replies-deliberate-only"></a>
<a id="5-dock-departure-undock-the-exclusive-motion-operation"></a>

| Path | What crosses the socket | What it establishes |
|---|---|---|
| Navigation → Pi | `ODOM` pose and velocity, `LASER` ranges, acquisition age and `ODOM_EPOCH` | A candidate observation. The bridge checks timing and continuity before [publication](data-flow.md#inbound-sensor-data). |
| Auxiliary → Pi | `AUX` with sonar and age, battery, flags, dock observer and laser state | Separate evidence for each subsystem. Stale sonar need not suppress a valid battery report. |
| Ordinary drive → SBC | `DRIVE` with linear m/s and angular rad/s | An unacknowledged request. Inspect subsequent state and movement rather than counting successful writes. |
| Hardware control ↔ SBC | Named request and ID, `ACK` and `RESULT` | Acceptance and completion are separate. The Pi matches operation, ID and session. The SBC tracks pending and recent completed requests, not a durable transaction log. |
| Exclusive departure ↔ SBC | Undock request, events, cancellation and terminal result | The SBC owns the maneuver. Ordinary drive traffic cannot steer it. A cancellation request is not confirmation of a stop. |

The SBC **sleeps 50 ms** per iteration and schedules `AUX` every second
iteration. That gives nominal upper rates of about 20 and 10 Hz before work and
delays. The Pi's **50 Hz** [transform timer](software-architecture.md#the-tf-tree)
is independent. None of these rates measures when a sensor acquired a sample.

<a id="scalability-considerations"></a>

The server prioritizes replies over replaceable telemetry. The bridge handles
replies in the receive path and gives navigation and auxiliary publishers separate
one-item queues. A newer sample can replace a waiting one, so a slow ROS publisher
need not hold up a command reply. A sequence of received poses is not a complete
history of wheel motion.

## Link loss and recovery { #self-healing-hardened-on-both-ends }

<a id="connection-lifecycle"></a>

- **Ordinary drive goes quiet:** the SBC commands zero after a gap over
  750 ms. This does not prove physical rest. Exclusive undock has its own watchdog.
- **Client disconnects:** the SBC requests a stop and disables motors. The Pi
  invalidates the link and pending work. Loss of a reply leaves the physical
  outcome uncertain.
- **Pi reconnects:** default connect and receive timeouts are 5 s and 3 s,
  with a 3 s retry delay. The bridge starts a new session and discards old
  capabilities and state freshness. A new connection can still have the same
  odometry origin; restarting the SBC server creates a new one. A changed origin
  invalidates old localization and can require a new pose seed. Reconnection
  alone neither enables motors nor resumes a goal.

## Source trail

In the [robot repository](overview.md#source-revisions), compare
`hardware/patrolbot_hw_server/protocol.hpp`, `protocol.cpp` and `patrolbot_server.cpp`
with `ros2_ws/src/patrolbot_bridge/patrolbot_bridge/bridge_node.py`. The Python
modules `control_protocol.py`, `undock_protocol.py`, `odom_epoch.py` and
`epoch_runtime.py` in that directory separate command matching from pose recovery.
