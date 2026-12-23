---
title: Data Flow
description: How the Pi validates measurements, what the dashboard sees and how a remote goal reaches ROS 2.
---

# Data flow

<a id="end-to-end-data-path"></a>

If a laser point is missing from the operator's map, ask three questions. Did
the SBC report a recent range? Did the Pi publish it in a valid frame? Did the
web bridge select it for the current dashboard session? Each step can discard
data independently.

## Inbound sensor data

<a id="inbound-sensor-data-ros-topics"></a>

The [hardware socket](communication-architecture.md) delivers observations to
the Pi. Its receive timestamp, the age reported by a device and the time a
ROS message is published answer different questions.

<a id="the-tf-tree"></a>

| Observation | Bridge decision | ROS output |
|---|---|---|
| ARIA pose and velocities | Check origin, source timing, finite values and plausible displacement and heading. Repeated controller packets cannot make old motion fresh. Estimate covariance as the robot travels. | `/odom` and the [local transform](software-architecture.md#the-tf-tree) |
| Laser ranges | Account for reported acquisition age and local queue delay. Reject invalid measured ages or ages over 500 ms. On the normal scan, nonfinite ranges and values **below 0.10 m** become infinity. | `/scan` in `laser_frame` |
| Sonar | Require sonar data with matching age evidence, no older than 500 ms including local delay. A missing reading does not demonstrate clear space. | `/sonar` point cloud in `base_link` |
| Battery, flags and dock state | Decode auxiliary fields separately. Distinguish voltage and charge indications from interpreted hardware and dock state. | `/battery`, `/diagnostics`, `/patrolbot/base_state` |

A [legacy scan without an age field](../reference/wire-protocol.md#scan-acquisition-age-optional-navigation-extension)
can publish with an arrival timestamp. That does not provide the acquisition
time required for departure freshness.

The laser cutoff is a software filter, not proof of near-field coverage. The
**0.25 m** value in `hardware/patrolbot_hw_server/undock_profile.conf` is a
rear stop threshold for departure. The two settings protect different paths.
The server sends elapsed age rather than assuming both machines share a wall
clock. The Pi can account for its own queue delay, but cannot measure network
transit from that field. The resulting acquisition timestamp is an estimate.

For the conversion code, start in the robot repository at
`ros2_ws/src/patrolbot_bridge/patrolbot_bridge/bridge_node.py`, then follow
`odom_validation.py`, `odom_covariance.py`, `scan_timing.py` and `sonar_timing.py`
in the same directory.

## Robot-to-dashboard communication

The optional **web bridge** is a ROS client on the Pi. It opens an outbound
WebSocket to the dashboard server. The browser has its own connection to that
server. It never holds the SBC socket or joins the Pi's ROS graph.

```mermaid
sequenceDiagram
    participant R as Pi ROS graph
    participant W as Pi web bridge
    participant S as Dashboard server
    participant U as Browser
    W->>S: /ws/robot · device authentication and robot.hello
    S-->>W: server.hello_ack
    U->>S: HTTP session and /ws/ui
    S-->>U: State snapshot
    R-->>W: Selected topics and action status
    W-->>S: Normalized telemetry and heartbeat
    S-->>U: Updates and derived health
    opt Authorized goal with commands enabled
        U->>S: command.request
        S->>W: Validated request with identity
        W->>R: NavigateToPose after local checks
        R-->>W: Acceptance, feedback and result
        W-->>S: Correlated command updates
        S-->>U: Progress and outcome
    end
```

**What the operator sees.** The bridge samples selected streams, including
odometry, scan, pose, path, diagnostics and battery, plus map and base state
when available. It normalizes and rate-limits updates. The server derives
health and events, stores selected history in SQLite and sends the browser
a snapshot followed by updates. This is not a mirror of every ROS topic.
For example, the local collision monitor consumes rear sonar even though
the web bridge has no corresponding `/sonar` subscription.

<a id="outbound-operator-goal-motor-command"></a>
<a id="manual-override-path"></a>

**What the operator can request.** The standard robot profile leaves web
commands off. When enabled, a goal still needs an authorized user, a current
robot session and capability, compatible map context and adequate telemetry.
The server checks these before dispatch; the Pi checks again before requesting
the action. The Nav2 controller, not the browser, generates automatic velocities.
Enabled manual web control instead needs an active operator lease and feeds
`/input/teleop` on the [final mux](software-architecture.md#the-cmd_vel-arbitration-chain).

<a id="data-integrity-and-failure-behavior"></a>

**What a lost connection means.** A server heartbeat cannot certify fresh
odometry. A browser disconnect differs from a lost robot session. If a request
may have reached the robot before a socket failed, reconcile the command ID,
action result and current robot state before assuming failure or repeating it.
See [dashboard integration](../deployment/remote-operation.md) for permissions,
map synchronization, command timeouts, persistence and replay.

## Follow the implementation

The [dashboard repository](overview.md#source-revisions) owns the payloads and
user-facing behavior. The robot repository owns the [Compose integration](execution-flow.md).

| Dashboard path | Responsibility |
|---|---|
| `ros2_ws/src/patrolbot_web_bridge/patrolbot_web_bridge/` | `bridge_node.py` subscriptions and defaults, `ws_client.py` session and queue, `commands.py` ROS requests, `teleop.py` manual input |
| `server/app/websocket/robot_gateway.py`, `server/app/websocket/ui_gateway.py` | Device identity versus browser session and origin |
| `server/app/protocol/messages.py`, `server/app/commands/broker.py`, `server/app/telemetry/hub.py` | Message shapes, dispatch decisions, state and fan-out |
| `frontend/src/websocket/client.ts`, `frontend/src/stores/` | Browser reconnection and presentation of live state and command outcomes |
