---
title: Remote operation and dashboard integration
description: Trace dashboard sessions, command authorization, telemetry, map selection, recording and recovery.
---

# Remote operation and dashboard integration { #remote-operation }

**A connected dashboard can display a cached map while the base is offline.**
Check the browser connection, robot session, measurement ages and command
owner separately. Start with the [data flow](../architecture/data-flow.md#robot-to-dashboard-communication)
for a single request across the two repositories.

## Supported observation path

For local development, start with [simulated telemetry](../getting-started/quickstart.md).
For deployment, see [dashboard host and Pi web bridge](robot-deployment.md#dashboard-host-and-pi-web-bridge)
and [connection diagnostics](../development/debugging.md#dashboard-and-authentication).

In an authorized SSH session on the Pi, use the
[status and bounded log checks](../development/debugging.md#pi-5-status-and-logs).

The robot's `docker/docker-compose.yml` sets
`ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`. The optional web bridge joins
the Pi's ROS graph. It does not open a second connection to the SBC.

## Remote access

```mermaid
flowchart LR
    subgraph PI["Pi host namespace"]
        CORE["bringup + bridge + navigation"]
        CORE <-->|"local DDS"| APP["Optional web bridge"]
        APP -->|"reset request and status"| HOST["Host supervisor"]
    end
    subgraph SERVICE["Dashboard deployment"]
        PROXY["HTTPS and WebSocket proxy"] <--> API["API, hub and command broker"]
        API <--> DB[("SQLite")]
    end
    APP <-->|"/ws/robot"| PROXY
    LAP["Browser"] <-->|"HTTP and /ws/ui"| PROXY
    OPS["Developer terminal"] -->|"SSH observation"| CORE
```

The robot owns the Compose profile, image selection, ROS environment, host
socket and mounted source path. The [dashboard repository](https://github.com/cmu-impactlab/patrolbot-dashboard/tree/ed352b20bdab79df5bdc095cc06a5177bf59b201)
owns the mounted `ros2_ws/src/patrolbot_web_bridge/patrolbot_web_bridge/`
package, `server/app/` and `frontend/src/`. File names below refer to those
three roots unless otherwise indicated.

| Role | Startup evidence | What to check when missing |
|---|---|---|
| Pi web bridge | `web-bridge` profile, `bridge_node.py`, URL and device credential, installed custom types | Distinct from the hardware bridge. Check source mount, effective arguments, reset group and socket directory. Its Compose health check is disabled. |
| Dashboard service | `infrastructure/docker-compose.production.yml` places nginx in front of the server and mounts persistent data. `main.py` validates settings, opens SQLite, starts the hub and loads map data. | `/api/health` tests the service. It does not test ROS connectivity. |
| Browser | `App.tsx`, `api/queries.ts`, `websocket/useTelemetrySocket.ts` and `stores/` | Check identity, selected map, latest snapshot, channel ages and command ID before relying on a widget. |

## Identity and permissions

`settings.py` defaults to **development** with a seeded local administrator.
Production configuration requires OIDC, an HTTPS callback, identity-provider
settings, a sign-in domain or allowlist, allowed browser origins and non-default
robot and session secrets. The browser uses the login/callback flow and a
session cookie. The robot authenticates independently with a bearer credential.
Never infer operator privileges from a successful device handshake.

| Principal | Relevant interfaces and restrictions |
|---|---|
| Signed-in observer | Read `/api/config`, `/api/snapshot`, maps, events, battery history, recordings and tuning. Manage personal layouts. OIDC users start here unless granted another role. |
| Operator | Also request robot commands and start or stop the shared recording. Robot capability, ownership and live gates still apply. |
| Administrator | Also inspect `/api/commands` and delete recordings. No runtime tuning writes. |
| Robot session | `/ws/robot` carries telemetry, supported commands, replies and separate tuning messages. It does not represent a browser login. |

`websocket/ui_gateway.py` checks origin and session for `/ws/ui`.
`commands/broker.py` rechecks current identity and authority before forwarding.
A socket previously verified for command access can still end input via
`stop`, `motor_disable` or `teleop_stop` after role loss or expiry. This
exception does **not** include reset or fresh movement. The usual per-operator
rate budget (30 requests/minute) and single-user lease exclude those three
commands **and** `software_reset`. Reset still needs current authorization.
An operator taking over another user's lease must request takeover explicitly;
the general lease alone does not grant a second tab a teleop session.

## Sessions and telemetry

`protocol/envelope.py` and `protocol/messages.py` define version 1 frames:
`version`, `type`, `robot_id`, `sequence`, `timestamp`, `data`. This is a
different protocol from [SBC TCP](../reference/wire-protocol.md).

1. The web bridge opens `/ws/robot` and sends `robot.hello`. The server checks
   the first frame and replies `server.hello_ack` with `want_map`. Later robot
   frames must match the bound robot ID and increase in sequence. A later
   hello on that socket updates capabilities.
2. A new socket for the same robot replaces the old session. `telemetry/hub.py`
   increments its generation, retires the old socket, revokes teleop, clears
   measured motion and resets capabilities. Other cached channels can survive.
   Old handlers cannot update the replacement session. Check their timestamps.
3. The browser receives `server.snapshot` then updates. The hub derives
   `state.connection`, `state.robot_status`, `state.system_health`, capabilities
   and events. Browser connection loss ends manual input and pick mode. The
   client retries with backoff and jitter, clears overrides on open and
   invalidates the map query when the robot returns online.

| Evidence | Source default | Interpretation |
|---|---|---|
| Server connection | With a socket, heartbeat age below 3 s is online; 3 to under 10 s stale; at least 10 s offline. No socket is offline. | Recent robot traffic does not prove fresh hardware readings. |
| `telemetry.pose`, `telemetry.motion` | 0.1 s throttle intervals; motion age limit 1 s | Map estimate versus measured odometry twist. Missing motion is not zero. |
| `telemetry.lidar`, `telemetry.path` | 0.2 s and 0.5 s intervals; up to 360 and 200 points respectively | Sampled display data. No rear sonar stream. Goal-aware path lookup needs the [patched interface](../ros2/services.md#navigation-and-map-services). |
| Battery, base state, diagnostics, resources | Slow timer 1 s | `normalizers.py` and the bridge interpret charge status; compare the 4 s settling setting and 27.5 V threshold with raw state. The server's voltage-trend estimates are not calibrated remaining life. |
| Command evidence | `commands/gates.py` distinguishes 2 s reported telemetry age from 3 s server receipt age | Only gates that use these limits benefit from them. In particular, [motor enable](../devices/actuators.md) does not use every movement check. |

These intervals are scheduling and filtering settings, not delivery promises.
When comparing logs, separate the web session generation, hardware
`BaseState.session_generation`, odometry epoch and per-socket sequence.

## Map synchronization

`subscribe_map` defaults off on the Pi. A `map` capability or `want_map`
request does not ensure an occupancy grid will arrive. The production server
uses a local catalog and Floor 2 fallback. `/api/maps` returns metadata;
`/api/maps/{map_id}` returns the selected grid. `/api/map` looks up the
reported active ID, then tries streamed data and finally the static fallback.
If none exists it returns 404. **Displaying a fallback does not activate it.**

Compare the [catalog geometry](../internals/state-machines.md#localize-on-a-map)
and revision with the robot. For these zero-yaw maps, a cell offset from
the grid origin scales by metres per cell. In `widgets/LiveMapWidget/transform.ts`,
`screenX = panX + x × zoom` and `screenY = panY − y × zoom` convert world
metres to canvas pixels. The bridge mirrors scan angles by default for the
inverted scanner. The browser does not resolve the ROS TF tree. Check map
context, origin and scan orientation before diagnosing a localization jump.

Browsing changes the view. A spatial **command** needs `map_context_v1`,
catalog ID, matching content revision and a valid goal. A numeric streamed
`map_version` is not a content revision. `set_initial_pose` invokes
`LocalizeOnMap`, not a direct browser publication on `/initialpose`. The web
bridge reduces the result to a command outcome. After failure, read back
active ID, revision and localization separately. Automatic dock seeding
(`auto_dock_pose_on_charge`) defaults off.

## Command boundary

- Observe existing logs and connections. Never open a second TCP 7272 client.
- A navigation goal, initial pose, hardware-control service, or velocity is an
  explicit robot command even when sent through a dashboard.
- Velocity publication requires the operator to be told the exact topic,
  magnitude, direction, duration/distance, safety bounds, and stop conditions,
  followed by explicit approval.

`WEB_BRIDGE_ENABLE_COMMANDS` and `WEB_BRIDGE_ENABLE_RESET` default off.
The web bridge refreshes advertised capabilities every 2 s. Service discovery
can change which controls appear without a browser reload. Check the adapter
as well as the flag:

| Browser request | Pi path and extra evidence |
|---|---|
| `navigate_to_pose`, `set_initial_pose`, `stop` | `commands.py` tracks pending and active goals. A one-request navigation override can waive confidence, not stale position, origin recovery, hardware checks or missing transforms. [Stop can precede acceptance](../internals/state-machines.md#navigate-and-stop). |
| `undock` | Requires the managed action server. The bridge supplies dock ID, distance, speed and validation mode. No automatic `dock` command. |
| `charge_release`, `motor_enable`, `motor_disable`, `dock_reset`, `set_lidar_power` | Individually advertised when respective clients report readiness. Apply the [command-by-state matrix](../safety/safety-chain.md#command-by-state). |
| `teleop_start`, `teleop.velocity`, `teleop_stop` | `web_teleop_v1` requires the teleop adapter. Only fresh, sequenced input from the bound session can maintain intent. |
| `software_reset` | **Either** commands enabled **or** reset enabled can construct the reset client when a socket path is provided. Advertisement also requires supervisor availability. The reset flag alone is not a veto. |
| Tuning inspection | `robot_tuning_read_v1` can be present with command mode off. Uses HTTP and a separate robot RPC. |

### Follow one command

```mermaid
sequenceDiagram
    participant U as Browser
    participant S as Broker
    participant D as Command audit
    participant W as Pi web bridge
    participant R as Robot owner
    U->>S: command.request with ID A
    alt Invalid role, lease, context or evidence
        S->>D: Record identifiable rejection
        S-->>U: Rejection and reason
    else Admitted
        S->>D: Store A and operator identity
        S->>S: Recheck authority and bound socket
        S->>W: Forward A with operator authorization
        W->>R: Request after local validation
        W-->>S: command.ack for A
        opt Feedback available
            W-->>S: command.progress for A
        end
        alt Result delivered
            R-->>W: Correlated response
            W-->>S: command.result for A
            S->>D: Complete A
            S-->>U: Report outcome
        else Delivery uncertain
            S-->>U: Report uncertainty when connected
            Note over S,R: The operation may already have changed the robot
        end
    end
```

The sequence illustrates a successful local dispatch. The bridge can also
reject it. ACK timing depends on the adapter. For hardware services and map
localization the web bridge forwards `command_id` as `request_id`. Navigation
has a separate ROS goal UUID; managed undock adds [child and wire IDs](../ros2/actions.md#patrolbot-undock).
Match the ID before interpreting `accepted`, progress or a terminal outcome.

The broker defaults to **5 s for ACK** and **120 s for ordinary results**.
`navigate_to_pose` has no broker result timer. A refusal before publication
differs from a timeout after transmission began. A timeout can leave a
movement owner unresolved, even with a timeout in the audit. Check for a
late result, active goal, changed power state or displacement. Neither a
browser disconnect nor an accepted cancellation proves rest.

For manual input, `components/ManualDrive.tsx` uses pointer input or focused keyboard
controls. Release, blur or hiding the page clears intent. The server and Pi
apply separate checks to the lease, sequence, policy, context and deadman.
The latest velocity is not a replayable command queue. Silence for 300 ms
ends active input; reacquisition needs a new start. The local gamepad outranks
web velocity at the [final mux](../safety/safety-chain.md#arbitration-and-obstacle-handling).

### Reset and readback

**Software reset** ends manual input and invalidates queued pre-reset intent.
`system_reset.py` submits the command UUID to the separately installed robot
[`docker/system-reset/supervisor.py`](https://github.com/cmu-impactlab/patrolbot/blob/f0ab9ee72b3a341d11c8343b275c774dd23a0a4d/docker/system-reset/supervisor.py).
Its own SQLite store returns existing IDs and rejects overlapping jobs. It
attempts to stop the core Pi containers, restart the SBC service, restart
the Pi core and restart the web bridge. Later steps can run after an earlier
failure. Errors or interrupted jobs can leave `uncertain`, reported as a
timeout. Reconcile the stored job and fresh robot evidence. Success covers
restart operations, not robot readiness, physical stop or dock fault clearance.

**Tuning** uses authenticated GET `/api/robots/{robot_id}/tuning` or its
`/jobs/{job_id}` suffix. `tuning/broker.py` checks online state, capability
and capacity (eight pending by default), then binds `tuning.request` to a
request UUID, socket and generation. The Pi calls `/patrolbot/tuning` and
returns `tuning.response`. Replacement or timeout (default reply wait 5 s)
invalidates the read. Browser tuning frames on `/ws/ui` are refused. A saved
job is historical; compare [startup and observed values](../reference/configuration.md#startup-versus-readback).

## Queues and loss

| Boundary | Bound | Saturation behavior |
|---|---:|---|
| Pi `bridge_node.py` inbound command deque | 16 entries, nominal 25 ms drain timer | Append to a full deque can evict the oldest command, including a stop. The enqueue path has no per-eviction reply. Check missing ACKs. |
| Pi `ws_client.py` outbound | 256 frames | Evict ordinary telemetry first. Protect hello, map, tuning response and command replies. If another protected frame cannot fit, disable transport and require supervised recovery. |
| Hub → one browser | 64 frames | Protect snapshot, state, events, map and command updates. If no disposable frame remains, close that client with 1013 and rebuild from a snapshot. |
| `database/writer.py` | 256 submissions per default writer | Count dropped submissions and failed writes independently. A live update need not exist in storage. |

Normal reconnect discards obsolete measurements. Command replies can remain
queued for delivery, unlike old telemetry or tuning responses. A protected
queue is not a durable delivery guarantee.

## Persistence, recording and replay

`database/repo.py` defines the server's SQLite tables. Production uses
`PATROLBOT_DATABASE_PATH` on the data volume. Database URL settings are
rejected. This database is separate from robot map selection, tuning state
and the host reset store.

| Tables | Purpose and limits |
|---|---|
| `users`, `layouts` | User identity and saved UI arrangements. A stored identity is not current command authority. |
| `events`, `battery_samples` | Derived events and battery history. Default global retention is 5,000 events and seven days respectively, pruned on later inserts. |
| `command_audit` | Unique command ID, robot, user, source, request and completion times, goal, outcome and rejection detail. Session generation comes from base state when available. Malformed frames without a usable ID may be dropped. |
| `robot_state` | Last-known pose saved on offline transition. Not a fresh localization seed. |
| `recordings`, `recording_samples` | Recording ID, selected channels, status, count and stop reason; timestamped samples by kind. |

```mermaid
flowchart LR
    H["Hub updates"] --> B["Live browser"]
    H --> F{"Recording and channel due?"}
    F -->|Yes| Q["Bounded writer"]
    Q -->|Stored| S[("SQLite samples")]
    Q -->|Dropped or failed| L["Record loss on close"]
    S --> V["Replay detail"]
    S --> E["CSV or ZIP export"]
```

1. **Capture.** An operator starts one shared recording via
   `/api/recordings/start`. `recordings/recorder.py` defaults to pose, battery
   and events. Minimum intervals are 0.5 s for pose, 1 s for lidar, path and
   base state, 5 s for diagnostics and battery. Events have no sample interval.
   Video is reserved, not recorded.
2. **Close.** `/api/recordings/stop` or the 100,000 accepted-sample cap
   closes intake before draining writes. Check stored count and `stop_reason`
   for `queue_full`, `write_error` or `sample_limit_with_loss`. A failed
   finalization can leave an open row. Startup recovery closes unfinished
   recordings with `restart`; it cannot reconstruct dropped data.
3. **Inspect.** `/api/recordings/{recording_id}` returns at most the first
   20,000 samples for the requested channels. Inspect `channels_returned`,
   `available_sample_count` and `truncated`. `stores/replayStore.ts`
   uses pose, battery and events; `LiveMapWidget/ReplayMap.tsx` matches map ID
   and revision. Playback interpolation is not measured motion or live control.
   `/export.csv` and `/export.zip` beneath that ID have a separate 512 MiB
   export bound. CSV can end with a truncation comment; an oversized ZIP
   request can fail. Check the archive manifest before analysis.

## Verification boundary

The dashboard mock's `mock-robot/mock_robot/client.py` simulates a known
origin, automatic low-battery return and a straight 1.2 m departure at
0.15 m/s. It advertises no operator dock-in command. Its behavior cannot
validate the robot's 0.53 m reverse, turn, hardware interlocks, AMCL or
stopping distance.

Use the pinned [server tests](https://github.com/cmu-impactlab/patrolbot-dashboard/tree/ed352b20bdab79df5bdc095cc06a5177bf59b201/server/tests)
(`test_gateways.py`, `test_command_publication.py`, `test_browser_backpressure.py`,
`test_recorder_lifecycle.py`) and [web bridge tests](https://github.com/cmu-impactlab/patrolbot-dashboard/tree/ed352b20bdab79df5bdc095cc06a5177bf59b201/ros2_ws/src/patrolbot_web_bridge/test)
(`test_pending_navigation_stop.py`, `test_uncertainty.py`, `test_system_reset.py`)
to locate failure cases. Browser checks include `websocket/useTelemetrySocket.teleop.test.tsx`
and `widgets/LiveMapWidget/transform.test.ts`. Actual provider roles, conflicting
tabs, queue saturation, storage recovery, map alignment and interruption under
load still require verification on the installed pair.
