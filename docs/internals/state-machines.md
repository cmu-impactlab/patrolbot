---
title: State machines and execution traces
description: Trace localization, navigation, operator takeover and charger departure across process boundaries.
---

<a id="state-machines"></a>

# State machines and execution traces

When a request fails, identify **what changed before the failure**. A new map
can be active without a trusted pose. The robot can be clear of its charger
without completing a turn. A canceled goal can still have a pending response.
Start with the [architecture](../architecture/overview.md) and use the
[authorization matrix](../safety/safety-chain.md) for admission decisions.

## Localize on a map

The map server publishes an occupancy grid. Its YAML and image define the
origin, resolution and interpretation of cells. A `map` frame name alone cannot
distinguish two floors. Compare `map_id` and content revision before comparing
positions. The robot catalog is `ros2_ws/src/patrolbot_navigation/maps/catalog.json`.

| Catalog ID | YAML | Pixels | m/cell | Origin (x m, y m, yaw rad) |
|---|---|---|---:|---|
| `cmuq-floor1` | `cmuq_1st_floor.yaml` | 4235 × 3289 | 0.05 | (0, 0, 0) |
| `cmuq-floor2` (default) | `second_map.yaml` | 3192 × 2205 | 0.075 | (−1, −1, 0) |

Selecting a floor for viewing is local to the browser. **Set location** requests
`/patrolbot/localize_on_map`. The web bridge supplies the requested revision,
pose, authorization and request ID. On the Pi, `map_transaction.py` owns the
ordered stages and `map_runtime.py` performs the ROS calls.

```mermaid
sequenceDiagram
    participant C as Authorized client
    participant B as Robot bridge
    participant M as Map server
    participant A as AMCL
    participant N as Navigation
    C->>B: LocalizeOnMap with ID, revision and pose
    B->>N: Hold ordinary motion and pause navigation
    B->>A: Reset localization lifecycle
    B->>M: Load map and request readback
    M-->>B: Loaded grid
    B->>A: Check consumption and transform readiness
    B->>B: Retain verified selection and wait for local TF
    B->>A: One stamped initial pose
    A-->>B: Accepted seed and newer pose after a scan
    alt Estimate passes checks
        B->>N: Refresh and verify costmaps and resume
        B-->>C: Active map and localized result
    else Timeout, rejection or cancellation
        B-->>C: Report known active context and failure
        Note over B,N: Motion can remain held on the new map
    end
```

The sequence shows an admitted request. A reused ID, unknown revision, stale
or moving base, invalid origin, unavailable laser or conflicting owner can
prevent admission. Approval of a request is not approval of its pose. After
loading, the bridge checks map readback and AMCL consumption, persists the
selection, waits for TF, seeds once and checks the estimate before accepting
the costmaps. A no-motion update is not another seed.

<a id="nav2-lifecycle-node"></a>
<a id="bridge-connection-state-machine"></a>

### AMCL and origin recovery

AMCL propagates pose hypotheses with differential odometry and evaluates the
laser against the occupancy map. The probabilistic likelihood field and beam
skipping reduce sensitivity to some inconsistent returns. They cannot resolve
every repeated corridor or moving crowd. AMCL supplies `map → odom`; the
bridge supplies `odom → base_link`. See the [frame chain](../architecture/software-architecture.md#the-tf-tree).

```mermaid
stateDiagram-v2
    [*] --> WaitOrigin
    WaitOrigin --> WaitReset: trusted origin
    WaitReset --> WaitSeed: matching lifecycle reset complete
    WaitSeed --> WaitPose: accepted seed with matching stamp
    WaitPose --> Ready: newer valid estimate
    Ready --> WaitSeed: pose evidence invalidated
    Ready --> WaitReset: new origin or regressed clock
    WaitPose --> WaitReset: origin changes
    WaitReset --> WaitReset: unresolved lifecycle call
```

This is the pose recovery model, not the entire motion gate. On a new origin
the bridge coordinates AMCL deactivation, cleanup, configuration and activation
without assuming the origin is the robot pose. It requires the appropriate
transform, a matching `/amcl/accepted_initial_pose` and later pose evidence.
A reconnect with the **same** origin can preserve odometry history but must
refresh session-dependent evidence. Late acknowledgments from an older
generation cannot clear a new hold.

`map_runtime.py` compares the new estimate with the seed propagated using
odometry. A discrepancy beyond 0.10 m or 3° can reject initialization.
`epoch_runtime.py` also checks pose validity, covariance and consistency in
motion. A rejected estimate can trigger navigation cancellation, zero velocity
and a new seed requirement. Do not interpret low covariance alone as proof.

| Interruption | What to reconcile |
|---|---|
| Rejected before load | Check the reason, caller, map ID and ownership. Do not reuse a consumed ID. |
| Cancel or timeout after load | Read `map_activated`, `localized` and active revision independently. No automatic rollback or goal resumption. |
| Pending or uncertain lifecycle change | A timeout is not completion. An unresolved mutation retains ownership. A settled failed generation can accept a new authorized ID under a continuous hold. |
| Socket replacement | Compare session, epoch and seed stamp. A display snapshot from a prior session is not a seed. |

The separate dock-pose service checks an authorized, configured dock on the
correct floor, publishes `/initialpose` and waits for a new valid estimate.
It does not provide general floor switching or authorize departure.

## Navigate and stop

Follow `patrolbot_navigation/config/behavior_trees/` under `ros2_ws/src/`.
The selected trees are `navigate_recovery_always_try.xml` and
`navigate_through_poses_recovery_always_try.xml`.

1. **Dispatch.** The dashboard broker validates the command and current map.
   The web bridge reserves a pending goal before the ROS action client receives
   a handle. Competing movement can be refused. A delayed acceptance can arrive
   after the operator requested stop.
2. **Plan.** The single-goal tree checks the path at 1 Hz. It can reuse the
   remaining path if unchanged, valid and less than 10 s old. Otherwise NavFn
   computes a path through the global costmap. A changed obstacle does not
   guarantee immediate replanning.
3. **Follow.** Regulated Pure Pursuit follows the path at a configured 5 Hz.
   It can turn toward the path and reduce speed for curvature or approach.
   [Costmaps and filters](../packages/patrolbot_navigation.md#obstacles-in-a-changing-building)
   use different observations. The controller produces a request, not movement.
4. **Recover.** Planner and controller failures have contextual costmap clears.
   The outer recovery node allows nine retries. Goal updates can interrupt
   recovery; the round robin starts with `BackUp` (0.10 m at 0.05 m/s),
   clears costmaps, then uses `Spin` (1.57 rad) and `Wait` (3 s) on successive
   selections. Follow the XML nodes, not the historical order in the header.
   Controller reversing being disabled does not disable this reverse behavior.
5. **Finish.** Correlate action status, result and measured motion. Success
   means the goal checker accepted the final pose within tolerances. A progress
   failure can instead reflect a persistent obstacle, localization error or
   blocked drive path.

```mermaid
sequenceDiagram
    participant U as Operator
    participant S as Broker
    participant W as Web bridge
    participant N as Nav2
    U->>S: Goal request A
    S->>W: Dispatch A
    W->>N: Send goal asynchronously
    U->>S: Stop request B
    S->>W: Stop pending movement
    W->>W: Retain cancellation for A
    N-->>W: Late acceptance with goal UUID
    W->>N: Cancel matching goal
    N-->>W: Cancellation response
    N-->>W: Terminal result if delivered
    W-->>S: Correlated outcomes
    S-->>U: Report status or uncertainty
```

If dispatch or cancellation is interrupted, the goal may already exist. A
missing acknowledgment is not a rejection. The web bridge protects the pending
and active owner while reconciling the result. Check goal UUID, map revision,
session and measured rest before interpreting a cleared UI selection.

<a id="cmd_vel-arbitration-twist_mux"></a>
<a id="joystick-interlock-deadman"></a>

## Manual takeover

The joystick and browser share the final mux, not a single deadman.

| Transition | Physical controller | Web teleop |
|---|---|---|
| Acquire | Fresh RB rising edge requests cancellation of both navigation actions. | `teleop_start` acquires an operator lease; wait for robot readiness. |
| Drive | Ramped stick or D-pad velocity on `/input/joy`, priority 8. | Sequenced `teleop.velocity` on the current session produces `/input/teleop`, priority 7. |
| Release or loss | RB release or input older than 0.4 s removes intent. Unresolved cancellation can keep a priority zero. | Release, focus loss, stop or silence ends intent. The 300 ms watchdog precedes the 1 s mux expiry. Reacquire explicitly. |
| Conflict | Local priority wins over web velocity. This does not prove that a remote goal was canceled. | Rejected lease, stale evidence or an old generation cannot authorize continued input. |

Fresh manual evidence can allow operation without a localized map pose when
raw sensor, origin and ownership checks permit it. It cannot override SBC
constraints. The manual evidence and selected `Twist` travel on separate
topics; verify publisher identity and ordering under contention. A mux
priority is not proof of a particular operator's identity.

<a id="sbc-dock-observer-persistent"></a>

## Charging and the dock observer

Compare the original charger mechanism in [guide §6.3 and Ch. 9, p. 75](../reference/hardware-manuals.md#guide)
with the observer's software evidence below.

`hardware/patrolbot_hw_server/undock.cpp` owns dock state. The supplied
`undock_profile.conf` uses three debounce cycles for changes, at least 27.5 V
for charger power and a 2 s stationary dwell. The first sample initializes
the charge history. A raw positive charge code alone may be stale. A front
switch alone can indicate an obstacle.

```mermaid
stateDiagram-v2
    [*] --> UNKNOWN
    UNKNOWN --> DOCKED_CONFIRMED: stationary dock power dwell
    UNKNOWN --> CLEAR_CONFIRMED: still, no confirmed power or front contact
    DOCKED_CONFIRMED --> CLEAR_CONFIRMED: still, no confirmed power or front contact
    CLEAR_CONFIRMED --> DOCKED_CONFIRMED: power dwell or powered contact edge
    DOCKED_CONFIRMED --> DEPARTING: controller takes ownership
    DEPARTING --> CLEAR_CONFIRMED: controller confirms clearance
    DEPARTING --> FAULT_STOPPED: unsafe interruption
    FAULT_STOPPED --> UNKNOWN: guarded reset
```

The observer continues debounce bookkeeping during departure but the controller
owns the transition. After clearance, `redock_inhibited` stays true until
**both** 60 s have elapsed and displacement from the captured departure
position reaches 0.50 m. The remaining-time field can reach zero first.
`automatic_docking_allowed` in `patrolbot_dock_manager/contracts.py` consumes
this flag; the flag is **not** a power interlock or a veto on the observer
recognizing contact. No automatic docking server is launched.

<a id="sbc-undock-operation-bounded"></a>

## Managed departure

The `patrolbot_dock_manager` node publishes readiness and owns the parent
`/patrolbot/undock` action. It does not send velocities. Compare
[action IDs and codes](../ros2/actions.md#patrolbot-undock) at each boundary.

```mermaid
sequenceDiagram
    participant M as Dock manager
    participant B as Robot bridge
    participant H as SBC
    participant N as Nav2 Spin
    M->>M: PRECHECK then VERIFY_COMMAND_PATH
    M->>B: HardwareUndock
    B->>H: UNDOCK with fresh wire ID
    H->>H: Prepare, release, enable and reverse
    H-->>B: Phase events and terminal result
    B-->>M: Child result with clearance and session
    alt Same session, clear and stopped
        M->>B: UndockTurn with child goal UUID
        B->>N: Bounded Spin
        N-->>B: Behavior velocity via collision path
        B->>H: Authorized pure rotation
        B-->>M: Turn result after stop checks
        M->>M: STOPPED then COMPLETE
    else Handoff not established
        M->>M: Abort and report recovery requirement
    end
```

1. **Reserve.** Check operator authorization, dock ID, confirmed charging,
   bounds and exclusive ownership. Prechecks must remain stable for one second.
   Validate the expected command publishers and subscribers, absence of competing
   navigation, current hardware and the [normal-mode profile](../reference/limitations.md#undocking-refuses-without-a-commissioned-hardware-profile).
   The bridge checks raw
   stationary evidence even when normal `/odom` publication is held.
2. **Separate.** The SBC requests disable and waits for a stationary base with
   motors off. One zero charge sample can advance the release phase. The
   controller requests release again when it enables for reverse. It checks
   encoder displacement, drift, motion progress, rear
   sonar, contact, E-stop, faults, stalls and deadlines. Its independent lease
   watchdog can zero and disable if the control loop stops renewing the lease.
   The initial rear clearance check requires requested travel plus braking
   margin and sonar uncertainty: 0.53 + 0.10 + 0.05 = **0.68 m** for the
   normal request. This differs from the 0.25 m rear stop threshold.
   A Pi velocity command cannot substitute for this operation.
3. **Hand off.** A successful reverse is not sufficient. Fresh, stationary,
   clear state with enabled motors, the same hardware session and a valid idle
   command path must agree before the managed turn. A mismatched generation
   or stale handoff prevents the turn.
4. **Turn.** The bridge checks the child goal identity, reserves the turn,
   coordinates lifecycle state and uses a bounded Spin. Only the owned,
   collision-filtered angular command may pass. On termination the bridge
   revokes the exception, requests zero and reconciles lifecycle state.
   Managed completion requires neither a new AMCL pose nor resumed navigation.

The manager's 4 s convergence wait differs from the bridge's 8 s handoff
expiry. During active Spin, `undock_turn.py` uses a narrower hardware check
than during preparation or stopping: `spin_hold_problem()` checks E-stop and
fault flags. Publisher identity, pure rotation, behavior and collision output
ages (0.25 s), global navigation state age (0.5 s) and the 20 s turn deadline
remain separate checks. The SBC still applies its own `DRIVE` predicates.

### Interpreting the reverse trace

Two values in `hardware/patrolbot_hw_server/undock.cpp` are easy to misread:

- **`release_attempts` is not a count of charger commands.** The controller
  increments it on release observation timeout and entry to recovery. It
  stops retrying when the count **exceeds** the configured three. During
  otherwise healthy reverse a positive charge indication can trigger additional
  release commands at least 2 s apart. A managed retry keeps the original
  distance budget and deadline. The manual path stops instead of retrying
  lost motor enable or missing progress.
- **Requested clearance is not a hard travel bound.** If front contact
  persists during clearance verification, the SBC can extend its target by
  0.05 m and return to reverse. This branch checks the general 0.70 m profile
  maximum, not the 0.10 m validation request limit. The deviation reference
  starts only after 0.25 m of reverse progress. Review measured displacement,
  contact history and the terminal result, even for a validation request.

**Controller departure** instead uses the Start gesture and `MANUAL_UNDOCK_V1`.
The SBC owns reverse, encoder-based `MANUAL_TURN` and `MANUAL_SETTLING`, without
a Nav2 Spin. A fresh press after release can cancel; receiver loss alone is not
a cancel request. After confirmed full separation a recoverable stop may retain
already enabled motors. Partial clearance, an unknown outcome or stale sensing
cannot justify a new drive. See [controller handoff](../operations/controller-undocking.md).

## Faults, reset and interrupted work

| Observation | Interpretation and recovery boundary |
|---|---|
| `SENSOR_BLOCKED` | Inspect age, minimum rear range and coverage; a stale channel differs from a fresh near return. Neither is a reason to lower thresholds. |
| Canceled or lost hardware result | Cancellation targets the active wire UUID. A failed reply can follow release or displacement. Reconcile `operation_fault_request_id`, `operation_outcome_unknown`, dock state and physical location. |
| Turn fails after clearance | Report the partial result, `physically_clear` and `manual_recovery_required`. Do not repeat reverse merely because the parent failed. |
| `FAULT_STOPPED` | A guarded `/patrolbot/dock_reset` returns the observer to `UNKNOWN`. It cannot clear a physical E-stop or manufacture a dock pose. An already safe confirmed state can instead be acknowledged unchanged. |
| Host reset interrupted | The optional dashboard adapter requests a separate supervisor job. Discard pre-reset intent; service startup is not proof of fresh localization or motor state. |
| Configuration read interrupted | Match read/status ID and generation. Expired or missing evidence remains unknown. The [readback service](../reference/configuration.md#startup-versus-readback) cannot activate settings or release a motion hold. |

<a id="sbc-server-accept-state-machine"></a>

## Source and verification map

Robot package paths start under `ros2_ws/src/`. These tests describe cases
to inspect, not results on the installed robot.

| Trace | Implementation | Example test source |
|---|---|---|
| Pose and map | `patrolbot_bridge/patrolbot_bridge/` → `epoch_recovery.py`, `epoch_runtime.py`, `map_transaction.py`, `map_runtime.py` | [Map runtime](https://github.com/cmu-impactlab/patrolbot/blob/f0ab9ee72b3a341d11c8343b275c774dd23a0a4d/ros2_ws/src/patrolbot_bridge/test/test_map_runtime.py) |
| Navigation and takeover | `patrolbot_navigation/config/nav2_params.yaml`, `patrolbot_navigation/scripts/patrolbot_joy_teleop.py`, dashboard `server/app/commands/broker.py` | [Joystick](https://github.com/cmu-impactlab/patrolbot/blob/f0ab9ee72b3a341d11c8343b275c774dd23a0a4d/ros2_ws/src/patrolbot_navigation/test/test_joy_teleop_runtime.py), [reverse rules](https://github.com/cmu-impactlab/patrolbot/blob/f0ab9ee72b3a341d11c8343b275c774dd23a0a4d/ros2_ws/src/patrolbot_navigation/test/test_reverse_safety_rules.py) |
| Departure | `patrolbot_dock_manager/patrolbot_dock_manager/` → `dock_manager.py`, `contracts.py`; bridge `manual_undock.py`, `undock_turn.py` | [Manager integration](https://github.com/cmu-impactlab/patrolbot/blob/f0ab9ee72b3a341d11c8343b275c774dd23a0a4d/ros2_ws/src/patrolbot_dock_manager/test/test_manager_integration.py), [SBC controller](https://github.com/cmu-impactlab/patrolbot/blob/f0ab9ee72b3a341d11c8343b275c774dd23a0a4d/hardware/patrolbot_hw_server/tests/undock_test.cpp) |

Field verification needs measured scan alignment on each floor, pose accuracy
through origin changes, actual recovery ordering in traffic, stationary handoff,
rear coverage, actuator power and outcome tracking across cancellation and loss.
