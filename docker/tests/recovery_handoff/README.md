# Isolated recovery generation handoff

Run from the robot checkout with the cached native image and generated
PatrolBot interfaces:

```sh
bash docker/tests/recovery_handoff/run.sh IMAGE INTERFACE_INSTALL NEW_EVIDENCE_DIRECTORY
```

The runner uses network isolation, loopback, an isolated ROS domain and a
fake SBC on a private ephemeral port. A constructor-only option adds the
test generation check at the ordinary bridge writer. Normal construction,
production topics and launch do not enable it.

Each generation starts its own real navigation mux, Nav2 smoother,
Collision Monitor, final mux and teleop smoother. The fixture qualifies
the checked-in parameter names and velocity topics with a new namespace;
the commissioned values and priorities are unchanged. Both graphs read
the same synthetic clear scan/sonar and transform data. There is no
automatic forwarding between the two command namespaces.

The tests require:

- The old graph can drive through the real bridge to the fake SBC before
  retirement. An already-dispatched old callback stays pending after the
  close writes zero and the fake peer observes it.
- A missing, foreign, or reused close receipt cannot admit work. The
  fresh owner is admitted explicitly and its manual input supplies new
  deadman evidence while localization admission is held.
- A prepared old producer command is released after fresh output has
  reached the peer. The old graph continues publishing through its real
  smoother while the pending old callback is released. No old forward
  command reaches TCP. A stale close cannot retire the fresh owner.
- In the lower-forward case, a fresh graph starts at 0.08 m/s after the
  peer has seen retirement zero. No frame from the old 0.12/0.18 m/s
  graph is admitted, even while it is still publishing.
- A priority safety zero from the fresh real mux and smoother reaches
  the fake peer while manual input continues. The ordered TCP trace
  checks zero through teardown.
- Neither an otherwise live holder nor a completed close receipt can
  cross a socket replacement. The queued write is released only after
  the replacement is live and manual eligibility is freshly present.
- If a writer wins both locks before retirement, the peer receives that
  command before the retirement zero. If retirement wins, the stale
  writer is refused. The holder/socket check is under both real
  writer locks through `sendall()`.
- Untagged safety zero still reaches the peer with an active holder
  or a closed latch. It does not retire or revive an owner.
- A write with unknown delivery closes admission and shuts down the
  failed connection. The fixture cannot reuse a partly delivered line
  or a receipt from that connection.

The registration tokens, close receipt and deliberate producer/callback
delays belong to the test. A completed TCP write, the fake peer reading
zero and the robot measuring a stop are separate events. This fixture
demonstrates overlapping distinct graphs and an atomic holder check at
the TCP writer. It cannot authenticate production DDS publishers, bind
Nav2 goal identities, or authorize real motion or release from a
production hold. The private adapter cannot rearm after reconnect.

## Offline parent/child lifetime slice (#65)

`DriveGenerations` now supplies a portable, trusted in-process adapter:

1. `open_parent(authority, action, uuid)` captures a live outer capability and
   the current socket/session. Supported outer types are `navigate_to_pose`
   and `navigate_through_poses`. Retired parent UUIDs cannot be reopened. A
   subsequent outer goal requires the prior writer close receipt before it
   can reserve any children.
2. Before sending a child goal, call `reserve_child(authority, parent, uuid)`
   and retain the returned exact dispatch object independently of BT handles.
3. On the response, pass that dispatch to `begin` (first writer) or `admit`
   (with the preceding close receipt), with `parent=parent` and
   `accepted_child=response_uuid`. A UUID pair alone, a different UUID, a
   foreign capability, or a consumed reservation cannot admit a writer.
4. Close the child's binding with `close` before reporting its terminal event.
   This consumes the child, writes zero, and leaves its parent live for another
   reservation. A replacement child still needs the completed close receipt.
5. `retire_parent` invalidates pending reservations and its accepted writer
   under the same epoch/socket locks as motion output, then completes the local
   zero before returning a receipt. It cannot change another active owner.
   Pending-only retirement also closes initial admission. A stale retirement
    cannot reissue a receipt. Between children, retirement requires the exact
    child-close receipt and replaces it; a lost receipt leaves admission
    closed. Socket replacement and write failure stay closed.

Manual owners and direct `NavigationOwner(None, uuid)` actions keep their
existing admission path after any live parent has retired. A child-close
receipt can admit the parent's next child, but cannot admit a different
owner while the parent is live. The direct-action fixture closes before reporting
success/abort, including delayed terminal cleanup after a replacement owner.
The existing graph tests retain old producer/smoother/callback output, manual
source-timestamp checks, safety zero, socket replacement, and writer ordering.
New portable checks cover capabilities, one-shot reservations, both outer
identities, sequential children, pending-only retirement, failed/lost zero,
and late responses before a replacement consumes its valid receipt. New
native cases run the portable lifetime adapter at the real bridge writer;
the existing C++ mux/smoother/Collision Monitor graphs are unchanged.

Remaining integration: this does **not** wire Nav2 outer admission/preemption,
BT `async_send_goal`/replacement sends/late-response tracking, actual controller
or behavior server selection, or correlated typed progress-failure handling.
Those hooks must retain these capabilities and close before reporting terminal
or retirement completion. The native lifetime cases deliberately inject the
trusted calls; they do not prove actual BT child association. Generation topics
still attribute a subscription, not a DDS publisher. No DDS authentication or
production action-ingress protection is provided. Normal construction remains
off, and enabling this adapter still requires the existing isolated loopback
checks and a nonproduction port.

## Optional peer-loss and restart suite

```sh
bash docker/tests/recovery_handoff/run.sh IMAGE INTERFACE_INSTALL NEW_EVIDENCE_DIRECTORY --peer-loss
```

This only runs in the isolated test lane with a fake SBC. The peer
shutdown, TCP replacement, and 60-second deadline cases distinguish
closing admission, completion of a local TCP write, and the fake peer
reading a zero frame. Fake odometry reports zero throughout and does not
measure stopping. The restart marker keeps a new bridge instance closed
when it reuses the same test state directory. There is no release API.

In the deadline case the test injects the typed result for the exact
admitted FollowPath child, then attempts BackUp first. The watchdog is
not wired to production Nav2 action results or qualified progress.
