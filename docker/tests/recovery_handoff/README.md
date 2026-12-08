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
