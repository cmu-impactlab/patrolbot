# Isolated recovery generation handoff

Run from the robot checkout with the cached native image and generated
PatrolBot interfaces:

```sh
bash docker/tests/recovery_handoff/run.sh IMAGE INTERFACE_INSTALL NEW_EVIDENCE_DIRECTORY
```

The runner uses network isolation, loopback, an isolated ROS domain and a
fake SBC on a private ephemeral port. This test branch adds only the
fixture and runner. It does not change the production command graph.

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
- A priority safety zero from the fresh real mux and smoother reaches
  the fake peer while manual input continues. The ordered TCP trace
  checks zero through teardown.
- A close receipt from an observed closed connection cannot grant or
  forward work after the bridge has connected to a replacement socket.

The registration tokens, close receipt and deliberate producer/callback
delays belong to the test. A completed TCP write, the fake peer reading
zero and the robot measuring a stop are separate events. This fixture
demonstrates overlapping distinct graphs on one continuous socket, plus
rejection of a receipt after an observed reconnect. It does not establish
atomic admission during a concurrent socket replacement, authenticate
production DDS publishers, bind Nav2 goal identities, or authorize real
motion or release from a production hold.
