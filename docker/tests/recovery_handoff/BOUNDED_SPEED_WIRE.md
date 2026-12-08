# Bounded Nav2 output through the real ROS and TCP path

The 11 captured RPP samples and their source, image and checksum are in
`rpp-fixture/`. The runner checks the capture checksum, and the replay
checks the recorded projection bits. Use the bundled capture or pass
another evidence directory with the same file layout. It uses one isolated
network namespace, a private ROS domain and a fake SBC on loopback:

```sh
bash docker/tests/recovery_handoff/run-speed-wire.sh \
  CACHED_IMAGE INTERFACE_INSTALL docker/tests/recovery_handoff/rpp-fixture \
  NEW_EVIDENCE_DIRECTORY
```

The checked-in parameters drive both real muxes, both velocity smoothers
and Collision Monitor. The test remaps the two absolute sensor topics to
its own synthetic sensors so the fake SBC's ordinary telemetry cannot
overwrite a test obstacle. It runs the real bridge's command handler and
records peer receive times as well as all five ROS topic streams.

Each nonzero replay starts only after a stable interval at zero at the peer. The
explicit zero case stops the previous running stream. The exact
projected pair reaches all five ROS stages and the TCP peer at steady
state within the commissioned envelope. The active high-to-low test
shows that a lower upstream request does not immediately lower wire
speed: the two smoothers can emit higher velocities while decelerating.
After steady zero, the lower request stays within its bound. A front
scan obstacle stops forward navigation, and a rear sonar obstacle stops
the separate BackUp input. The fixture brings the source command to
zero before clearing either obstacle.

No production settings, start/resume behavior or speed caps are changed.
The RPP input is replayed from real controller computation with synthetic
admission; it is not a production Nav2 action, live cap setter, or
measurement of stopping distance. It also does not establish a hard
instantaneous cap during an active downshift.
