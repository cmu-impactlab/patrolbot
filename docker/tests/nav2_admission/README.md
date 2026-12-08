# Isolated Nav2 action admission probe

This probe builds against the pinned Nav2 1.3.12 headers. It uses real
action transport with `FollowPath` and `BackUp` server templates, and no
velocity publisher or hardware. The patch is outside the production
patch directory and is compiled only for the probe.

In an isolated ROS environment with the pinned Nav2 dependencies, verify
the source archive against `docker/Dockerfile.nav2-fixes`, extract it into
scratch space, and run from the PatrolBot checkout:

```sh
patch -d "$NAV2_SOURCE" -p1 < docker/tests/nav2_admission/offline-hooks.patch
cmake -S docker/tests/nav2_admission -B "$BUILD_DIR" \
  -DNAV2_SOURCE="$NAV2_SOURCE" -DCMAKE_BUILD_TYPE=Release
cmake --build "$BUILD_DIR"
PATROLBOT_ISOLATED_TEST=1 ROS_DOMAIN_ID=97 ROS_LOCALHOST_ONLY=1 \
  timeout 30s "$BUILD_DIR/admission_probe"
```

The probe reserves before dispatch, rejects direct requests without a
reservation, and invalidates a pending or delayed response on retirement.
Its in-process reservation slot assumes a single serialized sender. It
does not authenticate callers on a shared ROS graph, revoke a running
controller's output, or bind ownership through the installed command
pipeline.
