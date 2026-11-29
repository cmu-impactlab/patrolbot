# Offline no-progress recovery probe (#65)

This worktree prototype wraps copies of both installed behavior trees. It
observes typed FollowPath aborts and arms a 60-second steady-clock budget on
the first `FAILED_TO_MAKE_PROGRESS` for the current navigation UUID. Contextual
retry and successful BackUp leave the deadline in force. Fresh, correlated
FollowPath displacement of at least 0.25 m clears the episode.

Expiry halts the whole recovery subtree and returns a tree failure. The probe
checks that the exact accepted FollowPath or BackUp child reports `CANCELED`
before the outer navigator reports `ABORTED` with the fixture's error code
`910`. It rejects unexpected child dispatch, cancellation, and post-result
activity. The thaw cases use a single synthetic odometry publisher and require
navigation to succeed after the original deadline would have expired.

Run with the cached native validation image:

```bash
bash docker/tests/recovery_budget/run-offline.sh 6ef257c51767 \
  /tmp/opencode/patrolbot-budget-evidence
```

The evidence directory must be new. Each container runs with networking
disabled, the original 120-second case deadline, and the installed request
timeouts. The output includes the image and plugin hashes, generated test
trees, action UUIDs, return codes, and logs. The production configuration and
installed trees are outside the probe.

The cached native image differs from the matched ARM64 review package. This
fixture tests action orchestration with a synthetic controller and recovery
server; it does not check zero DRIVE, real localization, physical motion, or
late acknowledgment on stock Nav2's halt path. Production integration still
requires a trusted motion-owner and odometry-origin signal and verified child
retirement under delayed acceptance or cancel rejection.
