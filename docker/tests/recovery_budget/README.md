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
server; it does not check zero DRIVE, real localization, or physical motion.

The optional retirement cases add a **synthetic** output owner. On budget
expiry the guard stops ticking the child and waits for that owner's positive
acknowledgment. The owner holds one lock while closing motion admission and
setting its synthetic output to zero. Every later write is rejected.

- The rejection case keeps an accepted BackUp child running after it refuses
  cancellation and checks that this child's attempted writes cannot reach
  output. Forced fixture cleanup happens after that observation.
- The late-acknowledgment case delays the original BackUp acceptance until
  after the navigation result. The late child cannot write, the companion
  FollowPath cancels before the navigation result, and no extra motion child
  is dispatched.
- In both cases, a replacement navigation does not dispatch a motion child,
  and the synthetic output owner refuses direct FollowPath.

The test fence is latched until fixture teardown. This does not change stock
Nav2 cancellation or supply a production source owner. A missing fence
response prevents the budget guard from reporting expiry; it does not prove
output stopped. A real integration must also handle loss of the output owner,
verify the actual publication authority and odometry origin, and establish
zero DRIVE through the matched bridge/SBC.
