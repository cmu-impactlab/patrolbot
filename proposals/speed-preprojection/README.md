# OFFLINE goal-scoped preprojection experiment

Disabled, proposal-only work based on `940046cd9735f286d10357723e0b9ff38bd794ac`.
No shipped build, patch list, capability, launch, limit, interlock, enrollment,
bridge, recovery implementation or dashboard is changed. Nothing installs this
directory. Construction defaults to disabled; tests explicitly opt in. There is
no service, command-topic owner inference, hardware connection or network fetch.

The read-only sibling `/home/yousef/Projects/repos/patrolbot-shared-forward-speed`
provided `CEILING_ADMISSION.md`, the native proposal/patch/tests and the admission
primitive. `ceiling_admission.hpp` is a frozen proposal copy of that primitive,
with one extra `with_goal_caps` method; `test_admission.cpp` copies its regression
with only the include path changed. Keeping these here makes the experiment
self-contained without importing uncommitted production-source changes. The
original files are not edited. The offline review directory retains the input
hashes and native build logs.

The shared primitive already owns session selection, immutable commissioned
bounds, goal snapshots, BT parent identity, retirement, lifecycle and drain.
The extra method holds its **same mutex** while a trusted synthetic caller
computes the final command, caps it, projects for collision, and synchronously
publishes to a test sink. Missing registrations, disabled/inactive lifecycle,
foreign/stale/retired goal tokens, wrong owners, orphaned leases and competing
non-BT owners refuse the entire cycle. Callbacks cannot reenter the primitive
or defer publication. This is a synchronous in-process contract, not a DDS
publication fence or cross-process ownership architecture.

Session/socket retirement deliberately preserves an already admitted goal's
caps, as required by the source contract. **Goal** retirement (`leave`) prevents
publication. Retiring a session is not cancellation. A future goal returns to
the existing startup pair `0.22/0.70`; an existing Slow goal stays `0.12/0.40`.

`limit_forward` follows existing common-factor output guard arithmetic and
patch 0019's placement: after all path/heading regulation, before collision
projection. It preserves curvature and lower route requests. Negative linear,
nonfinite or above-envelope candidates are refused. Explicit zero caps remain
zero; the bound never exceeds `0.26 m/s` and `0.70 rad/s`. Recovery, manual and
undock tokens cannot use this seam, and competing ownership refuses publication.
Their own command paths and envelopes are untouched.

## Reproduce

Portable tests, without ROS (requires g++ and pytest):

```sh
python3 -m pytest -q proposals/speed-preprojection/test_portable.py
```

Or compile each `test_admission.cpp` / `test_preprojection.cpp` directly with
`g++ -std=c++17 -pthread -Wall -Wextra -Werror -pedantic` and run its executable.
The copied admission regressions cover bounds, tickets, retirement, expiry,
BT handoff, replay, lifecycle and stale identities. Added regressions check
the exact compute -> cap -> collision -> publish order, both heading signs,
collision refusal, invalid/reverse commands, zero caps, every missing ingress,
wrong/competing owners and a promise-barrier lifecycle invalidation race.
Synthetic increasing/decreasing ramps for Slow/Fast/maximum/zero caps show
that this operation only reduces inputs. They do not test a real smoother,
measured acceleration, or physical deceleration. Existing Python policy/output/
apply regressions are run unchanged by the native runner.

Exact cached Nav2 test (local Docker permission and the pinned image required):

```sh
bash proposals/speed-preprojection/run-native.sh
```

The runner uses `--pull=never --network=none`, no capabilities, a read-only root,
this source mounted read-only, and a fresh `/tmp/patrolbot-preprojection.*` build.
`prepare_native.py` copies cached Nav2 1.3.12 RPP and asserts each injection point.
It adds an optional snapshot field and cap at the same preprojection location
as 0019, plus a probe **inside the real collision checker** to record its actual
arguments. It does not apply/modify production patch 0019 or replace its fixed
cap. The test subclass supplies the admitted snapshot only while holding the
admission lock across real `computeVelocityCommands`, real collision projection,
and synchronous sink publication; exception paths clear the temporary field.
Without the test wrapper the optional field is empty, so this experiment is
disabled. It must never be packaged as a deployment overlay.

The exact test uses synthetic paths, identity-frame TF, a synthetic costmap and
measured-speed inputs. It checks straight/curved paths, route reduction and
route raising back to baseline, both heading signs, retained Slow caps after
session retirement, a lethal-costmap collision, reverse refusal, and rejection
of stale/missing/recovery owners. The portable suite additionally covers all
six missing registrations, all competing owners, zero profiles and lifecycle
serialization. Real RPP results and portable results are separately labelled.

## Limits

This is not a real FollowPath action admission test, distributed arbitration,
production BT provenance, a real publisher/controller-server lifecycle drain,
or downstream smoothing/collision-monitor/SBC enforcement. All identities and
ingress attachments are trusted synthetic calls. ROS debug publishers in RPP
run only inside the offline container; the velocity sink is an in-memory pair.
No physical motion, calibration, stopping distance, recovery/undock execution,
disconnect detection or production publication guarantee is established.
The source `CEILING_ADMISSION.md` runtime blockers remain open.

The supplied `AGENTS.md` references `RTK.md`; no such file was present in this
worktree or its ancestor directories at inspection time.
