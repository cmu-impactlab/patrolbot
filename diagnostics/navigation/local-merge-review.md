# Offline draft merge review

Inputs: isolated draft `940046cd9735f286d10357723e0b9ff38bd794ac` and locally
cached main `8a39240aeaa7e8c8d09808b8ed0ccc22b8baf8a7`. No fetch, remote operation,
push, deployment, hardware access, or additional agent was used. Other worktrees
were not modified. The existing main-worktree virtualenv was only read, with
Python bytecode writes disabled. `RTK.md` was absent from this worktree and the
checked parent locations.

## Conflict resolution

- Retain main's independent cancellation evidence for NavigateToPose and
  NavigateThroughPoses, unresolved goal tracking, bounded retries, late-reply
  fencing, and fail-closed zero hold.
- Retain draft startup/receiver/hardware recovery neutral-frame rearming,
  timestamp checks, deadman edges, trim reset and exact fractional cap clamp.
- Capture takeover state before suspension and undock blocking. A live takeover
  invalidates old cancellation evidence on session change/disconnect; an idle
  completed takeover does not cancel later autonomy.
- Merge both sets of fixture fields in the local undock test. Update draft
  assertions for both action endpoints and main restart/input-loss tests to
  require fresh neutral input followed by a new RB press. Cancellation replies
  never rearm drive. Receiver-gap tests finish the initial cancellation before
  testing the next press, so legitimate retries do not look like new takeovers.

## Baseline and activation audit

Compared against the exact cached main hash above: 106 tracked config
(`.yaml`, `.yml`, `.json`, `.conf`, `.xml`), launch, contract, bridge implementation,
SBC dispatcher and undock implementation/header files are byte-identical.
All joystick `declare_parameter` calls are AST-identical to main.

- Joystick default/cap: 0.30 m/s linear, 0.70 rad/s angular.
- Ordinary SBC DRIVE: forward/reverse magnitude 0.30 m/s; angular 1.20 rad/s.
  The draft's named forward/reverse constants preserve main's bounds and zero /
  undock precedence. Independent nextafter/nonfinite tests cover the boundaries.
- Navigation cruise remains 0.22 m/s; smoother remains [-0.26, +0.26] m/s.
- Undock reverse remains 0.10 m/s, profile validation speed 0.05 m/s; recovery
  and other reverse settings are unchanged from main.

No widened live baseline was found, so no baseline restoration was needed.
The speed study remains inactive: no launch registration, installed runtime
entry point, capability advertisement, wire/interface addition, or enabled speed
feature was added. The observer only subscribes, leaves effective cap and owner
unknown, and treats downstream commands as samples rather than receipt,
physical motion, or ownership evidence. Study inputs are not commissioned limits.

## Cached portable validation

Interpreter: existing `.venv/bin/python` from `/home/yousef/Projects/repos/patrolbot-repo`,
Python 3.14.10, pytest 9.1.1. C++ compiler: GCC 16.2.1 20260810.
Python runs use `-B`, `PYTHONDONTWRITEBYTECODE=1`, local source `PYTHONPATH`,
`PATROLBOT_RUN_INTEGRATION=0`, and pytest `-q -p no:cacheprovider`.

- Controller: `test_joy_teleop_runtime.py`, `test_joystick_policy.py`,
  `test_controller_feedback_policy.py`: **126 passed**.
- Bridge: `test_local_only_undock_turn.py`, `test_manual_undock_policy.py`,
  `test_manual_undock_runtime.py`, `test_undock_admission.py`,
  `test_manual_drive_forwarding.py`, `test_reconnect_state.py`: **158 passed**.
- Navigation: `test_safety_contract.py`, `test_reverse_safety_rules.py`,
  `test_autonomous_speed_policy.py`, `test_autonomous_speed_output.py`,
  `test_autonomous_speed_apply.py`, plus all `diagnostics/navigation` tests:
  **309 passed, 12 subtests passed**.

Target logs: `/tmp/robot-forward-speed-refresh-{controller,undock,safety,sbc}.log`.
Baseline comparison: `/tmp/robot-forward-speed-refresh-defaults.log`.

No native ROS/Nav2, ARIA-linked tests, deployed baseline, physical braking,
controller calibration, or real reconnect was validated. This is an inactive
local source draft, not a release or hardware acceptance result.

SBC command: `make -C hardware/patrolbot_hw_server -B test`: **all six ARIA-free
binaries passed** (sonar telemetry, protocol 157 checks, undock 13,084 checks,
scan timing 12 checks, LiDAR power and encoder capture).

The broader portable runner also passed the bridge group (889 tests, 4 subtests),
navigation group (382 tests, 12 subtests), and dock-manager group (190 tests).
Its contracts group could not collect because the cached interpreter lacks
`jsonschema`; no package was downloaded or installed.
The other Python groups passed too: Docker tests 287; system-reset 25;
localization diagnostics 25 plus 2 subtests; navigation diagnostics 67; Docker
root tests 5. Total outside contracts: **1,870 tests and 18 subtests passed**.
The Nav2 patch artifact header hash and source hunks also verified. The broad
run is not a full green result because contracts could not collect.

Full runner command: the cached Python interpreter with `-B docker/run-portable-review-tests.py`; output is
`/tmp/robot-forward-speed-refresh-portable.log`. No ROS/native integration
opt-in was set; the runner explicitly disables it.
