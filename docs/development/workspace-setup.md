---
title: Workspace setup
description: Prepare isolated development trees, trace a telemetry field across both repositories and build this guide.
---

# Workspace setup

<a id="prerequisites"></a>

Use the [paired installation](../getting-started/installation.md). Keep one
clean baseline and a separate working copy for changes. Run the
[first simulation](../getting-started/quickstart.md) before editing.

## Prepare robot tests

<a id="pi-the-colcon-workspace"></a>
<a id="sbc-the-aria-server"></a>

From `patrolbot/` using the same offline kit:

```bash
python3.12 -m venv .venv
.venv/bin/python -m pip install --no-index --find-links ../wheels \
  -r contracts/requirements-test.txt
.venv/bin/python contracts/validate_robot_tuning.py
```

<a id="verifying-a-working-setup"></a>

Expect a parameter and fixture count. Keep the test venv separate from ROS
and the dashboard. The robot contract directory also provides
`requirements-test.lock.txt` for the recorded dependency set; if choosing it,
prepare the corresponding wheels first.

## Develop against local files

For an editable dashboard environment, the [Makefile](https://github.com/cmu-impactlab/patrolbot-dashboard/blob/ed352b20bdab79df5bdc095cc06a5177bf59b201/Makefile)
uses these installs from `patrolbot-dashboard/` in a fresh venv with package
access. Keep the lockfile-based frontend install from the tutorial.

```bash
python3.12 -m venv server/.venv
server/.venv/bin/python -m pip install -e './server[dev]' -e './mock-robot[dev]'
```

With the offline wheel install, `python -m mock_robot` from the repository
root uses the packaged mock. Rebuild that wheel and refresh the venv before
testing edits. Restart Python processes and reload the client. Check local
imports and test output before interpreting an unchanged result.

## Follow a field across both repositories

Use `lidar_scan_age` as the reference for adding a measurement. Decide
what produces it, the units (seconds here), the clock, invalid sentinel
and whether absence is allowed. A new diagnostic must not silently become
permission to move.

1. **Acquisition.** Trace the [wire age](../reference/wire-protocol.md)
   and queue delay into `patrolbot_bridge/bridge_node.py` under the bridge
   package. If the wire must change, pair SBC formatting and Pi parsing;
   cover malformed, delayed, missing and repeated frames.
2. **ROS.** Define the field in `patrolbot_interfaces/msg/BaseState.msg`
   and populate it at publication. Register any new type in `CMakeLists.txt`
   and its dependencies in the manifest. Rebuild generated types and all
   readers, including the derived web image. Check type identity, not just
   topic names.
3. **Web bridge.** Follow `_on_base_state` to `normalizers.normalize_base_state`
   in `patrolbot_web_bridge`. This field uses `-1` for unknown. Review
   `commands.py` and `teleop.py` separately for consumers of age.
4. **Server and UI.** Update `server/app/protocol/messages.py`, the hub's
   snapshot/live paths, `shared/schemas/protocol.md` and its fixture,
   `frontend/src/types/protocol.ts`, `stores/telemetryStore.ts` under the
   same `src/`, and the widget. Check older payloads, invalid values,
   stale display, disconnect, reconnect and any recording/replay consumer.
5. **Verify.** Supply the new field in `mock-robot/mock_robot/client.py`.
   Compare live frames with the first snapshot and exercise omission.
   Run [both regression tiers](testing.md). A simulated payload cannot
   expose a ROS type mismatch. Require a matched native publisher/subscriber
   check before [release review](../deployment/updates.md).

For a behavior change, locate the [owner](../internals/repository-structure.md),
record the existing refusal and recovery case, add a failing example, then
change the smallest responsible layer. Review [authorization](../safety/safety-chain.md)
for action, timeout and cancellation paths. For a parameter, trace
[startup selection](../reference/configuration.md#startup-versus-readback);
changing a YAML default may leave an active revision in force. For Nav2
changes follow the [overlay checks](../deployment/docker.md).

## Reproduce a result

Record both SHAs and dirty paths, platform and tool versions, resolved
dependencies, source and patch digests, image IDs, active configuration and
map revision, exact working directory, command, exit status and skips.
Keep a redacted failure log. Repeat from a fresh checkout with the same kit.
Compare the first differing input before attributing a result to code.

## Editing this documentation

In `patrolbot/` with access to the documentation dependencies:

```bash
python3.12 -m venv .docs-venv
.docs-venv/bin/python -m pip install -r requirements.txt
.docs-venv/bin/mkdocs build --strict --site-dir "$(mktemp -d)"
```

Check the rendered links and diagrams, including pages outside the menu.
Follow the [documentation change map](../contributing/documentation-standards.md#change-map)
and [review checklist](../contributing/documentation-standards.md#review-checklist).
