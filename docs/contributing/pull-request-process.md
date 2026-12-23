---
title: Pull Request Process
description: What a PatrolBot pull request should contain, the review checklist (especially for changes near the SBC↔Pi seam), and how the docs site deploys on merge.
---

# Pull Request Process

A PatrolBot PR is judged on three things: does it work on the hardware, does it keep the seam
robust, and does it leave the docs accurate. This page is the checklist.

## What a PR should contain

- **A focused change** in the owning repository, identifying any paired consumer.
- **A description** stating: which machine(s) it affects, what was tested, and whether it touches
  the SBC↔Pi seam or the Nav2 lifecycle/launch.
- **Doc updates** for any structural or factual change (package `README.md` + this site).
- **Runtime note** if it changes launch/params/services/Docker — identify
  affected images and roles, checks performed and outstanding installation checks.

## Author checklist

- [ ] [Build](../getting-started/building.md) and test the affected packages; report lint separately.
- [ ] Exercise the affected path in isolation, including rejection and interruption.
- [ ] Record [supervised acceptance](../development/testing.md#supervised-resilience-acceptance)
      requirements and label untested hardware behavior.
- [ ] Load-bearing config preserved: `base_shift_correction: False`, `bond_timeout: 0.0`,
      `use_composition: True`, `MAGICK_THREAD_LIMIT/OMP_NUM_THREADS=1` (unless the PR's purpose is to
      change one, with justification).
- [ ] Docs and READMEs updated to match the change, per
      [Documentation Standards](documentation-standards.md).

## Reviewer checklist

- [ ] **Which machine?** The PR says, and the change lives on the right one.
- [ ] **Seam safety:** if it touches the bridge/server/launch, the self-healing story still holds
      (reconnect, re-accept, tear-down-not-respawn).
- [ ] **Component status:** a change to [inactive components](../internals/legacy-components.md)
      identifies the new launch owner and checks for conflicts.
- [ ] **Comments explain the why** for any non-obvious value.
- [ ] **Docs match the code** after this change (no new drift).

## Review focus by area

| Area touched | Look hard at |
|---|---|
| `bridge_node.py` | parsing isolation, the 3 s timeout/reconnect, TF decoupling |
| SBC `patrolbot_server.cpp` | the re-accept loop, EAGAIN guard, keepalive/user-timeout |
| `nav2_params.yaml` | the load-bearing flags and cmd_vel/collision-monitor topology |
| `bringup.launch.py` / patched launches | composition, `bond_timeout: 0.0`, the OnProcessExit handler, the 20 s timer |
| mobile base | velocity remaps, selected smoother and installed bringup paths |
| maps | raster scale and origin, paired revisions, effective costmap geometry and saved selection |

## Merge and deploy

- A push to `main` affecting `docs/`, `mkdocs.yml`, `requirements.txt` or
  [the Pages workflow](https://github.com/cmu-impactlab/patrolbot/blob/f0ab9ee72b3a341d11c8343b275c774dd23a0a4d/.github/workflows/deploy.yml)
  triggers a strict build and publication to GitHub Pages. The workflow can also
  be dispatched manually. Complete the [rendered review](documentation-standards.md#review-checklist)
  before merging. A successful strict build alone does not prove that all fragments resolve.
- Robot code does **not** auto-deploy. Code changes are applied to the machines per
  [Updates](../deployment/updates.md), including service restarts or Docker Compose restarts.

## Commit and PR style

Write plain, descriptive commit messages and PR descriptions, as a team member would. State what
changed and why, and reference the issue it addresses. Documentation commits follow
[Conventional Commits](documentation-standards.md#commits).
