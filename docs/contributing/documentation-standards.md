---
title: Maintaining the documentation
description: Map changes in both repositories to authoritative articles, preserve history and check the rendered site before release.
---

# Maintaining the documentation { #documentation-standards }

Start with the [change map](#change-map), then use the [review checklist](#review-checklist).
The robot repository owns this integration guide. Dashboard behavior is defined
by the corresponding dashboard implementation, schemas and tests.

The key words **MUST**, **MUST NOT**, **REQUIRED**, **SHOULD**, **SHOULD NOT**, and **MAY** in
this document are to be interpreted as described in
[RFC 2119](https://www.rfc-editor.org/rfc/rfc2119) and
[RFC 8174](https://www.rfc-editor.org/rfc/rfc8174), when and only when they appear in all
capitals.

## The first rule: identify the evidence { #the-first-rule-docs-describe-the-deployed-system }

Describe implementation against the [paired source revisions](../architecture/overview.md#source-revisions).
Reserve deployment claims for verified installations. Keep manufacturer
specifications, source defaults and dated measurements distinct. A configured
limit is not a measured physical outcome.

For example, name the [profile checks](../reference/limitations.md#undocking-refuses-without-a-commissioned-hardware-profile)
that can produce `HARDWARE_PROFILE_UNCOMMISSIONED`. Passing those checks
does not measure switch geometry. State what still needs independent verification.

Keep raw logs, deployment inventories, credentials, local workspaces, draft
changes, review deliberations and internal work records outside `docs/`.
An unlisted page still builds. Search exclusion is not access control.

## Change map

1. Compare both proposed revisions with the documented pair. Identify
   the producer, consumer and effective launch or build selection in the
   [repository map](../internals/repository-structure.md). A declaration
   alone does not establish an active interface.
2. Update the owner below first. Cite the defining path and symbol, plus a
   pinned source link or focused test for non-obvious behavior. Check each
   affected caller, failure path, example, diagram and package README.
3. Update the paired revisions, checkout instructions and pinned links
   together after reviewing the delta. Record actual command, environment,
   date, result, skips and unresolved questions with the change.

| Change in source | Canonical article | Also check |
|---|---|---|
| SBC parser, formatter, capability or profile | [Wire protocol](../reference/wire-protocol.md) | [Devices](../devices/device-overview.md), Pi parser, [hardware server](../packages/patrolbot_hw_server.md) |
| Sensor conversion, timing, calibration or TF | [Sensors](../devices/sensors.md), [hardware](../architecture/hardware-architecture.md) | [Data flow](../architecture/data-flow.md), controller flags and [limitations](../reference/limitations.md) |
| Package installation, launch, plugin or remap | [Launch map](../ros2/launch-system.md) | [Package inventory](../packages/package-overview.md), [nodes](../ros2/nodes.md), [startup](../internals/startup-sequence.md) |
| Interface type, name, frame or QoS | [Topics](../ros2/topics.md), [services](../ros2/services.md), [actions](../ros2/actions.md) | Generated types, both images, bridge conversion and UI |
| Gate, watchdog, takeover, departure or reset | [Motion authorization](../safety/safety-chain.md) | [State transitions](../internals/state-machines.md), controls, refusals and [troubleshooting](../troubleshooting/symptoms.md) |
| Parameter, contract, stored revision or startup override | [Configuration](../reference/configuration.md) | [ROS defaults](../ros2/parameters.md), [tuning](../advanced-tuning.md), consumers and parity |
| Catalog, map selection or localization | [Floor maps](../deployment/floor-maps.md) | Both catalogs, geometry, hashes, [pose recovery](../internals/state-machines.md#localize-on-a-map) |
| Dashboard API, WebSocket, roles, queue, storage or UI | [Dashboard integration](../deployment/remote-operation.md) | Dashboard schemas, mock, [first run](../getting-started/quickstart.md), persistence and rollback |
| Dependencies, patches, build or CI | [Builds](../getting-started/building.md), [overlay](../deployment/docker.md) | [Offline kit](../getting-started/installation.md), [tests](../development/testing.md), patch consumers and retirement criteria |
| Host, image, storage or release changes | [Deployment](../deployment/robot-deployment.md) | [Network](../deployment/network-setup.md), [rollback](../deployment/updates.md), [release evidence](release-process.md) |

## Structure: Diátaxis

Every page **MUST** serve exactly one of four purposes, and **MUST NOT** mix them.

| Mode | Answers | Voice | Lives under |
|---|---|---|---|
| **Tutorial** | "Get me running the first time" | Second person, imperative, guaranteed-to-work path | `getting-started/` |
| **How-to** | "Perform this task" | Imperative, goal-oriented, assumes competence | `deployment/`, `operations/`, `troubleshooting/` |
| **Reference** | "What exactly is this?" | Third person, declarative, exhaustive, dry | `ros2/`, `reference/`, `devices/`, `packages/` |
| **Explanation** | "Why is it built this way?" | Discursive, admits trade-offs and history | `architecture/`, `internals/` |

The most common violation in this project is **reference pages that drift into explanation**
— a topic table interrupted by three paragraphs on why the TCP seam exists. Move the prose to
`architecture/` and link to it.

A tutorial **MUST NOT** explain rationale beyond one sentence. A reference page **MUST NOT**
contain a numbered procedure. An explanation page **MUST NOT** be the only place a fact is
recorded.

## Required page shape

Every Markdown file under `docs/` **MUST** begin with YAML frontmatter:

```yaml
---
title: Communication Architecture
description: How the SBC and Pi exchange telemetry and commands over a single TCP socket, the line grammar, and why the two never share a ROS graph.
---
```

- `title` **MUST** identify the topic. The menu may use a shorter label within its section.
- `description` **MUST** be one sentence, **MUST** state what the page covers, and **MUST NOT**
  exceed roughly 200 characters. It is used for search and social previews.
- Use a single `# H1` naming the same subject. Put dates and historical status where readers landing directly will see them.
- Headings **MUST NOT** skip levels.

Every file **SHOULD** carry an SPDX identifier as the last line:

```markdown
<!-- SPDX-License-Identifier: Apache-2.0 -->
```

## Technical content: REP conformance

PatrolBot is a ROS 2 system. Where a ROS Enhancement Proposal defines a convention, the docs
**MUST** use it and **MUST NOT** invent a parallel vocabulary.

| REP | Binds |
|---|---|
| [REP-103](https://www.ros.org/reps/rep-0103.html) | Units (SI, metres, radians, seconds) and axis orientation (x forward, y left, z up). Every quantity in a table **MUST** carry its unit. |
| [REP-105](https://www.ros.org/reps/rep-0105.html) | Frame names and the `map` → `odom` → `base_link` chain. Frame names **MUST** be written exactly as published, in `code` formatting. |
| [REP-144](https://www.ros.org/reps/rep-0144.html) | Package naming. Package names **MUST** be written in their real underscored form (`patrolbot_bridge`, not "the bridge package" in a reference table). |
| [REP-149](https://www.ros.org/reps/rep-0149.html) | `package.xml` field names, when documenting manifests. |

Interface names **MUST** be fully qualified on first use in a reference table:
`geometry_msgs/msg/Twist`, not `Twist`.

## Normative language

Operational and configuration docs **MUST** use RFC 2119 keywords, capitalized, for anything
load-bearing. Any page using them **MUST** include the boilerplate paragraph from the top of
this page.

This matters more here than in most projects. PatrolBot carries settings that look like
removable defaults but prevent specific crashes. Prose advice gets deleted; a **MUST NOT**
does not:

!!! failure "Deletable"
    You should keep `base_shift_correction` set to False, since changing it has caused
    problems with TF during reconnects.

!!! success "Normative"
    `base_shift_correction` **MUST** remain `False` for this profile. The
    navigation YAML records a reconnect failure when scan timestamps predated
    the rebuilt transform cache with correction enabled.

Every load-bearing value **MUST** be documented with the failure it prevents, not merely its
value. If the failure mode is unknown, the value **MUST NOT** be described as load-bearing.

## Diagrams

- Diagrams **MUST** be Mermaid in fenced ```mermaid blocks, never images of text.
- Every diagram **MUST** be preceded or followed by prose carrying the same information.
  A diagram is an aid, never the sole record of a fact.
- Node labels **MUST** use real identifiers (`/cmd_vel_nav`, `patrolbot_hw_server`).

## Paths, hosts, and commands

- On-robot absolute paths **MUST** follow the layout the machine actually uses and **SHOULD**
  be introduced with the owning machine: "on the Pi, `/opt/patrolbot_ws`".
- Paths that vary by site (home directories, mount points, backup roots)
  **MUST** be identified as examples or source defaults. Keep private
  inventories and deployment credentials outside the site.
- Every command block **MUST** make clear which machine it runs on. Prefer a preceding
  sentence over a comment inside the block.
- Command blocks **MUST** be copy-pasteable: no leading `$`, no interleaved output. Output, when
  shown, goes in its own block.

## Cross-references

- Internal links **MUST** be relative Markdown paths to the `.md` file (`../ros2/topics.md`),
  so `mkdocs build --strict` catches breakage.
- A fact **SHOULD** have exactly one authoritative page. Other pages link to it rather than
  restating it. Restated facts drift independently — this is how the laser TF, the map
  resolution, and the launch mode each went stale.
- External standards **SHOULD** be linked on first reference.

## Section coverage

Keep the following questions reachable from the developer navigation.

| Section | Mode | Covers |
|---|---|---|
| Start Developing | Tutorial and how-to | Source ownership, installation, offline simulation, workspace, building |
| Architecture | Explanation | Overview, software, hardware, SBC↔Pi communication, execution and data flow |
| ROS 2 Reference | Reference | Nodes, topics, services, actions, parameters, launch system |
| Devices | Reference | Sensors, actuators, controllers, interfaces and [manuals](../reference/hardware-manuals.md) |
| Packages | Reference | Build, package and process ownership, including the SBC server |
| Safety | Reference + explanation | [Motion authorization](../safety/safety-chain.md), protective stops and recovery |
| Operations | How-to | Commissioned operation, supervision and verified shutdown |
| Troubleshooting | How-to | Symptom, failed boundary, evidence and recovery |
| Maintenance | How-to | Battery, clock, backup, image and log retention |
| Reference | Reference | Configuration ownership, wire grammar and implementation limits |
| Development | How-to | Coding standards, testing, profiling and map changes |
| Deployment | How-to | Robot deployment, Docker, network setup, remote operation, updates |
| Internals | Explanation | Component breakdown, startup sequence, state machines, legacy components |
| Contributing | How-to | Contributing, pull requests, releases, this page |
| Glossary, FAQ | Reference | Terms and recurring questions |
| Changelog | Reference | CalVer release history |

## Versioning and history

Use [CalVer](https://calver.org/) for documentation release entries
(`YYYY.MM`, then `.1`, `.2` within a month). This convention does not set
ROS package versions or prove deployment. Link [release evidence](release-process.md)
and describe the reader-visible change in the [changelog](../changelog.md).

For a design change, record the problem, decision, trade-off, affected
source and superseding behavior in [architecture decisions](../architecture/decisions.md).
Distinguish documented reasons from inference. Keep dated observations scoped
to their conditions. Preserve old paths and heading IDs when consolidating.
Replace an obsolete procedure with a labeled summary linking to the owner.
Use `search: {exclude: true}` for historical compatibility pages; link them
from the historical index or their topic.

## Adding a technical reference

Check the exact edition, publisher, revision, printed versus PDF numbering
and relevant section. Add these to the [manuals bibliography](../reference/hardware-manuals.md),
then link from the affected subsystem. Explain discrepancies with project
defaults or measured results. Keep original files, checksums and permission
records privately. Link to an authorized publisher; include a copy only
with established redistribution rights for that edition.

## Commits

Documentation commits **MUST** follow
[Conventional Commits](https://www.conventionalcommits.org/):

```text
docs(ros2): document the AUX telemetry section
docs: split the wire protocol out of communication-architecture
fix(docs): correct the laser frame roll value
```

- `docs:` for documentation-only changes. A scope **SHOULD** name the section.
- `fix(docs):` where a doc change corrects a factual error a reader could have acted on.
- Commits touching robot code follow the repository's existing style and are unaffected.

## Review checklist

A documentation change is ready when all of the following hold.

- [ ] Frontmatter has `title` and a one-sentence `description`; menu and heading identify the topic.
- [ ] The page serves exactly one Diátaxis mode.
- [ ] Source revisions, historical observations and installation evidence are distinct.
- [ ] Units and frame names conform to REP-103 and REP-105; message types fully qualified.
- [ ] Load-bearing values carry RFC 2119 keywords **and** the failure they prevent.
- [ ] Every command block states its machine and is copy-pasteable.
- [ ] Every diagram is Mermaid and is mirrored in prose.
- [ ] Facts are stated once and linked, not duplicated.
- [ ] [Build locally in strict mode](../development/workspace-setup.md#editing-this-documentation).
      Compare previous and new article paths and heading IDs. Resolve every internal
      link and fragment in generated HTML, including unlisted pages. Check pinned
      targets against both Git trees and syntax-check shell examples.
- [ ] In Chromium, follow the first run from home at desktop and phone widths.
      Try search, menu navigation, code scrolling and Mermaid zoom. Verify historical
      labels and inspect HTML, assets and search data for private details.
- [ ] Check `git diff --check`, new files and scope. Obtain affected robot and
      dashboard reviews and publication approval before the [Pages trigger](pull-request-process.md#merge-and-deploy).
      On release compare the served artifact and key deep links with the approved build.
- [ ] Commit message follows Conventional Commits.

<!-- SPDX-License-Identifier: Apache-2.0 -->
