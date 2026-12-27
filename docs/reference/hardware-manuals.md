---
title: Hardware Manuals and Technical References
description: Find manufacturer guide sections, PatrolBot specifications and ARIA references by edition and subject.
---

# Hardware Manuals and Technical References

Use the manufacturer documents for **original hardware specifications**.
Use the [paired sources](../architecture/overview.md#source-revisions) for
software behavior. To determine what is fitted, calibrated or enabled on
a particular robot, compare its identity, wiring, firmware and measured
readback with both. Page numbers below are printed pages; the guide's
front matter precedes page 1.

## Research PatrolBot 3rd Generation User's Guide { #guide }

**Adept MobileRobots / Adept Technology, Inc. · Rev. A · 24 January 2012.**
The revision page also identifies “via 10247-000 Rev. B”. This is the
third-generation product guide, not the current software release.
Use it for physical layout, onboard controls, maintenance, µARCS packets
and the original charging mechanism.

| Question | Where to look | Project interpretation |
|---|---|---|
| Which stop or supply is being discussed? | Ch. 2, pp. 7–10; §5.2, p. 17; §6.4, pp. 28–29 | Controller flags, software disable and physical isolation are different. Verify actual wiring and reset behavior locally. |
| What is connected to the base? | Ch. 5, pp. 17–24; Appendix A, p. 85 | The original I/O bays and internal connections do not document the Pi, its gamepad or the project relay. |
| What maintains charging contact? | §6.3, pp. 26–27; Ch. 9, pp. 64 and 75 | Command 68 requests a charger change. The [observer](../internals/state-machines.md#charging-and-the-dock-observer) uses more than a charge bit. Release is not separation. |
| Which ranges and sensors exist? | §§6.6–6.7, p. 32; §8.2, p. 54 | Four rear sonar units in the specification, sixteen model slots, three selected indices (11–13). Neither the model nor a historical capture proves current coverage. |
| What size is the base? | §8.1, pp. 51–53; §8.2, pp. 53–54 | Body 589 × 483 mm versus the project profile's 510 × 425 mm. Measure payload overhang and swept footprint separately. |
| Where do position and flags originate? | Ch. 9, pp. 57–60, 68–70 and 72–73 | SIP data and possible gyro fusion precede ARIA. The August 2026 readback does not identify a separate ROS IMU or establish current gyro configuration. |
| Where is physical maintenance described? | Ch. 7, pp. 35–50 | Use the matching hardware revision for service work. [Software upkeep](../maintenance/upkeep.md) covers a different layer. |

## Autonomous Research PatrolBot { #ptlb }

**Adept MobileRobots, LLC / Adept Technology, Inc. · 09366-PTLB Rev. A ·
©2011.** Two-page product specification sheet. Page 1 covers construction,
operation, differential drive, power, batteries, interfaces and available
packages. Page 2 shows dimensions, accessory options and bundled software.

- The original 1.8 m/s and 300°/s maxima are not project operating limits.
  The ordinary Pi envelope is 0.30 m/s and 0.70 rad/s in magnitude. The SBC
  independently rejects above 0.30 m/s or 1.20 rad/s. See [drive limits](../devices/actuators.md#scalability--tuning-notes).
- Nominal 24 V, 20 Ah lead-acid ratings are not a measured capacity or
  state-of-charge estimate. The guide lists 51 mm body clearance; the sheet
  labels 4.7 cm ground clearance. Verify the relevant physical datum and
  loaded robot rather than using either as a navigation threshold.
- Package options include different sensors and software. A listed camera,
  original navigation suite or automatic recharge capability does not imply
  a ROS camera stream or an active automatic docking server.

## ARIA and controller references { #aria }

The following are from an archived **Adept MobileRobots ARIA** distribution
(Linux 2.9.4, 25 January 2018; Omron Adept Technologies credit in the SDK).
They describe the library and examples, not proof of the installed SBC SDK.

| Reference and revision | Contents and relevance |
|---|---|
| *ARIA Developer's Reference Manual*, 2.9.4, `docs/index.html` in the SDK | `ArRobot`, `ArRobotConnector` and `ArLaserConnector`: robot state, units and device access. The [C++ server](../packages/patrolbot_hw_server.md) converts these readings for the Pi. |
| *ArNetworking*, generated reference `dev20180125`, `ArNetworking/docs/index.html` | Networking library classes and examples. The SBC links ArNetworking, but TCP 7272 uses the project's [line protocol](wire-protocol.md), not a generic SDK client. |
| *ARIA Installation Instructions*, `INSTALL.txt`, in 2.9.4 | Compiler, headers and library installation. Compare with the [SBC Makefile assumptions](../getting-started/building.md#sbc-server); verify target ABI independently. |
| *ARIA 2.9.4 — Summary of command line options* and *ArNetworking 2.9.4 — Summary of command line options* | Connection defaults and argument handling. Compare actual startup arguments with the relay wrapper, not an SDK example. |
| *Robot parameter file*, `params/patrolbot-sh.p`, `ConfigVersion 2.0` | Geometry, laser orientation and sonar slots. Compare the [project copy](https://github.com/cmu-impactlab/patrolbot/blob/f0ab9ee72b3a341d11c8343b275c774dd23a0a4d/ros2_ws/src/patrolbot-launch/patrolbot-sh.p) with the installed configuration; model defaults are not a sensor census. |
| *Using the Python Wrapper for ARIA*, `pythonExamples/README.pdf`, no separate revision marked | Wrapper and connection examples (pp. 1–2), API differences and rebuild notes (pp. 5–6). This historical binding is not used by the Pi's Python TCP bridge. |
| *Pioneer Robot External Mode*, `Simulink_External_Mode.docx`, no separate revision marked | Bundled legacy Simulink/Windows workflow; no corresponding runtime in the reviewed launch. The document does not identify a separate publisher. |

## Access and permissions

For publisher assistance use the [OMRON Robotics resource center](https://robotics.omron.com/resources/)
and quote the exact title and revision. This is a catalog contact point;
an official direct download for these editions has not been verified.
Use an authorized copy for page lookup. The guide requires prior written
approval for reproduction, and the sheet reserves all rights. No separate
permission to republish the archived reference materials was established.
This library provides citations rather than hosting copies.
