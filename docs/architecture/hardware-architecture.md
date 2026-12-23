---
title: Hardware Architecture
description: The PatrolBot drive base, embedded controller, ARIA device paths and charger, with manufacturer specifications separated from project evidence.
---

# Hardware architecture

<a id="the-pioneer-patrolbot-sh-base"></a>

The Pioneer PatrolBot-SH is a differential-drive base. Driving both wheels together
translates the robot; different wheel speeds turn it. Three processors matter when
tracing that motion: the **microcontroller** runs the motor control loop, the **SBC**
owns access to it, and the **Pi** decides what motion to request.

## Hardware topology

<a id="ownership-what-is-attached-to-which-machine"></a>
<a id="the-sick-lms-200-laser"></a>
<a id="the-two-compute-units"></a>
<a id="sbc-main-pc"></a>
<a id="raspberry-pi"></a>

```mermaid
flowchart TB
    Pad["USB gamepad receiver"] --> Pi["Raspberry Pi 5"]
    Pi <-->|network · TCP 7272| SBC["Onboard computer · ARIA"]
    Laser["Front laser · SICK LMS-200"] -->|serial readings| SBC
    SBC <-->|local relay to serial port| MCU["Base microcontroller · µARCS"]
    MCU -->|motor control| Wheels["Left and right drive wheels"]
    Wheels -->|encoders| MCU
    Sensors["Rear sonar and bumper switches"] --> MCU
    Gyro["Analog gyro · vendor design"] -.-> MCU
    Stop["Emergency stop"] -->|status| MCU
    Dock["Dock plates"] --> Charger["Onboard charging system"]
    Charger --> Pack["Battery pack"]
    Charger <-->|command and state| MCU
    Pack -->|voltage| MCU
```

This is a functional view, not a wiring diagram. In particular, the E-stop arrow
shows reported state, not the electrical isolation circuit. The dashed gyro path
depends on the fitted hardware and firmware settings.

## From the wheels to ARIA

The [manufacturer guide, Ch. 9, pp. 57–60](../reference/hardware-manuals.md#guide)
describes the controller packets. **µARCS** is the embedded firmware.
It drives the motors, reads wheel encoders,
samples sonar and reports state in server information packets (SIPs). It can combine
wheel and gyroscope readings to estimate position and heading. That estimate is
relative to a local origin; it cannot place the robot in a building by itself.

**ARIA** is the C++ library used by `patrolbot_server` on the SBC. `ArRobotConnector`
reaches the controller through a local serial relay. `ArLaserConnector` handles
the laser separately. Losing scanner data is therefore possible while the controller
is still reporting. The server reads ARIA pose and velocity, converts millimetres and
degrees to metres and radians, and sends them over the [Pi link](communication-architecture.md).
The Pi does not parse µARCS packets.

In the reverse direction, the server checks a requested velocity before calling
ARIA's translation and rotation setters. It checks directional bumper contact as
well as motor, laser, dock and fault state. A ROS stop request, a software motor
disable and the physical emergency stop are different mechanisms.

## What is known about this base?

Manufacturer specifications describe a third-generation product. A parameter file
describes how software models a robot. A recorded reading describes one session.
Use the right one for the question:

| Item | Manufacturer design | Project evidence and consequence |
|---|---|---|
| Chassis | Two driven wheels, four casters; 589 × 483 mm body length × width. Maximum translation 1.8 m/s and rotation 300°/s. | `ros2_ws/src/patrolbot-launch/patrolbot-sh.p` lists 510 × 425 mm and different velocity fields. Neither source establishes today's swept footprint or permitted speed. Use the configured costmaps and [drive checks](software-architecture.md#the-cmd_vel-arbitration-chain) when reading code. |
| Encoder and gyro | One quadrature encoder per drive wheel; optional controller-side fusion of analog gyro data. | A 2026-08-11 observation recorded `HasGyro=0`, `GyroType=2`. The report interpreted the latter as controller fusion and the former as a derived flag. This neither proves gyro absence nor supplies a separate ROS IMU stream. Current calibration is unknown. |
| Front laser | A forward range finder measures a plane, not the entire volume in front of the base. | The project targets a SICK LMS-200. ROS accounts for the inverted scan with a [static transform](software-architecture.md#the-tf-tree). The transform is a configured mounting assumption. |
| Rear sonar | Four rear units in the guide. | The generic profile defines 16 slots. In the **2026-07-29** capture recorded in `undock_profile.conf`, only indices **11, 12 and 13** updated. The file notes a rear-right coverage gap. Reporting indices do not establish the number installed or working now. |
| Bumpers | Contact switches provide discrete indications. | The same capture underlies the front and rear masks. A docked robot need not keep a front switch pressed. An open switch alone cannot establish clearance. |

## Battery and charging

<a id="network-and-power"></a>

The [guide, §6.3, pp. 26–27](../reference/hardware-manuals.md#guide)
describes two 12 V sealed lead-acid batteries in series. The specification
sheet lists a nominal 24 V, 20 Ah pack. Those ratings do not measure remaining capacity.
At the dock, plates supply the onboard charger and an electromagnet maintains engagement.
µARCS reports charge state on supporting firmware. The SBC combines charge and voltage
evidence over time; the Pi receives battery and dock state separately.

Three operations are easy to confuse:

- **Release charging** can send µARCS command 68 with argument zero. The standalone
  request keeps the motors disabled. It does not move the robot away.
- **Undock** reserves motion for a guarded departure. The SBC owns separation,
  including rear sensing and displacement checks. The managed path then hands the
  turn to the Pi; controller-initiated departure uses an SBC turn. Managed departure
  does not require an AMCL refresh.
- **Dock automatically** would require an active docking server. The project
  supplies a plugin and parameters, but the standard navigation launch omits that
  server. A pose near the dock does not confirm charging.

## Sources and verification limits

- [Research PatrolBot 3rd Generation User's Guide](../reference/hardware-manuals.md#guide), Rev. A,
  24 January 2012, printed pp. 26–27 (power and dock), 32 (sonar), 53–54
  (specifications), 57–59 (ARIA and SIPs), 67–70 (motion and contact),
  72–73 (gyro) and 75 (charging). The guide is a separate manufacturer document.
- [Autonomous Research PatrolBot, PTLB Rev. A](../reference/hardware-manuals.md#ptlb),
  *Operation* and *Power*. Product options are not an inventory of this installation.
- [Robot sources](overview.md#source-revisions): `hardware/patrolbot_hw_server/`
  contains `patrolbot_server.cpp`, `protocol.cpp`, `undock.cpp` and `undock_profile.conf`.
  Compare `ros2_ws/src/patrolbot_navigation/config/nav2_params.yaml` with
  `ros2_ws/src/patrolbot_navigation/launch/patrolbot_navigation_launch.py` for configured
  versus launched capabilities.

Installed firmware revision, serial settings, power wiring, sensor alignment and
physical stopping performance require current hardware evidence.
