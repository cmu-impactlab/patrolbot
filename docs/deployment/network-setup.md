---
title: Network setup
description: Check the hardware link, local ROS discovery and dashboard connections without competing for the controller.
---

# Network setup

<a id="the-sbc-pi-link"></a>

Trace each path independently. The addresses below are project defaults
or layout examples; verify the site's assignments before configuring hosts.

```mermaid
flowchart LR
    MCU["Base controller"] --- Relay["Serial relay"]
    SBC["SBC server"] -->|"local TCP 7000"| Relay
    Bridge["Pi hardware bridge"] -->|"dedicated TCP 7272"| SBC
    Bridge <-->|"host-local DDS"| Graph["Pi ROS roles"]
    Graph <-->|"DDS"| Web["Pi web bridge"]
    Web -->|"WSS /ws/robot"| Proxy["Dashboard proxy"]
    UI["Browser"] -->|"HTTPS and WSS /ws/ui"| Proxy
    Proxy -->|"backend :8000"| Server["Server"]
```

## Configure by boundary

<a id="ros-2-discovery-policy"></a>
<a id="remote-visualization"></a>
<a id="firewall-ports-summary"></a>

| Boundary | Configuration owner | Verify without taking ownership |
|---|---|---|
| Controller to SBC | Host serial relay owns the controller device. `systemd/start-server.sh` expects IPv4 loopback reachability on 7000. | Local listener and controller packet receipt are separate. Check host policy and ARIA logs. |
| SBC to Pi | `bridge_node.py` declares `server_ip` and `server_port` (defaults `10.0.0.1:7272`). Check configured overrides. | Assign distinct addresses on the dedicated subnet, verify link and route selection, avoid conflicting management routes. Check existing socket ownership and bridge session. |
| ROS on Pi | `docker/docker-compose.yml`: host networking and IPC, domain 0, `rmw_fastrtps_cpp`, `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`. | Observe from the same environment on the Pi. An empty laptop graph is expected. Do not widen DDS discovery to diagnose the web path. |
| Pi to server | `WEB_BRIDGE_SERVER_URL` targets `/ws/robot`; `WEB_BRIDGE_TOKEN` matches the device credential. | Confirm DNS, clock, certificate chain, WebSocket upgrade and device generation. This is outbound from the Pi. |
| Browser to server | Production nginx exposes 80/443, proxies to the internal server on 8000. Match public name, TLS certificate, allowed origin and OIDC callback. | Check HTTPS health, sign-in, `/ws/ui` snapshot and a new frame independently. |

The host OS owns interface names, persistent network configuration,
firewall rules and relay startup. Neither Compose nor the bridge provisions
those. Keep management access separate from the dedicated base link.

## When connectivity fails

<a id="checklist"></a>

Compare interface and routing state with the configured endpoint **before**
changing an address. A second TCP connection is not a harmless health probe:
the server expects a single hardware client. The bridge defaults to a 5 s
connect timeout, 3 s receive timeout and 3 s reconnect delay; distinguish
each from age-based sample rejection. A new hardware session can change
without a new odometry epoch. See [debugging](../development/debugging.md)
and [origin recovery](../internals/state-machines.md#amcl-and-origin-recovery).
