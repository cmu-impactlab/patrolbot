---
title: Historical tuning readback notes
description: Record the design of independent ROS parameter observations.
search:
  exclude: true
---

# Historical tuning readback notes { #live-observations-and-desired-tuning-are-separate }

This historical engineering note records the separation between observations
and saved configuration. For current behavior, see
[configuration ownership](reference/configuration.md#startup-versus-readback)
and [dashboard readback](deployment/remote-operation.md#reset-and-readback).

The snapshot's independent `readback` member can report ROS observations before
store initialization. It carries `source: "ros_parameters"`, `age_s`,
`hardware_session_generation`, logical-ID `values` and final smoother `limits`.
The observer queries only source nodes in the reviewed registry. Missing values
remain null. Freshness starts at the beginning of the query batch and is scoped
to the hardware session. Out-of-policy drift can be
displayed as evidence while the [motion policy](safety/safety-chain.md) still
sets the ceiling.

The bridge uses a retained worker for synchronous observation waits and policy
disk validation so overlapping polls cannot starve executor threads needed for
ROS replies. Read requests consume the cached observations without triggering
another disk refresh. The bridge joins the worker before ROS node teardown.

An observation alone cannot set `active_known`. That status requires fresh
verification of the committed revision, its generated digest and the running
parameters. Review `tuning_readback.py` and `tuning_service.py` in the bridge
package and the cases in `test_tuning_parameter_readback.py` and
`test_tuning_service.py`.
