# Project Charter

**Project:** Signals-to-Semantics ROS 2  
**Status:** Active Development  
**Current milestone:** M4 launch, rosbag2 replay, TF2 and RViz2 — In Progress; v0.3 Synthetic environment (M3) is Implemented
**Architecture authority:** [V3 amendment](DESIGN_SESSION_1_V3.md) to the [V2 baseline](DESIGN_SESSION_0_V2.md)

## Purpose

Signals-to-Semantics ROS 2 extends the existing
[Signals-to-Semantics research project](https://github.com/hariharan-c1/Signals_to_Semantics)
from an offline scenario-mining pipeline into a modular ROS 2
autonomous-driving scenario-intelligence platform. The extension preserves the
research system's traceability while introducing streaming inputs, physical risk
reasoning, event-triggered processing, ROS visualization, and source-independent
interfaces.

## Mission

Learn ROS 2 by delivering a working online scenario-intelligence system.
Observe ego and actor motion, detect events, rank actors by physical relevance
and preserve evidence for visualization, semantic reasoning and retrieval.

The project is a scenario-intelligence subsystem. It does not provide a complete
autonomous-driving stack.

## Objectives

- Establish stable ROS contracts for sensor, ego, actor, risk, event, scenario, and
  semantic information.
- Separate deterministic physical processing from ML and LLM processing.
- Support synthetic streams, rosbag2 replay, Gazebo and CARLA through the same
  downstream interfaces.
- Support ground-truth and perception actor providers without changing downstream
  risk and AI components.
- Distinguish offline-parity evaluation from causally valid online operation.
- Connect deterministic evidence, asynchronous cloud reasoning, storage and
  retrieval before comparing learned verification and S2/S3 ranking in M9.
- Build verifiable functionality incrementally, with measured rather than assumed
  performance.

## Current delivery boundary

### Implemented

- Approved architecture baseline.
- M0.1 repository documentation and governance foundation.
- v0.1 ROS 2 Foundation: Jazzy environment, colcon workspace, `EgoState v1`, C++
  publisher, Python subscriber, cross-language tests, and verified Ubuntu CI;
  see the [M1 acceptance record](tasks/M1_ROS_FOUNDATION.md).
- v0.2 Streaming Vehicle Core, accepted on 2026-12-28 on synthetic data: the M2.2 ego-state node and M2.3B–E braking detector
  are verified on macOS and Ubuntu 24.04 CI. The M2.4A rolling-history core is
  verified there too, and so are the M2.4B window message and node.
  [M2.4C](engineering-notes/M2_4C_ACCEPTANCE.md) is verified there too. See the
  [acceptance record](tasks/M2_STREAMING_VEHICLE_CORE.md#v02-acceptance-record).

### In Progress

- None. M3 starts with its own lesson and approval.

### Planned

- M3–M8: synthetic environment, launch, replay, TF2 and RViz2, physical risk and
  ranking, deterministic evidence, asynchronous reasoning, storage and retrieval,
  and online MVP acceptance.
- M9–M12: optional ML and thesis comparison, Gazebo, CARLA with perception,
  diagnostics, Docker, integrated evaluation and portfolio release.

## Stakeholders and roles

- **Product Owner — Hariharan Chandrasekaran:** goals, priorities, scope approval,
  and milestone acceptance.
- **Lessons and approvals** teaches, scopes work and reviews evidence with the owner.
- **Local implementation** handles approved edits, builds, tests and fixes.

Both chats use the [current handoff](MILESTONES.md#current-handoff) and
[repository instructions](../AGENTS.md). Publication requires explicit approval.

## Constraints

Local development targets an Apple M1 Pro MacBook Pro with 16 GB unified memory and
limited free storage. Large datasets, long raw recordings, unnecessary duplicate
environments, and large generated Git artifacts must be avoided. Local work covers
ROS 2, interfaces, C++, Python, TF2, rosbag2, RViz2, synthetic streams, tests, and
lightweight inference. CARLA, GPU perception, large experiments, and performance
evaluation are reserved for a future Linux/NVIDIA environment.

Docker is not a Day-1 dependency. Native behavior must be understood and tested
before containerization.

## Success principles

- Planned capabilities are never presented as implemented.
- Every spatial value has explicit frame ownership before physical risk processing.
- Invalid or non-applicable TTC is represented explicitly.
- Online processing never consumes future ground-truth samples.
- LLM failure or latency cannot stop physical processing.
- Tests assert meaningful outputs and tolerances, not only process startup.
- Architectural conflicts are reviewed rather than silently resolved in code.

## V1 non-goals

Full planning, full vehicle control, SLAM from scratch, a production localization
stack, full Autoware, training a custom large 3D detector, building a complete
sensor-fusion stack from scratch, rewriting GATv2 in C++, Kubernetes, and production
safety certification are outside V1.
