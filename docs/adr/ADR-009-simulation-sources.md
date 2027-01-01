# ADR-009: Stage Simulation Sources Behind Shared ROS Contracts

- **Status:** Accepted by the product owner
- **Decision scope:** Simulation sources and development sequence
- **Implementation status:** M3 synthetic source implemented and verified on macOS and Ubuntu 24.04 CI on 2027-01-01; later sources Planned
- **Authority:** [Architecture V3](../DESIGN_SESSION_1_V3.md)

## Context

The Apple M1 Pro development environment supports learning and testing ROS 2
independently of the long-term CARLA/perception stack. A small controlled input
source can establish an online end-to-end baseline before simulator integration.

## Decision

1. M3 introduces a lightweight synthetic environment that emits timestamped ego
   and actor state streams for a cut-in scenario and a negative control.
2. M4 integrates launch, TF2, rosbag2 recording/replay, and RViz2 with those streams.
3. M10 introduces Gazebo after online MVP acceptance and the optional ML stage.
4. M11 integrates CARLA and perception on Linux/NVIDIA, consistent with
   [ADR-006](ADR-006-remote-carla.md).

All stages use source-independent ROS contracts. Synthetic and simulated
ground-truth actors are providers of the common `ActorStateArray`; perception
publishes that same interface as established by
[ADR-003](ADR-003-gt-vs-perception.md). Ego sources use standard Odometry as
specified by the [M2 task](../tasks/M2_STREAMING_VEHICLE_CORE.md).
Simulator-specific representations stay inside source adapters.

## Consequences

- The synthetic environment provides known reference motion and a repeatable
  control for downstream correctness and online causality tests. Simulator and
  perception fidelity are evaluated at their respective later stages.
- The same downstream graph processes compatible live or recorded inputs with
  explicit source timestamps, frame ownership, identity, validity, and QoS.
- Gazebo extends simulation practice. CARLA remains the long-term autonomous-driving
  simulation environment for ground-truth and perception evaluation.
- This amendment extends V2 sections 5, 6, 19, and 26. Replay and the original
  actor-mode contract continue to apply.
- The synthetic trajectory and timing specifications, source adapter contracts,
  Gazebo environment, and CARLA/perception integration details require review at
  their respective milestones.
