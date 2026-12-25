# Design Decisions

**Status:** The decisions below are accepted. Implementation evidence exists only where
the status column says so.

The [V3 amendment](DESIGN_SESSION_1_V3.md) governs changes to the
[V2 baseline](DESIGN_SESSION_0_V2.md). ADRs record the rationale and consequences.

## Decision index

| ADR | Decision | Status |
| --- | --- | --- |
| [ADR-001](adr/ADR-001-ros2-jazzy.md) | Use ROS 2 Jazzy as the foundation | Accepted; v0.1 Implemented |
| [ADR-002](adr/ADR-002-cpp-python-boundary.md) | Split deterministic streaming work from ML/data work across C++ and Python | Accepted; M1 proof Implemented; M2.2B C++ ego-state package locally unit-tested; M2.2D node-level ROS integration and the M2.3B–D C++ braking detector verified on macOS and Ubuntu 24.04 CI; broader boundary Planned |
| [ADR-003](adr/ADR-003-gt-vs-perception.md) | Support GT and perception actor providers through one common interface | Accepted; implementation Planned, starting with the M3 synthetic provider |
| [ADR-004](adr/ADR-004-online-vs-offline.md) | Separate offline-parity and causally valid online modes | Accepted; M2 ego-state and braking detection run causally; offline-parity mode and later online stages Planned |
| [ADR-005](adr/ADR-005-async-llm.md) | Keep LLM reasoning asynchronous and outside physical processing | Accepted; implementation Planned |
| [ADR-006](adr/ADR-006-remote-carla.md) | Develop on macOS first and run CARLA later in Linux/NVIDIA | Accepted; implementation Planned |
| [ADR-007](adr/ADR-007-standard-ros-interfaces.md) | Prefer standard ROS interfaces and limit custom messages | Accepted; M1 custom interface Implemented; M2.2B Odometry subscription implemented locally; M2.2D node-level ROS integration verified on macOS and Ubuntu 24.04 CI; other source integrations Planned |
| [ADR-008](adr/ADR-008-online-mvp.md) | Deliver an online MVP with deterministic detection and physics-based ranking | Accepted; braking detection Implemented; windows, risk, ranking, evidence and reasoning Planned |
| [ADR-009](adr/ADR-009-simulation-sources.md) | Start with synthetic sources and add Gazebo and CARLA later | Accepted, implementation Planned |
| [ADR-010](adr/ADR-010-braking-candidates.md) | Retain every duration-qualified braking candidate with velocity evidence | Accepted; M2.3B–D Implemented and verified on macOS and Ubuntu 24.04 CI; M2.3E signed standstill input verified locally; production calibration pending |

## Other approved architecture constraints

- The repository is a systems extension of the existing Signals-to-Semantics
  research pipeline and preserves its traceability.
- Downstream risk and AI components remain independent of CARLA-specific types.
- Spatial values own explicit frames and are normalized before physical risk
  calculations.
- Sensor and risk processing run continuously. Completed windows trigger
  evidence construction and asynchronous semantic analysis.
- M9 can compare the physical baseline with lightweight models and thesis methods.
- Native implementation and testing precede Dockerization.
- rosbag2 is a core replay, regression, and demonstration capability, but large bags
  are not committed.
- Packages are introduced incrementally instead of all at once.

## Change procedure

If implementation reveals a conflict, limitation, or materially better design:

1. Record the evidence and affected contract.
2. Stop any implementation that would silently diverge.
3. Propose a new or superseding ADR.
4. Review the impact on interfaces, packages, tests, roadmap, and documentation.
5. Obtain architecture approval before changing the contract or code.

Convenience alone is not a reason to bypass this procedure.
