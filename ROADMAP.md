# Roadmap

**Project status:** Active Development  
**Current milestone:** v0.2 Streaming Vehicle Core — In Progress

The [V3 amendment](docs/DESIGN_SESSION_1_V3.md) sets the milestone sequence.
See [milestones](docs/MILESTONES.md) for acceptance evidence and the current handoff.

## Status key

- **Implemented:** delivered in the repository and verified at its stated scope.
- **In Progress:** the current approved delivery focus.
- **Planned:** architecturally approved future work, not yet delivered.

## Foundation

### M0.1 — Repository Foundation — Implemented

Establish the public-facing project documents, architecture derivatives, task
specifications, ADRs, contribution rules, license, and repository hygiene. This
milestone creates no production code or ROS packages.

### v0.1 — ROS 2 Foundation — Implemented

- ROS 2 Jazzy environment
- colcon workspace
- C++ and Python ROS packages
- `sts_interfaces`
- first approved custom message
- cross-language publisher/subscriber
- build and basic test foundation
- CI baseline

## In Progress

### v0.2 — Streaming Vehicle Core — In Progress

The approved streaming contract and implementation evidence are in the
[M2 task](docs/tasks/M2_STREAMING_VEHICLE_CORE.md) and
[engineering note](docs/engineering-notes/M2_STREAMING_VEHICLE_CORE.md).
`sts_ego_state_cpp` and `sts_event_detector_cpp` are implemented and tested. v0.2 is
not complete until M2.4 and milestone acceptance are done.

- ego-state processing — implemented; node-level ROS integration verified on macOS and Ubuntu 24.04 CI
- streaming velocity, acceleration, and jerk — implemented; verified on macOS and Ubuntu 24.04 CI
- M2.3B–D braking candidate detection and `BrakeEvent v1` — implemented; verified on macOS and Ubuntu 24.04 CI
- M2.3E [standstill tolerance](docs/engineering-notes/M2_3E_STANDSTILL_TOLERANCE.md) — implemented; verified on macOS and Ubuntu 24.04 CI
- M2.4A [rolling ego history core](docs/engineering-notes/M2_4A_LESSON.md) — implemented; verified on macOS and Ubuntu 24.04 CI
- M2.4B [`ScenarioWindow` message and window ROS node](docs/engineering-notes/M2_4B_LESSON.md) — implemented; verified on macOS and Ubuntu 24.04 CI
- M2.4C [order, loss and latency through all three nodes](docs/engineering-notes/M2_4C_ACCEPTANCE.md) — implemented; verified on macOS, Ubuntu CI pending
- v0.2 acceptance — pending Ubuntu CI and owner confirmation

## Planned milestones

| Stage | Demonstration |
| --- | --- |
| M3 | A lightweight synthetic environment streams a vehicle cut-in and a control scenario. Expected answers stay in the test harness. |
| M4 | One launch starts the graph. Use TF2 to check frames, rosbag2 to replay the same inputs and RViz2 to inspect motion. |
| M5 | Rank actors by physical relevance using time-aligned motion and geometry. Show when TTC is inapplicable. |
| M6 | Link explanations to frozen evidence. Keep physical outputs available during cloud delays and failures. |
| M7 | Store scenarios and retrieve their measurements and semantic results by identity and query. |
| M8 | Demonstrate and verify the [online MVP](docs/DESIGN_SESSION_1_V3.md) end to end. |
| M9 | Compare lightweight ML and thesis methods with the physical baseline using comparable inputs and explicit time horizons. |
| M10 | Introduce Gazebo through source adapters. |
| M11 | Evaluate CARLA ground truth and perception using the common actor contract on Linux/NVIDIA. |
| M12 | Evaluate advanced AI, diagnostics, deployment, benchmarks, CI/CD and portfolio demonstrations. |

The [M2.3E note](docs/engineering-notes/M2_3E_STANDSTILL_TOLERANCE.md#downstream-implications)
records proposals for later contract reviews: an ego braking response and at least 3 s
of follow-up data in the M3 cut-in, and an actor-risk trigger at M5 for cut-ins without
braking. These proposals are not approved scope.

Native verification precedes Dockerization. Keep large simulation and GPU checks
separate from ordinary commit CI.
