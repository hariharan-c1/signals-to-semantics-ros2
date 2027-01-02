# Roadmap

**Project status:** Active Development  
**Current milestone:** M4 launch, rosbag2 replay, TF2 and RViz2 — In Progress; v0.3 Synthetic environment (M3) is Implemented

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

### v0.2 — Streaming Vehicle Core — Implemented

The approved streaming contract and implementation evidence are in the
[M2 task](docs/tasks/M2_STREAMING_VEHICLE_CORE.md) and
[engineering note](docs/engineering-notes/M2_STREAMING_VEHICLE_CORE.md).
The product owner accepted v0.2 on 2026-12-28, on synthetic data. The
[acceptance record](docs/tasks/M2_STREAMING_VEHICLE_CORE.md#v02-acceptance-record)
lists what it does not show.

- ego-state processing — implemented; node-level ROS integration verified on macOS and Ubuntu 24.04 CI
- streaming velocity, acceleration, and jerk — implemented; verified on macOS and Ubuntu 24.04 CI
- M2.3B–D braking candidate detection and `BrakeEvent v1` — implemented; verified on macOS and Ubuntu 24.04 CI
- M2.3E [standstill tolerance](docs/engineering-notes/M2_3E_STANDSTILL_TOLERANCE.md) — implemented; verified on macOS and Ubuntu 24.04 CI
- M2.4A [rolling ego history core](docs/engineering-notes/M2_4A_LESSON.md) — implemented; verified on macOS and Ubuntu 24.04 CI
- M2.4B [`ScenarioWindow` message and window ROS node](docs/engineering-notes/M2_4B_LESSON.md) — implemented; verified on macOS and Ubuntu 24.04 CI
- M2.4C [order, loss and latency through all three nodes](docs/engineering-notes/M2_4C_ACCEPTANCE.md) — implemented; verified on macOS and Ubuntu 24.04 CI

### v0.3 — Synthetic environment (M3) — Implemented

The product owner accepted M3 on 2027-01-01.

- `ActorState v1` and `ActorStateArray v1` — verified on macOS and Ubuntu 24.04 CI
- a source node with a cut-in and two control scenes — verified on macOS and Ubuntu 24.04 CI

The target of zero odometry loss at 20 Hz is not met and moves to the start of M4.
See the [lesson](docs/engineering-notes/M3_LESSON.md) and the
[results](docs/engineering-notes/M3_ACCEPTANCE.md).

### M4 — Launch, recording, replay, TF2 and RViz2 — In Progress

- M4.1 [no silent loss and a clear start](docs/engineering-notes/M4_1_ACCEPTANCE.md) — verified on macOS and Ubuntu 24.04 CI
- M4.2 [one launch command, recording and replay](docs/engineering-notes/M4_2_ACCEPTANCE.md) — verified on macOS and Ubuntu 24.04 CI
- M4.3 [TF2 and RViz2](docs/engineering-notes/M4_3_ACCEPTANCE.md) — built and tested locally on macOS

## Planned milestones

| Stage | Demonstration |
| --- | --- |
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
