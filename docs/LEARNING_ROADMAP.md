# Learning Roadmap

**Status:** M1 foundation learning complete; M2 streaming learning In Progress;
later milestone learning remains Planned.

The project is intended to demonstrate understanding as well as produce software.
Implementation is not complete until the product owner understands the important
design and engineering decisions.

## v0.1 — ROS 2 foundations

**Learning status:** Complete through M1.4 and M1 closure, including installed-process
integration testing, macOS workarounds, locked Ubuntu CI, and accepted results.

Completed-work reference through M1 closure:
[M1 ROS 2 Foundation engineering note](engineering-notes/M1_ROS2_FOUNDATION.md).

- ROS 2 Jazzy concepts and environment structure.
- colcon workspaces and package boundaries.
- standard versus custom ROS interfaces.
- interface generation in `sts_interfaces`.
- `rclcpp` and `rclpy` node fundamentals.
- cross-language serialization and topic communication.
- introductory QoS compatibility.
- unit/integration testing and CI foundations.

## v0.2-v0.4 — Deterministic streaming systems

**Learning status:** v0.2 In Progress through M2.2B local ego-state implementation
and estimator unit verification, plus M2.2D node-level ROS integration testing.
v0.3-v0.4 Planned.
Current reference:
[M2 Streaming Vehicle Core engineering note](engineering-notes/M2_STREAMING_VEHICLE_CORE.md).

- streaming velocity, acceleration, jerk, and rolling state.
- explicit numerical validity and tolerance-based tests.
- event detection and configurable scenario windows.
- relative geometry, TTC, THW, DCA, and trajectory interaction.
- TF2 frame ownership, transform timing, and sensor frames.
- rosbag2 recording, replay, compression, and regression testing.
- RViz2 as an engineering-debugging interface.

## v0.5-v0.6 — Perception and simulation

**Learning status:** Planned.

- `sensor_msgs/Image`, `CameraInfo`, and `PointCloud2`.
- camera calibration and projection.
- pretrained detection rather than large-model training from scratch.
- camera/LiDAR or depth association and 3D localization.
- tracking, Kalman filtering, velocity estimation, and uncertainty.
- CARLA adapters and source-independent ROS contracts.
- GT-vs-perception evaluation on Linux/NVIDIA.

## v0.7-v0.8 — Research pipeline integration

**Learning status:** Planned.

- feature-contract mapping from `ScenarioWindow` to thesis inputs.
- S2 actor representations and S3 GATv2 inference.
- Top-K actor responsibility ranking.
- domain-shift evaluation across AV2, simulation, and perception-derived features.
- S4 deterministic evidence and traceability.
- asynchronous S5 reasoning, failure isolation, and latency measurement.

## v0.9-v1.0 — Knowledge platform and delivery

**Learning status:** Planned.

- PostgreSQL/pgvector scenario storage.
- semantic retrieval and reranking.
- diagnostics, health, latency, throughput, and dropped-message measurement.
- native-first integration followed by purposeful Dockerization.
- layered CI/CD, manual GPU validation, benchmarks, demos, and release evidence.

## Recurring engineering method

For each significant feature:

```text
UNDERSTAND -> DESIGN -> SPECIFY CONTRACT -> LEARN REQUIRED CONCEPTS
-> WRITE PSEUDOCODE -> IMPLEMENT -> BUILD -> TEST -> REVIEW -> EXPLAIN -> COMMIT
```

Learning artifacts should clarify why a design is correct, which assumptions it
makes, how it is tested, and how it differs between offline-parity and online use.
