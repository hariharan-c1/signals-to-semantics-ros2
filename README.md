# Signals-to-Semantics ROS 2

**Status:** Active Development  
**Current milestone:** M4 launch, rosbag2 replay, TF2 and RViz2 — In Progress; v0.3 Synthetic environment (M3) is Implemented\
**Next planned milestone:** M5 actor risk and relevance ranking\
**Implementation state:** M1 foundation, M2.2 ego-state node, M2.3B–E braking detector, M2.4A rolling-history core and M2.4B window message and ROS node verified on macOS and Ubuntu 24.04 CI. The 20 Hz reference load gates are verified locally on macOS.

Signals-to-Semantics ROS 2 is a systems extension of the Master's thesis project
[Signals-to-Semantics](https://github.com/hariharan-c1/Signals_to_Semantics).
The research project established an offline, traceable pipeline for turning vehicle
signals into ranked actors, deterministic evidence, semantic explanations, and
retrievable scenarios. This repository is building the ROS 2 architecture needed
to apply that intelligence to recorded and simulated autonomous-driving streams.

The goal is an autonomous-driving **scenario-intelligence subsystem**: it observes
ego and surrounding actors, computes physical risk, detects safety-relevant events,
and enriches frozen scenario windows with deterministic evidence and semantic
reasoning. The immediate goal is a working online demonstration at M8. It is not a
planner, controller, or complete autonomous-driving stack.

## Target system

The following system is the target architecture. The delivery record below
describes the verified components. The complete system remains Planned.

```text
Synthetic streams / replay / later Gazebo and CARLA adapters
        -> normalized EgoState + ActorStateArray
        -> continuous physical risk and actor relevance
        -> braking trigger + rolling history -> frozen ScenarioWindow
        -> deterministic evidence -> immediate visualization and storage
        -> asynchronous cloud reasoning -> searchable scenario knowledge
```

The online MVP uses physics-based actor ranking. M9 can compare this baseline
with lightweight ML and the thesis S2/S3 models.

The physical pipeline remains independent of the LLM. Semantic enrichment is
asynchronous and must never block risk calculation, event detection, visualization,
or immediate storage.

## Delivery status

| State | What it means here |
| --- | --- |
| **Implemented** | Approved architecture baseline, M0.1 repository documentation foundation, and v0.1 ROS 2 Foundation: Jazzy environment, colcon workspace, approved `EgoState v1` interface, C++ publisher, Python subscriber, tests, and Ubuntu CI. v0.2 Streaming Vehicle Core, accepted on 2026-12-28 on synthetic data: the ego-state node, M2.3B–E braking detector and M2.4A rolling-history core are verified on macOS and Ubuntu CI. The M2.4B window message and ROS node are verified there too. [M2.4C](docs/engineering-notes/M2_4C_ACCEPTANCE.md) is verified on macOS and Ubuntu CI and independently reviewed. See the [acceptance record](docs/tasks/M2_STREAMING_VEHICLE_CORE.md#v02-acceptance-record) for its limits. v0.3 synthetic environment (M3), accepted on 2027-01-01: a source node plays a cut-in and two control scenes, verified on macOS and Ubuntu CI. Known limitation: odometry samples can be lost at 20 Hz, which M4 revisits first. See the [results](docs/engineering-notes/M3_ACCEPTANCE.md). |
| **In Progress** | M4. Step M4.1 makes short pauses of a node harmless and lets a scene start only when all listed receivers are there. Verified on macOS and Ubuntu CI. See the [results](docs/engineering-notes/M4_1_ACCEPTANCE.md). Step M4.2 plays, records, replays and compares a scene with one command each. Verified on macOS and Ubuntu CI. See [how to use it](docs/engineering-notes/M4_2_ACCEPTANCE.md). Step M4.3 shows scenes in RViz2, also two recordings side by side. Tested locally on macOS, not yet on Ubuntu CI. See [the results](docs/engineering-notes/M4_3_ACCEPTANCE.md). |
| **Planned** | M5 physical risk and ranking, M6 evidence and asynchronous reasoning, M7 storage and retrieval, M8 online MVP. M9–M12 cover the optional ML comparison, Gazebo, CARLA with perception, and the portfolio release. See the [roadmap](ROADMAP.md). |

The three implemented M1 ROS packages are `sts_interfaces`,
`sts_contract_publisher_cpp`, and `sts_contract_subscriber_py`. C++ → Python
communication is automatically regression tested with `launch_pytest` and verified
locally on macOS arm64 and in GitHub Actions on Ubuntu 24.04. Linux CI built all
three packages and reported **23 tests, 0 errors, 0 failures, 1 skipped** (the
documented cppcheck tooling skip). See the [M1 acceptance record](docs/tasks/M1_ROS_FOUNDATION.md).

Those M1 nodes exchange and validate a synthetic canonical payload. M2.2B adds
`sts_ego_state_cpp`, containing `EgoKinematicsEstimator` and `EgoStateNode`, following
the [M2 task](docs/tasks/M2_STREAMING_VEHICLE_CORE.md) and
[engineering note](docs/engineering-notes/M2_STREAMING_VEHICLE_CORE.md). The package
has passed estimator unit tests and installed-node ROS integration checks with
synthetic odometry on macOS and Ubuntu CI.

M2.3B adds a ROS-independent C++17 library in `sts_event_detector_cpp`.
The [detector report](docs/engineering-notes/M2_3B_BRAKING_CANDIDATES.md)
compares synthetic event coverage and timing. The [walkthrough](docs/engineering-notes/M2_3B_LESSON.md)
traces one short brake through the code. [M2.3C](docs/engineering-notes/M2_3C_ROS_ADAPTER.md)
connects that core to ROS 2 and verifies BrakeEvent publication over DDS.
[M2.3D](docs/engineering-notes/M2_3D_ROS_ACCEPTANCE.md) verifies source-time replay
behavior, boundary cases, local latency and delivery limits.
[M2.3E](docs/engineering-notes/M2_3E_STANDSTILL_TOLERANCE.md) accepts small negative
readings at standstill so that braking to a full stop is captured.
[M2.4A](docs/engineering-notes/M2_4A_LESSON.md) adds `sts_window_manager_cpp`, a library
that keeps a bounded ego history and freezes the samples around each brake.
[M2.4B](docs/engineering-notes/M2_4B_LESSON.md) publishes them as `ScenarioWindow` messages
from a ROS node. The complete online MVP remains Planned. See the
[current handoff](docs/MILESTONES.md#current-handoff).

## Development strategy

Development starts locally on an Apple M1 Pro MacBook Pro with 16 GB unified
memory. The intended macOS stage targets repository development, ROS 2 interfaces,
C++ and Python, TF2, rosbag2, RViz2, synthetic streams, tests, and lightweight
inference. Each capability becomes implemented only after it has been built and
verified. The local machine will not be forced to host an unsupported or impractical
CARLA server.

A later Linux/NVIDIA phase will add the CARLA server, GPU perception, full
integration tests, large simulation experiments, and performance evaluation. Git
provides continuity between the two environments. Docker is planned only after
native behavior is understood and tested.

## Operating modes

- **Replay and simulation sources** feed common ROS interfaces; downstream logic
  must not depend directly on CARLA types.
- **Ground-truth and perception actor modes** both publish the same normalized
  `ActorStateArray` contract.
- **Offline-parity mode** may use complete recorded windows for thesis regression.
- **Online mode** uses only present and past information; it must never consume
  future ground-truth trajectory samples.

## Documentation

- [End-to-end project overview for AI collaborators](docs/PROJECT_OVERVIEW_FOR_AI.md)
- [V3 architecture amendment](docs/DESIGN_SESSION_1_V3.md) and [V2 baseline](docs/DESIGN_SESSION_0_V2.md)
- [Project charter](docs/PROJECT_CHARTER.md)
- [Derived architecture guide](docs/ARCHITECTURE.md)
- [Package map](docs/PACKAGE_MAP.md)
- [ROS interface specification](docs/ROS_INTERFACE_SPEC.md)
- [ROS graph](docs/ROS_GRAPH.md)
- [TF tree](docs/TF_TREE.md)
- [QoS policy](docs/QOS.md)
- [Online versus offline modes](docs/ONLINE_VS_OFFLINE.md)
- [Design decisions and ADRs](docs/DESIGN_DECISIONS.md)
- [Testing strategy](docs/TESTING.md)
- [Milestones](docs/MILESTONES.md)
- [Learning roadmap](docs/LEARNING_ROADMAP.md)
- [Interview notes](docs/INTERVIEW_NOTES.md)
- [Release roadmap](ROADMAP.md)
- [Contribution guide](CONTRIBUTING.md)

## Explicit V1 non-goals

V1 does not attempt full planning or vehicle control, SLAM from scratch, a
production localization stack, full Autoware, custom large 3D-detector training, a
complete sensor-fusion stack from scratch, a C++ rewrite of GATv2, Kubernetes, or
production safety certification.

## Authorship

I'm Hariharan Chandrasekaran. Commits shown as "czhari" are also mine, from my
second account. I set the goals, scope and acceptance criteria and approve each
milestone.

## License

This repository is licensed under the [MIT License](LICENSE).
