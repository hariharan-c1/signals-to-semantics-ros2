# Signals-to-Semantics ROS 2 — Project Handoff

This document is a high-level project brief for a new AI assistant or collaborator. It summarizes the approved design, development process, current implementation, and next work as of **2026-12-25**. The Git repository is the source of truth; this brief is an entry point, not a replacement for the specifications it links to. For live status, always check the [current handoff](MILESTONES.md#current-handoff).

## 1. Project in one paragraph

Signals-to-Semantics ROS 2 extends the existing Signals-to-Semantics research pipeline from offline scenario mining into a modular ROS 2 autonomous-driving **scenario-intelligence subsystem**. It is intended to ingest synthetic, recorded, or simulated vehicle data, build a time-aligned representation of the ego vehicle and nearby actors, detect safety-relevant events, calculate physical risk, rank actors by physical relevance, and turn completed event windows into deterministic evidence and semantic explanations. Results are intended for visualization, storage, and retrieval. It is not a complete autonomous-driving stack and does not plan, control, or certify a vehicle.

## 2. Current goal: an online, physics-first MVP

The [V3 amendment](DESIGN_SESSION_1_V3.md) sets the immediate goal: **learn ROS 2 by delivering a working online scenario-intelligence demonstration at M8**, and optimize it afterwards. V3 changed three things in the earlier V2 plan:

| Topic | V2 plan | V3 decision |
| --- | --- | --- |
| Actor ranking | Reuse the thesis S2/S3 GATv2 models in the first integration | Transparent physics-based ranking first; learned S1 and S2/S3 are optional comparisons at M9 ([ADR-008](adr/ADR-008-online-mvp.md)) |
| Data source | Replay and CARLA | A lightweight synthetic source first (M3), then replay (M4), Gazebo (M10), and CARLA (M11) ([ADR-009](adr/ADR-009-simulation-sources.md)) |
| Order | Releases v0.3–v1.0 | Milestones M3–M12, with the online MVP at M8 |

The MVP must launch a synthetic cut-in and a negative control, detect the event, freeze a window, rank actors, build evidence, complete one asynchronous cloud reasoning job, and store and retrieve the scenario. It must also replay deterministically, stay causal, abstain when evidence is insufficient, and keep the physical path running when reasoning fails. The full acceptance list is in [V3 section 5](DESIGN_SESSION_1_V3.md#5-m8-online-mvp-acceptance).

## 3. Research lineage and target flow

The original Signals-to-Semantics pipeline has stages S0–S7: signal preparation and kinematics (S0), event verification and temporal stabilization (S1), actor representation (S2), GATv2 actor ranking (S3), deterministic evidence (S4), constrained LLM reasoning (S5), PostgreSQL/pgvector storage (S6), and semantic retrieval/reranking (S7). The ROS project preserves traceability to this pipeline. The MVP covers S0 and S4–S7 with a physical ranking in place of S2/S3, and M9 can compare the thesis models against it.

```text
Synthetic source / rosbag2 replay / later Gazebo and CARLA adapters
  → ego odometry and actor streams
  → normalized EgoState + ActorStateArray, TF2
  → causal event detection, physical risk, actor relevance ranking
  → rolling history → frozen ScenarioWindow with ranking evidence
  → S4 deterministic evidence
      ├── RViz2 and S6 scenario storage → S7 retrieval
      └── asynchronous S5 cloud reasoning → enriches RViz2 and S6/S7 results
```

This describes the target architecture, not the current operational system. Only the ego-state and braking-detection steps exist today.

## 4. Approved architecture and important boundaries

- **Authority:** V3 governs the decisions it changes. [V2](DESIGN_SESSION_0_V2.md) governs the rest. ADRs refine both.
- **ROS:** ROS 2 Jazzy is the target distribution. Standard messages are preferred when they fit; custom interfaces are reserved for scenario-specific concepts.
- **Language split:** C++ (`rclcpp`) owns deterministic, latency-sensitive streaming logic such as ego kinematics, frame normalization, risk, events, and scenario-window management. Python (`rclpy`) owns perception, evidence, reasoning, storage, and ML/data stages. Existing ML models should not be rewritten in C++ for demonstration.
- **Source independence:** Synthetic, replayed, and simulated input feed common downstream interfaces. Simulator-specific representations stay in adapters. Synthetic, ground-truth (GT), and perception actor providers must all produce the same `ActorStateArray` interface.
- **Relevance is not blame:** The physical ranking expresses actor relevance. Any claim of causal responsibility requires supporting evidence.
- **Causality:** Offline-parity evaluation may use a completed recorded window. Online processing may use only current and past information; it must not consume future ground-truth samples. Online prediction must be explicit (for example, constant velocity, constant acceleration, or CTRV). Non-causal smoothing must be replaced with causal filtering or declared fixed latency.
- **Safety boundary:** Physical risk and event processing must finish independently of the LLM. S5 is asynchronous semantic enrichment; latency or failure cannot block the physical path.
- **Frames and units:** Spatial values need explicit frame ownership, and measurements must be normalized before physical risk calculations. Units, timestamp meaning, validity, failure handling, and QoS must be specified and tested for each implemented interface.
- **Incremental delivery:** Implement packages only when their milestone enters scope. No placeholder production packages or speculative dependencies.

## 5. Current status (keep this distinction accurate)

### Implemented

- Repository foundation and architecture/governance documentation.
- **M1 / v0.1 ROS 2 Foundation:** Jazzy-oriented Pixi/colcon workspace, `sts_interfaces` with `EgoState v1`, a C++ contract publisher, a Python contract subscriber, package tests, and an installed-process cross-language integration test. Verified on macOS and Ubuntu 24.04 CI.

**M2 / v0.2 Streaming Vehicle Core.** Accepted by the product owner on 2026-12-28, on synthetic data. See the [acceptance record](tasks/M2_STREAMING_VEHICLE_CORE.md#v02-acceptance-record) for its limits.

| Step | State |
| --- | --- |
| M2.2 ego-state node | Implemented; verified on macOS and Ubuntu 24.04 CI |
| M2.3B–D braking detector, `BrakeEvent v1`, ROS acceptance | Implemented; verified on macOS and Ubuntu 24.04 CI (five packages, 209 test records, 0 failures, 5 known tooling skips) |
| M2.3E standstill tolerance | Implemented; verified on macOS and Ubuntu 24.04 CI (five packages, 225 test records, 0 failures, 5 known tooling skips) |
| M2.4A rolling ego history core and explicit `finish()` | Implemented as a ROS-free library; [verified](engineering-notes/M2_4A_LESSON.md#5-implementation-and-local-results) on macOS and Ubuntu 24.04 CI (six packages, 290 test records, 0 failures, 5 known tooling skips) |
| M2.4B `ScenarioWindow` message, window ROS node and `finish` service | Implemented; [verified](engineering-notes/M2_4B_LESSON.md#10-implementation-and-local-results) on macOS and Ubuntu 24.04 CI (six packages, 340 test records, 0 failures, 5 known tooling skips) |
| M2.4C order, loss and latency through all three nodes | Implemented; [verified](engineering-notes/M2_4C_ACCEPTANCE.md) on macOS and Ubuntu 24.04 CI (six packages, 352 test records, 0 failures, 5 known tooling skips) |

**M3 / v0.3 Synthetic environment.** Accepted by the product owner on 2027-01-01: [verified](engineering-notes/M3_ACCEPTANCE.md) on macOS and Ubuntu 24.04 CI (seven packages, 457 test records, 0 failures, 5 known tooling skips). Two sets of nine measured runs each had one run that missed the zero-loss limit. The owner accepted this temporarily and M4 revisits it first.

### In Progress

M4. Step M4.1 (longer input queues, UDP, start list) is [verified](engineering-notes/M4_1_ACCEPTANCE.md) on macOS and Ubuntu 24.04 CI (522 test records, 0 failures, 5 known tooling skips) and accepted by the owner. Step M4.2 (`sts_bringup`: launch, record, replay, compare) is [verified](engineering-notes/M4_2_ACCEPTANCE.md) on macOS and Ubuntu 24.04 CI (610 test records, 0 failures, 5 known tooling skips) and accepted by the owner. Step M4.3 (`sts_visualization_cpp` and a view command) is built and [tested locally](engineering-notes/M4_3_ACCEPTANCE.md) on macOS (682 test records, 0 failures, 5 known tooling skips) and accepted by the owner. The first Ubuntu run failed in one test. The correction is tested on macOS and its Ubuntu run is pending.

### Planned

M5 physical risk and ranking · M6 evidence and asynchronous reasoning · M7 storage and retrieval · M8 online MVP acceptance · M9 optional ML and thesis comparison · M10 Gazebo · M11 CARLA, perception and tracking on Linux/NVIDIA · M12 advanced AI, evaluation and portfolio release.

Do not describe the target pipeline, planned interfaces, or roadmap items as operational. See [`MILESTONES.md`](MILESTONES.md) for current status.

## 6. Implemented interfaces and behavior

```text
/vehicle/odometry → ego_state → /sts/ego/state → event_detector → /sts/events/braking
 (nav_msgs/Odometry)            (EgoState v1)                     (BrakeEvent v1)
```

### `EgoState v1`

The custom message at `sts_ws/src/sts_interfaces/msg/EgoState.msg` carries a `std_msgs/Header`, signed longitudinal velocity (m/s), acceleration (m/s²), jerk (m/s³), and one validity flag per quantity. Its established output is `/sts/ego/state`, frame `base_link`, Reliable / Keep Last / depth 10 / Volatile. Invalid acceleration or jerk is transported as `0.0` with a false validity flag; a true flag determines semantic validity, so physical zero remains valid. This schema and meaning are frozen; do not silently change them.

### Ego-state conversion (M2.2)

The input is `/vehicle/odometry` (`nav_msgs/Odometry`). M2 reads signed longitudinal velocity from `twist.twist.linear.x` only when `child_frame_id == "base_link"`; it does not derive velocity from pose and does not perform TF2 conversion. The input source stamp is preserved exactly. Input subscription QoS is KEEP_LAST depth 5, BEST_EFFORT, VOLATILE (`SensorDataQoS` semantics). The finite positive `max_sample_gap_s` parameter defaults to 0.25 s.

The estimator uses only causal backward differences on accepted samples:

```text
a[k] = (v[k] - v[k-1]) / dt
j[k] = (a[k] - a[k-1]) / dt
```

Timestamp ordering and gap checks use integer nanoseconds before conversion to seconds. First accepted sample publishes velocity only; the next continuous sample may publish acceleration; a subsequent one may publish jerk. Duplicate/decreasing times, invalid frame, malformed stamp, and non-finite input velocity are rejected without output or state mutation. A gap strictly greater than 0.25 s resets derivative history but accepts the current velocity/time as a new baseline. There is no smoothing or physical clipping. Non-finite computed acceleration also resets derivative history; non-finite jerk invalidates only jerk while retaining valid acceleration. The numeric unit-test tolerance is absolute `1e-9`.

### Braking detector and `BrakeEvent v1` (M2.3)

The detector reads `/sts/ego/state` and publishes one `BrakeEvent` per confirmed candidate on `/sts/events/braking`. Both endpoints are Reliable / Keep Last / depth 10 / Volatile. The field contract is in [`ROS_INTERFACE_SPEC.md`](ROS_INTERFACE_SPEC.md#brakeevent-v1-approved-contract) and the design is in [ADR-010](adr/ADR-010-braking-candidates.md).

- It smooths velocity with a time-aware EMA and derives its own acceleration and jerk. Sustained acceleration opens a candidate; jerk can only move the recorded onset earlier within a bounded interval.
- It is **recall-first**: every candidate that passes the duration rule is published. The speed drop (pre/post velocity medians) is attached as evidence marked above threshold, below threshold, or unavailable. Consumers must read that status.
- Velocities down to −0.10 m/s are accepted in development and keep their sign, so a small negative reading at standstill no longer blocks a full stop (M2.3E). Values are never clamped.
- A candidate closes only after later samples arrive. Confirmation follows the estimated end by about 250 ms at 20 Hz, and there is no timeout, so a source must keep streaming after the last brake.
- All eleven parameters are required and read-only. The values in `development.yaml` are synthetic development probes, **not** a calibration for real vehicles.
- Known limits: seven noisy short brakes in the synthetic set are still missed, short-brake timing is weaker at high input rates, and samples are lost under overload (for example 500 Hz bursts). The demonstration rate is 20 Hz.

## 7. Packages and delivery sequence

Currently present packages: `sts_interfaces`, `sts_contract_publisher_cpp`, `sts_contract_subscriber_py`, `sts_ego_state_cpp`, `sts_event_detector_cpp`, and `sts_window_manager_cpp`. The contract publisher/subscriber are verification support, not production ego processing. `sts_window_manager_cpp` contains the M2.4A core and the M2.4B node `window_manager`. Remaining package names and responsibilities are tracked in [`PACKAGE_MAP.md`](PACKAGE_MAP.md).

Local development covers ROS, interfaces, C++/Python, synthetic streams, rosbag2/RViz2 work where supported, and lightweight inference on the Apple M1 Pro (16 GB). CARLA, GPU perception, and large simulation work are reserved for a future Linux/NVIDIA environment. Docker follows stable native behavior; it is not a Day-1 dependency.

### Open questions for later contract reviews

These are proposals recorded in the [M2.3E note](engineering-notes/M2_3E_STANDSTILL_TOLERANCE.md#downstream-implications), not approved scope:

- **Cut-in without braking.** Ego braking is the only event trigger today, so a cut-in that causes no braking opens no window. The proposal is to script an ego braking response in M3 and to review a separate actor-risk trigger at M5.
- **Data after the last brake.** The M3 source should keep streaming for at least 3 s after the final brake so the event and its window can close.
- **`ScenarioWindow` content.** Actor, risk, and ranking data come as version 2 at M5. The whole workspace must then be rebuilt.

## 8. Development process and collaboration expectations

The approved engineering loop is:

```text
UNDERSTAND → DESIGN → SPECIFY CONTRACT → LEARN → PSEUDOCODE
→ IMPLEMENT → BUILD → TEST → REVIEW → EXPLAIN → COMMIT
```

The product owner is Hariharan Chandrasekaran. Scope and milestone acceptance belong to the product owner. Each submilestone (for example M2.4A) gets one lesson, one implementation approval, and one consolidated review, following the [two-chat workflow](../AGENTS.md#lessons-and-local-implementation). Approval covers only that submilestone, and publishing to GitHub needs a separate approval.

Git is the source of truth. Do not commit unless explicitly asked. Preserve unrelated changes. Performance claims need measurements. Tests should validate outputs, tolerances, frame/time semantics, and failure behavior, not just node startup. Never add large/private datasets, rosbag recordings, credentials, local overrides, or model artifacts.

## 9. How a new AI should work in this repository

Before any production-code change, read `AGENTS.md` and the required sources in this order:

1. [`DESIGN_SESSION_0_V2.md`](DESIGN_SESSION_0_V2.md), then [`DESIGN_SESSION_1_V3.md`](DESIGN_SESSION_1_V3.md) — approved architecture. V3 governs its explicit changes.
2. The relevant ADRs in [`adr/`](adr/).
3. Relevant interface contracts: [`ROS_INTERFACE_SPEC.md`](ROS_INTERFACE_SPEC.md), [`TF_TREE.md`](TF_TREE.md), and [`QOS.md`](QOS.md).
4. The active task in [`tasks/`](tasks/).
5. [`MILESTONES.md`](MILESTONES.md) for the current handoff and implementation evidence.

Also consult the relevant engineering note, package map, testing guide, and online/offline policy. If required sources disagree, stop implementation and report the conflict for review; the approved architecture controls until an explicit reviewed decision changes it. Never silently change message schemas, topics, frames, QoS, actor-mode semantics, language boundaries, or online/offline behavior. Architectural change should be proposed through review and an ADR before implementation.

For work that changes production behavior, first identify the accepted scope and contracts, then implement only that scope and report exactly what was changed and how it was verified. For documentation or audit tasks, preserve the Implemented/In Progress/Planned distinctions. Do not commit unless the user asks.

## 10. Key source documents

- Project purpose and constraints: [`PROJECT_CHARTER.md`](PROJECT_CHARTER.md)
- Current goal and milestone sequence: [`DESIGN_SESSION_1_V3.md`](DESIGN_SESSION_1_V3.md)
- Baseline system architecture: [`DESIGN_SESSION_0_V2.md`](DESIGN_SESSION_0_V2.md)
- Decision index: [`DESIGN_DECISIONS.md`](DESIGN_DECISIONS.md)
- Current status: [`MILESTONES.md`](MILESTONES.md)
- Roadmap: [`ROADMAP.md`](../ROADMAP.md)
- Active task: [`tasks/M2_STREAMING_VEHICLE_CORE.md`](tasks/M2_STREAMING_VEHICLE_CORE.md)
- Ego-state implementation detail: [`engineering-notes/M2_STREAMING_VEHICLE_CORE.md`](engineering-notes/M2_STREAMING_VEHICLE_CORE.md)
- Braking detector: [core](engineering-notes/M2_3B_BRAKING_CANDIDATES.md), [ROS adapter](engineering-notes/M2_3C_ROS_ADAPTER.md), [acceptance](engineering-notes/M2_3D_ROS_ACCEPTANCE.md), [standstill tolerance](engineering-notes/M2_3E_STANDSTILL_TOLERANCE.md)
- Rolling history core: [`engineering-notes/M2_4A_LESSON.md`](engineering-notes/M2_4A_LESSON.md); window message and node: [`engineering-notes/M2_4B_LESSON.md`](engineering-notes/M2_4B_LESSON.md)
- Interfaces: [`ROS_INTERFACE_SPEC.md`](ROS_INTERFACE_SPEC.md)
- Frames: [`TF_TREE.md`](TF_TREE.md)
- QoS: [`QOS.md`](QOS.md)
- Online/offline semantics: [`ONLINE_VS_OFFLINE.md`](ONLINE_VS_OFFLINE.md)
- Test strategy: [`TESTING.md`](TESTING.md)
- Package status: [`PACKAGE_MAP.md`](PACKAGE_MAP.md)

## 11. Short instruction to paste into a new AI project

You are helping develop Signals-to-Semantics ROS 2, a ROS 2 scenario-intelligence subsystem extending an existing offline research pipeline. Treat this repository as the source of truth. The current goal, set by the V3 architecture amendment, is to learn ROS 2 by delivering a working online demo at M8: a synthetic cut-in and a negative control, causal event detection, frozen windows, physics-based actor ranking, deterministic evidence, asynchronous cloud reasoning, storage, and retrieval. Thesis ML models are an optional comparison at M9. Before changing production code, follow `AGENTS.md` and read V2 and then V3, the relevant ADRs, interface/QoS/TF contracts, the active task specification, and the milestones. M1 and M2 are Implemented: the ego-state node and braking detector, including the M2.3E standstill tolerance, are verified on macOS and Ubuntu 24.04 CI. The M2.4A rolling-history core is verified there too, and so are its message and node (M2.4B) and the whole-chain checks (M2.4C). Everything from M3 on is Planned unless repository evidence says otherwise. Preserve the C++ deterministic / Python ML-data boundary, the common `ActorStateArray` interface, causal online semantics, and asynchronous LLM isolation. Do not silently alter contracts or claim planned work is operational. Implement only approved scope, verify meaningful outputs, preserve unrelated changes, and do not commit unless asked.
