# Signals-to-Semantics ROS 2
## Design Session 1 — Architecture V3.0

**Status:** Approved architecture amendment (product owner decision)\
**Project status:** Active Development\
**Current milestone:** v0.2 Streaming Vehicle Core — In Progress

## 1. Architecture authority and goal

V3 is authoritative for the decisions it changes in
[Architecture V2](DESIGN_SESSION_0_V2.md). All other V2 decisions continue to
apply. The amendment is recorded in
[ADR-008](adr/ADR-008-online-mvp.md) and
[ADR-009](adr/ADR-009-simulation-sources.md).

The immediate goal is to learn ROS 2 through a working online scenario-intelligence
demonstration, delivering an end-to-end physical-to-semantic baseline before
optimizing it. The long-term thesis integration and autonomous-driving simulation
evaluation remain project goals.

Previously accepted M1 and M2 ego-state contracts and verification evidence are
preserved. The [M2 task](tasks/M2_STREAMING_VEHICLE_CORE.md) retains the M2.3
detector draft for a lesson and contract review. M2.4 rolling history is pending.

## 2. Initial online architecture

```text
Synthetic source / rosbag2 replay
    → source-independent ROS ego and actor streams
    → normalized ego and actor states, TF2
    → continuous causal event detection, physical risk and actor relevance ranking
    → rolling history and frozen event window with ranking evidence
    → S4 deterministic evidence
        ├── RViz2 and S6 scenario storage → S7 retrieval
        └── asynchronous S5 constrained cloud reasoning
            → semantic enrichment of RViz2 and S6/S7 results
```

The physical core can publish live relevance as observations arrive. The evidence
stage uses the ranking and measurements captured in the frozen scenario window. Every stage
preserves traceability to its source observations and the physical quantities used.
The relevance ranking is a transparent physical baseline. It supports later
learned comparisons. Any claim of causal responsibility requires supporting evidence.

The approved physics-first baseline replaces mandatory initial S2 actor
representation and S3 GATv2 inference. Learned S1 verification and the S2/S3
pipeline remain optional comparison paths at M9. S4–S7 retain their evidence,
semantic enrichment, knowledge storage, and retrieval responsibilities.

The architecture continues to require causal online processing
([ADR-004](adr/ADR-004-online-vs-offline.md)). At any decision time, only current
and past observations may contribute. Future ground-truth trajectories are prohibited.
Post-event observations may enter a window
once received, with the corresponding decision delay made explicit. Predictions,
where used, have a declared model and information horizon. Offline-parity results
are evaluated separately.

S5 is an asynchronous enrichment job, isolated from risk, event, window, and
evidence processing ([ADR-005](adr/ADR-005-async-llm.md)). Its response is grounded
in deterministic evidence, with uncertainty, abstention, and failure status visible.
Physical results and evidence remain available while reasoning is pending or fails.

## 3. Source and contract boundaries

The M3 synthetic environment provides controllable ego and actor motion for a
cut-in and a negative control. M4 uses these streams to learn, integrate, and
verify launch, rosbag2, TF2, and RViz2. Gazebo follows the MVP and optional ML
stage. CARLA and perception follow on Linux/NVIDIA.

Synthetic ground truth, replay, and future simulator inputs use the common
downstream ROS contracts. Ground-truth and perception actor providers both
publish `ActorStateArray`, consistent with [ADR-003](adr/ADR-003-gt-vs-perception.md).
CARLA-specific representations remain inside adapters.

The [ROS interface catalogue](ROS_INTERFACE_SPEC.md), [TF tree](TF_TREE.md),
[QoS policy](QOS.md), and [M2 contract](tasks/M2_STREAMING_VEHICLE_CORE.md) govern
implementation. New contracts must specify producer and consumer responsibilities,
schemas, units, frames, source timestamps, validity, identity, QoS, and failure
behavior before code is approved. The V2 C++/Python boundary, standard ROS
interface preference, and hardware constraints remain applicable.

## 4. Approved milestone sequence

The following delivery sequence supersedes V2 section 26 for planned work.
[MILESTONES.md](MILESTONES.md) records execution status and evidence. M1/v0.1 and
M2/v0.2 retain their existing release identifiers.

| Milestone | Outcome | Status at V3 approval |
| --- | --- | --- |
| M1 | ROS 2 foundation | Implemented / Accepted |
| M2 | Streaming vehicle core, ego state, event detection, rolling history | In Progress. Ego state verified locally and in CI. M2.3 detector draft pending lesson and approval, M2.4 rolling history pending. |
| M3 | Lightweight synthetic environment with cut-in and negative control | Planned |
| M4 | Launch, rosbag2 recording and replay, TF2, RViz2 | Planned |
| M5 | Actor-relative risk and physics-based relevance ranking | Planned |
| M6 | S4 deterministic evidence and asynchronous S5 cloud reasoning | Planned |
| M7 | S6 scenario storage and S7 retrieval | Planned |
| M8 | Working online MVP acceptance | Planned |
| M9 | Optional lightweight ML, learned S1 and S2/S3 thesis comparisons | Planned |
| M10 | Gazebo integration | Planned |
| M11 | CARLA, perception and tracking on Linux/NVIDIA | Planned |
| M12 | Advanced AI, broader evaluation, and portfolio release | Planned |

## 5. M8 online MVP acceptance

The MVP requires the following verified outcomes and product owner acceptance.

- **Working online scenario flow.** Launch the synthetic cut-in and negative
  control through ROS 2. Verify expected ego, actor, risk, event, window, and
  relevance outputs against specified reference values and tolerances. The
  negative control must avoid a false cut-in/event interpretation.
- **Learning and observability.** Demonstrate ROS graph, topic, QoS, source-clock,
  TF2, and launch behavior. Visualize the scenario in RViz2 and explain the core
  design decisions and causal data flow.
- **Traceable semantics and retrieval.** Generate deterministic evidence and
  complete an asynchronous cloud reasoning job with a grounded result. Test an
  insufficient-evidence case for explicit abstention. Store and retrieve a
  scenario with its evidence, ranking, provenance, and semantic result or status.
- **Replay and causality.** Record and replay a short bag. Compare deterministic
  outputs for equivalent delivered source streams within approved tolerances.
  Verify that changing later observations cannot change an earlier online
  decision. Assess semantic grounding separately from replay reproducibility.
- **Failure isolation.** Exercise unavailable or timed-out reasoning and invalid
  or missing physical inputs. Verify that core processing continues independently
  of cloud reasoning, evidence remains available, and failure is observable.
- **Measured behavior.** Report input/output rates, dropped samples, deterministic
  processing and event-confirmation latency, and separate semantic latency, with
  hardware, scenario and run configuration recorded. Define numerical acceptance
  bounds in the applicable contracts before testing.

## 6. Implementation approval boundary

This amendment approves architecture, scope, and order. The M2.3 detector
contract, conditioning and thresholds, M2.4 history semantics, synthetic scenario
fixtures, actor and risk interfaces, ranking method, evidence and semantic
contracts, provider/vendor selection and any paid API use, storage and retrieval
implementation, and numerical acceptance criteria require their own review.

Follow the [two-chat workflow](../AGENTS.md#lessons-and-local-implementation)
for lessons, contract review, local verification and milestone publication.
The [current handoff](MILESTONES.md#current-handoff) records the next decision. Planned milestones
become implemented only with recorded evidence against approved criteria.
