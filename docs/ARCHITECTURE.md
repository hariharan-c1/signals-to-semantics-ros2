# Architecture

**Status:** Derived architecture guide; M1 ROS 2 Foundation is Implemented.
M2 / v0.2 is Implemented: the M2.2 ego-state node and M2.3B–E braking detector are
verified on macOS and Ubuntu 24.04 CI, and so is the M2.4A rolling-history core. The
M2.4B window message and node and the M2.4C whole-chain checks are verified there too. The
complete target system below remains Planned. See [milestones](MILESTONES.md).
**Authority:** [V3 amendment](DESIGN_SESSION_1_V3.md) and [V2 baseline](DESIGN_SESSION_0_V2.md).

## System context

Signals-to-Semantics ROS 2 sits between autonomous-driving data sources and
scenario-intelligence consumers. It normalizes synthetic, replayed or simulated data,
computes physical interactions, ranks actors by physical relevance, captures
safety-relevant windows, builds deterministic evidence with asynchronous reasoning,
and publishes results for engineering visualization, storage, and retrieval.

```text
Synthetic / recorded / simulator inputs -> EgoState + ActorStateArray
    -> physical risk and relevance ranking + event detection
    -> frozen window -> evidence -> visualization and storage
                                -> asynchronous reasoning -> retrieval
```

Downstream risk and AI components consume common ROS interfaces and do not depend
on CARLA-specific types.

## Layers

### 1. Input sources

- M3 starts with synthetic motion. M10 adds Gazebo through adapters.
- Recorded autonomous-driving data or rosbag2 replay supports deterministic
  debugging, regression, demonstrations, and offline development.
- CARLA supports controlled scenario generation, ground-truth evaluation,
  perception evaluation, and repeatable ADAS/AD scenarios in a future Linux/NVIDIA
  phase.

### 2. Sensor and ego streams

The planned source streams are front RGB image and calibration, LiDAR/depth, IMU,
ego odometry, and TF. Established ROS messages are preferred for these streams.

### 3. Perception and world understanding

The planned perception path uses a pretrained detector rather than training a large
model from scratch. Camera detections are associated with LiDAR or depth using
camera calibration, then localized, tracked, transformed, and used for velocity
estimation. A 2D box alone is insufficient for physical TTC reasoning.

Ground-truth mode bypasses perception by adapting CARLA actor states. Both paths
produce the same normalized `ActorStateArray` representation.

### 4. Normalized world model

`EgoState` and `ActorStateArray` form the source-independent boundary into the
deterministic streaming core. Every spatial value must own an explicit coordinate
frame. Sensor measurements are transformed into a normalized frame before physical
risk calculations.

### 5. Deterministic streaming core

The core continuously calculates ego kinematics, relative geometry, closing
velocity, TTC, time headway, bearing, relative heading, predicted closest approach
or DCA, trajectory interaction, and risk. It detects braking or other configured
events and maintains configurable pre-event, event, and post-event history.

Invalid or non-applicable TTC values remain explicit rather than being forced into
a one-dimensional collision model.

### 6. Event-triggered AI

An ego braking candidate can trigger capture independently of actor risk.
The window manager retains history continuously and freezes the event once
the configured observations have arrived. M5 adds physics-based actor ranking.
M6 builds deterministic evidence for asynchronous cloud reasoning. M7 adds
persistent scenario storage and retrieval. Physical records remain available
even if semantic processing fails.

After the M8 demo, M9 can compare learned verification and ranking with the
physical baseline. Assess domain shift between AV2 and simulated or perceived
features when evaluating the original models.

### 7. Outputs and observability

The mature system exposes physical and semantic state through RViz2, diagnostics,
the S6 knowledge base, and S7 retrieval. Planned measurements include topic rate,
processing latency, perception FPS, actor count, dropped messages, risk and event
latency, S3 and LLM latency, and overall health.

## Language boundary

- **C++ with `rclcpp`:** deterministic, streaming, latency-sensitive components—ego
  processing, appropriate frame normalization, physical risk, events, window
  management, and useful visualization.
- **Python with `rclpy`:** perception, initial tracking, feature adaptation, S2/S3
  inference, S4 evidence, S5 reasoning, S6 integration, and S7 retrieval.

The boundary follows behavior and ecosystem needs. Existing ML models are not
rewritten in C++ merely to demonstrate C++.

## Critical isolation boundary

The LLM is outside the physical and safety-critical path:

```text
event detected
├── publish/visualize/store physical result immediately
└── enqueue semantic job
    └── S5 result enriches the scenario when available
```

Physical processing remains available when S5 is slow, unavailable, or fails.

## Deployment evolution

The project develops natively on macOS first, moves CARLA and GPU work to
Linux/NVIDIA later, and adds Docker only after stable native integration. Packages
are delivered incrementally according to the release roadmap; the complete target
package list is not a commitment to create every package at once.
