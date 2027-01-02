# ROS Graph

**Status:** Target conceptual graph beyond the Implemented M1 contract exchange.
M1 implements `sts_contract_publisher_cpp` → `/sts/ego/state` (`EgoState v1`) →
`sts_contract_subscriber_py`; see the [M1 task](tasks/M1_ROS_FOUNDATION.md).
M2 / v0.2 is Implemented. `sts_ego_state_cpp` implements the Odometry-to-EgoState
node, with build, pure estimator unit, and M2.2D node-level ROS integration
evidence on macOS and Ubuntu 24.04 CI. `event_detector` is implemented and its
two-node path is verified on macOS and Ubuntu 24.04 CI (M2.3C/D). `window_manager` publishes
`/sts/scenario/window` from ego states and braking events and is verified on macOS and Ubuntu 24.04 CI (M2.4B). `synthetic_source` publishes
`/vehicle/odometry` and `/sts/actors/tracked`, verified on macOS and Ubuntu 24.04 CI (M3).
`sts_bringup` launches this graph with a recorder, or with a rosbag2 player in place of the
source ([M4.2](engineering-notes/M4_2_ACCEPTANCE.md), verified on macOS and Ubuntu 24.04 CI). Other
production nodes remain Planned. See the
[M2 task](tasks/M2_STREAMING_VEHICLE_CORE.md).

The graph below describes target functional boundaries and topics. The M2 task
fixes `ego_state_node` / `ego_state`, `event_detector_node` / `event_detector` and
`window_manager_node` / `window_manager`; other executable names, process
composition, launch structure, and node mappings remain milestone-level decisions.

## Continuous path

```text
synthetic streams / replay / later Gazebo and CARLA adapters
    ├── /vehicle/odometry -> ego processing -> /sts/ego/state [EgoState]
    └── synthetic actors, ground truth or perception -> /sts/actors/tracked [ActorStateArray]

/sts/ego/state -> ego braking detector -> /sts/events/braking [BrakeEvent]
aligned ego + actors -> physical risk -> /sts/risk/actors [ActorRiskArray]
                     -> physical relevance ranking
ego + event + available actor, risk and ranking history -> window manager
```

Both the GT and perception branches terminate at `/sts/actors/tracked`; downstream
components are intentionally source-independent.

## Event-triggered path

```text
risk/event trigger + pre/event/post history
            |
            v
/sts/scenario/window             [ScenarioWindow]
            |
            v
physical ranking and supporting measurements from the event window
            |
            v
S4 deterministic evidence
            +--> /sts/scenario/evidence   [type not yet approved]
            |
            +------------------> immediate visualization / storage path
            |
            └--> asynchronous S5 semantic job
                    |
                    +--> /sts/scenario/semantics [ScenarioSemantic]
                    |
                    ├--> S6 PostgreSQL / pgvector
                    └--> S7 semantic retrieval and reranking
```

The exact ranking publication contract is pending. M9 can compare the thesis
S2/S3 path against the physical ranking on corresponding windows.

The physical path must finish without waiting for S5. Failure or latency in semantic
reasoning cannot stop risk or event processing.

## Visualization and diagnostics

Since M4.3 ([tested locally](engineering-notes/M4_3_ACCEPTANCE.md) on macOS) `odometry_tf` publishes the transform
from `odom` to `base_link`, and `scene_markers` publishes
`/sts/visualization/markers` as `visualization_msgs/MarkerArray`. The mature RViz2
view is intended to show ego state, frames, actors, IDs, velocity vectors,
trajectories, TTC/risk, physical relevance ranking, event state, and semantic label. Diagnostics
and system-health interfaces remain to be specified in a future milestone.

## Graph invariants

- Common ROS contracts isolate downstream components from source-specific types.
- Spatial data is transformed into a normalized frame before physical risk
  calculations.
- High-rate continuous processing and event-triggered AI are separate paths.
- Scenario-window timing is configurable.
- Online operation is causal; offline-parity operation is explicitly identified.
