# Package Map

**Status:** Target package architecture with the M1 foundation Implemented.
**Current delivery:** v0.2 Streaming Vehicle Core is Implemented. The M2.2
`sts_ego_state_cpp` node, the [M2.3B braking library](engineering-notes/M2_3B_BRAKING_CANDIDATES.md)
and its [M2.3C ROS adapter](engineering-notes/M2_3C_ROS_ADAPTER.md) are implemented
and verified on macOS and Ubuntu 24.04 CI. The
[M2.3E standstill tolerance](engineering-notes/M2_3E_STANDSTILL_TOLERANCE.md)
and the [M2.4A rolling-history library](engineering-notes/M2_4A_LESSON.md) are verified
there too. The [M2.4B window node](engineering-notes/M2_4B_LESSON.md) is verified there as well.

The three implemented M1 packages are `sts_interfaces`,
`sts_contract_publisher_cpp`, and `sts_contract_subscriber_py`. The latter two are
contract-verification support packages, not production ego processing. See the
[M1 acceptance record](tasks/M1_ROS_FOUNDATION.md) and
[M2 task](tasks/M2_STREAMING_VEHICLE_CORE.md).

The ego package contains `EgoKinematicsEstimator` and `EgoStateNode`. The detector
package contains `BrakingDetector` and `EventDetectorNode`. The window package contains
`WindowManager` and `WindowManagerNode`. The whole path through these three nodes was
accepted with v0.2 on synthetic data; see the
[acceptance record](tasks/M2_STREAMING_VEHICLE_CORE.md#v02-acceptance-record).

The package names come from the approved architecture. “Primary implementation” is
derived from the approved C++/Python boundary; entries marked “To be decided” do not
yet have an approved language or executable layout.

| Package | Intended responsibility | Primary implementation | Earliest roadmap stage | Status |
| --- | --- | --- | --- | --- |
| `sts_interfaces` | Scenario-specific ROS message definitions | ROS interface definitions | v0.1 | Implemented: `EgoState v1`, `BrakeEvent v1`, `ScenarioWindow v1` and the `FinishInput` service; `ActorState v1` and `ActorStateArray v1` (M3); other schemas Planned |
| `sts_synthetic_source` | Play synthetic scenes as ego odometry and actor states | Python / `rclpy` | M3 | Implemented; [verified](engineering-notes/M3_ACCEPTANCE.md) on macOS and Ubuntu 24.04 CI |
| `sts_bringup` | Launch files for scenes and replays, the start check of a replay, comparison of recordings | Python / `launch`, `rclpy` | M4.2 | In Progress; [verified](engineering-notes/M4_2_ACCEPTANCE.md) on macOS and Ubuntu 24.04 CI |
| `sts_replay` | Recorded-scenario and rosbag2 replay support | | | Not created; `sts_bringup` covers it since M4.2 |
| `sts_carla_adapter` | Convert CARLA data, including GT actors, to common ROS interfaces | To be decided | M11 | Planned |
| `sts_perception` | Detection and spatial perception | Python / `rclpy` | M11 | Planned |
| `sts_tracking` | Initial actor tracking and velocity estimation | Python / `rclpy` initially | M11 | Planned |
| `sts_ego_state_cpp` | Deterministic streaming ego-state processing | C++ / `rclcpp` | v0.2 | Implemented; estimator unit tests and M2.2D node-level ROS integration passed on macOS and Ubuntu 24.04 CI |
| `sts_actor_transform_cpp` | Frame-aware actor normalization where appropriate | C++ / `rclcpp` | M4 | Planned |
| `sts_risk_engine_cpp` | Relative geometry, TTC/THW/DCA, interaction, and risk | C++ / `rclcpp` | M5 | Planned |
| `sts_event_detector_cpp` | Safety-relevant event detection | C++ / `rclcpp` | v0.2 | Implemented; M2.3B core, M2.3C ROS node, M2.3D acceptance and M2.3E standstill tolerance passed on macOS and Ubuntu 24.04 CI |
| `sts_window_manager_cpp` | Rolling history and frozen scenario-window management | C++ / `rclcpp` | v0.2 and later integration | Implemented for v0.2; [M2.4A core library](engineering-notes/M2_4A_LESSON.md) implemented and verified on macOS and Ubuntu 24.04 CI; [M2.4B message and node](engineering-notes/M2_4B_LESSON.md) implemented and verified on macOS and Ubuntu 24.04 CI |
| `sts_feature_adapter` | Adapt ROS scenario windows to thesis features | Python / `rclpy` | M9 comparison | Planned |
| `sts_actor_ranker` | S2 representation and S3 GATv2 inference | Python / `rclpy` | M9 comparison | Planned |
| `sts_evidence` | S4 deterministic evidence construction | Python / `rclpy` | M6 | Planned |
| `sts_semantic_reasoner` | Asynchronous S5 constrained semantic reasoning | Python / `rclpy` | M6 | Planned |
| `sts_database` | S6 PostgreSQL/pgvector integration | Python / `rclpy` | M7 | Planned |
| `sts_retrieval` | S7 semantic retrieval and reranking | Python / `rclpy` | M7 | Planned |
| `sts_visualization_cpp` | The transform from `odom` to `base_link` and the markers for RViz2 | C++ / `rclcpp` | M4.3, expanded later | In Progress; built and [tested locally](engineering-notes/M4_3_ACCEPTANCE.md) on macOS |

## Dependency direction

The intended dependency direction is:

```text
synthetic sources / replay / simulator adapters / perception
                  -> sts_interfaces
                  -> deterministic C++ streaming packages
                  -> physical ranking and S4 evidence
                  -> S6/S7 packages and visualization
```

The [V3 amendment](DESIGN_SESSION_1_V3.md) defers learned ranking to M9.
`sts_synthetic_source` owns the synthetic scenes. Package ownership for Gazebo sources
and physical ranking will be set in their task contracts. S5 enriches the physical record asynchronously.

Shared message contracts should prevent downstream packages from importing CARLA
types or binding directly to a specific actor provider. Exact package dependencies,
node names, executables, and launch files remain unapproved until their milestone
task specifies them.

## Package creation rule

Create packages only when their release task enters scope. An empty placeholder
package does not count as progress and should not be added to make the target map
appear implemented.
