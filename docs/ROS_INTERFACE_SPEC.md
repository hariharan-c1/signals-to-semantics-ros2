# ROS Interface Specification

**Status:** Interface catalogue; `EgoState v1` is **Implemented and cross-language
verified**. `BrakeEvent v1` is implemented and cross-language verified on macOS
and Ubuntu 24.04 CI (M2.3C/D). `ScenarioWindow v1` is implemented and verified on macOS
and Ubuntu 24.04 CI (M2.4B), and so are `ActorState v1` and `ActorStateArray v1` (M3).
Other wire schemas remain planned.
**Current milestone:** v0.3 Synthetic environment (M3) — Implemented; M2.2 ego-state
node and M2.3B–E braking detector verified on macOS and Ubuntu 24.04 CI; see the [M2 task](tasks/M2_STREAMING_VEHICLE_CORE.md).
v0.1 is Implemented; the first custom message is generated, built, and tested
across C++ and Python on macOS and Ubuntu 24.04 CI. `EgoState v1` remains unchanged.

This document records the interfaces named by the approved architecture without
inventing fields, units, or validity rules that have not yet been designed. Before
an interface is implemented, its exact contract must be reviewed here or in a
linked specification.

## Interface policy

- Use a standard ROS message whenever an established message fits.
- Add custom messages only for scenario-specific concepts.
- Every spatial field must identify its frame ownership.
- Every implemented contract must specify units, timestamp meaning, validity,
  unavailable-value behavior, ordering, identifiers, and compatibility expectations.
- Invalid or non-applicable TTC must be representable explicitly.
- Source adapters may understand CARLA; downstream risk and AI components may not
  depend on CARLA-specific types.
- GT and perception providers must publish the same downstream actor contract.

## Standard source interfaces

| Topic | Standard message | Purpose | Status |
| --- | --- | --- | --- |
| `/camera/front/image_raw` | `sensor_msgs/Image` | Front RGB image | Planned |
| `/camera/front/camera_info` | `sensor_msgs/CameraInfo` | Camera calibration | Planned |
| `/lidar/points` | `sensor_msgs/PointCloud2` | LiDAR/depth point data | Planned |
| `/imu/data` | `sensor_msgs/Imu` | Inertial measurements | Planned |
| `/vehicle/odometry` | `nav_msgs/Odometry` | Ego odometry | M2.2B subscription implemented; M2.2D node-level integration verified on macOS and Ubuntu 24.04 CI with a synthetic test source; real replay/CARLA sources Planned |
| `/tf` | Standard TF2 transform messages | Dynamic transforms | `odom` to `base_link` approved for M4.3, see [TF_TREE](TF_TREE.md#transform-from-odom-to-base_link); others Planned |
| `/tf_static` | Standard TF2 transform messages | Static transforms | Planned |

`geometry_msgs/Pose`, `geometry_msgs/Twist`, and
`visualization_msgs/MarkerArray` are also preferred where their standard semantics
fit.

## Custom messages

| Interface | Scenario-specific purpose | Status |
| --- | --- | --- |
| `EgoState` | Normalized ego state for downstream processing | **Implemented and cross-language verified** (v1) |
| `ActorState` | One normalized tracked or ground-truth actor state | Implemented and verified on macOS and Ubuntu 24.04 CI (v1, M3) |
| `ActorStateArray` | Common actor-provider boundary | Implemented and verified on macOS and Ubuntu 24.04 CI (v1, M3) |
| `ActorRisk` | Risk quantities for one actor | Planned; schema not approved |
| `ActorRiskArray` | Actor-relative risk output collection | Planned; schema not approved |
| `BrakeEvent` | Duration-qualified braking candidate and velocity evidence | Implemented and verified on macOS and Ubuntu 24.04 CI (v1, M2.3C/D) |
| `ScenarioWindow` | Frozen pre-event, event, and post-event context | Implemented and verified on macOS and Ubuntu 24.04 CI (v1, M2.4B) |
| `RankedActor` | Actor relevance result, including future S2/S3 comparisons | Planned; schema not approved |
| `RankedActorArray` | Top-K/ranked actor collection | Planned; schema not approved |
| `ScenarioSemantic` | Constrained semantic enrichment result | Planned; schema not approved |

`EgoState v1` is the first custom message selected for v0.1. The EgoState
and BrakeEvent v1 contracts are frozen below.

## EgoState v1 approved contract

**Status:** **Implemented and cross-language verified**. The `.msg` file is
generated and built, and the installed C++ publisher → Python subscriber contract
exchange passed automated testing on macOS and Ubuntu 24.04 CI.

| Contract item | Approved value |
| --- | --- |
| Topic | `/sts/ego/state` |
| Message type | `sts_interfaces/EgoState` |
| Contract version | `EgoState v1` |
| Timestamp | `header.stamp` is the measurement/source timestamp. For the M1 synthetic publisher, it may be the ROS clock time at sample creation. |
| Frame | `header.frame_id` is `base_link`. |
| QoS | Reliable, Keep Last, depth 10, Volatile; see [`QOS.md`](QOS.md). |

Approved message schema:

```text
std_msgs/Header header

float64 longitudinal_velocity_mps
float64 longitudinal_acceleration_mps2
float64 longitudinal_jerk_mps3

bool velocity_valid
bool acceleration_valid
bool jerk_valid
```

Approved field semantics:

- The longitudinal direction is the ego vehicle X axis; positive is forward.
- `longitudinal_velocity_mps` is a signed scalar velocity in metres per second.
- `longitudinal_acceleration_mps2` is signed acceleration in metres per second
  squared. Negative values represent deceleration along the longitudinal axis.
- `longitudinal_jerk_mps3` is signed jerk in metres per second cubed.
- Each validity flag applies to its corresponding numeric field. A numeric field
  whose validity flag is `false` must not be interpreted by consumers.
- Producers use `0.0` for an invalid or unavailable numeric field as a transport
  placeholder only. The corresponding validity flag, not the placeholder value,
  determines whether the quantity has semantic meaning.

For M1, the producer must populate the approved header, numeric fields, and validity
flags without changing their meanings. The consumer must preserve and verify those
values across ROS serialization and must obey the validity rules. Either language
may fill the producer or consumer role; the contract is identical for `rclcpp` and
`rclpy`.

Canonical cross-language M1 test payload:

```ini
frame_id = "base_link"
longitudinal_velocity_mps = 13.5
longitudinal_acceleration_mps2 = -2.25
longitudinal_jerk_mps3 = -4.0
velocity_valid = true
acceleration_valid = true
jerk_valid = true
```

The fixture does not freeze a numeric `header.stamp`; the test must set and verify a
source timestamp consistent with the timestamp contract above.

`EgoState v1` intentionally does not contain pose, yaw, yaw rate, lateral velocity,
or 3D velocity. Those quantities are not required by this first
scenario-intelligence contract, and generic pose and twist information already has
standard ROS message representations. The v1 field names, order, types, units, and
semantics are frozen for M1. A change requires explicit contract review and matching
test updates; it must not be made silently in a producer or consumer.

## BrakeEvent v1 approved contract

**Status:** Implemented and cross-language verified on macOS and Ubuntu 24.04 CI (M2.3C/D). See the
[approved adapter contract](engineering-notes/M2_3C_LESSON.md),
[verification](engineering-notes/M2_3C_ROS_ADAPTER.md) and
[QoS](QOS.md#approved-m23c-braking-endpoints).
Topic: `/sts/events/braking`. Type: `sts_interfaces/msg/BrakeEvent`.

```text
uint8 DROP_UNAVAILABLE=0
uint8 DROP_BELOW_THRESHOLD=1
uint8 DROP_AT_OR_ABOVE_THRESHOLD=2

std_msgs/Header header
uint64 event_id
builtin_interfaces/Time start_time
builtin_interfaces/Time end_time
float64 start_velocity_mps
float64 end_velocity_mps
float64 start_ema_velocity_mps
float64 end_ema_velocity_mps
float64 min_acceleration_mps2
float64 min_jerk_mps3
bool min_jerk_valid
float64 pre_median_velocity_mps
bool pre_median_valid
float64 post_median_velocity_mps
bool post_median_valid
float64 velocity_drop_mps
uint8 drop_evidence
int64 velocity_evidence_window_ns
float64 velocity_drop_threshold_mps
bool closed_on_input_gap
```

The producer is `event_detector` in `sts_event_detector_cpp`. Consumers include
the future window manager and Python evidence stages. The same definition generates
C++ and Python types. The installed C++ publisher and Python test consumer
exchanged this message over DDS.

| Field | Meaning |
| --- | --- |
| header.stamp | Source stamp of the accepted observation that closed the candidate |
| header.frame_id | base_link, all velocities along ego X and SI units |
| event_id | Starts at one per node instance, advances for each emitted candidate, including below-threshold and unavailable cases |
| start_time | Library onset sample, possibly the earlier jerk hint |
| end_time | First unflagged sample after the last run, including any merged interruption |
| start/end_velocity_mps | Raw velocity observations at the recorded boundaries |
| start/end_ema_velocity_mps | The library's conditioned velocity at those boundaries |
| min_acceleration_mps2 | Minimum valid conditioned acceleration in the inclusive interval |
| min_jerk_mps3, min_jerk_valid | Minimum available conditioned jerk, with explicit validity |
| pre/post_median_velocity_mps and validity | Separate raw medians in [start − window, start) and (end, end + window]. Each can be independently unavailable |
| velocity_drop_mps | Signed pre minus post median when both exist, with validity conveyed by drop_evidence |
| drop_evidence | Map internal evidence values explicitly to the declared constants |
| velocity_evidence_window_ns, velocity_drop_threshold_mps | Applied window and evidence threshold for interpretation of this candidate |
| closed_on_input_gap | True when a pending candidate was closed by a source gap. Both event boundaries still belong to the preceding continuous segment |

Use 0.0 as the numeric placeholder for unavailable fields. A zero value with
validity true can be a real measurement. Keep IDs and stamps strictly increasing
within one detector run. Every event satisfies start_time < end_time <
header.stamp. Confirmed intervals retain the core timestamps. The experimental 100 ms timing adjustment remains an evaluation result.

[M2.3E](engineering-notes/M2_3E_STANDSTILL_TOLERANCE.md) permits small signed
negative observations through the inclusive lower bound of −0.10 m/s in
development. Raw and EMA boundaries and valid pre/post medians retain their
sign. The signed difference may exceed the initial forward velocity when
the post median is negative. Use validity flags to distinguish zero from
missing evidence. The tolerance belongs to detector startup configuration.

If finite medians yield an unrepresentable signed difference, retain the
candidate and both medians with their original validity. Set velocity drop
to the unavailable placeholder 0.0 and drop_evidence to DROP_UNAVAILABLE.
Count an arithmetic anomaly and log the evidence loss on the accepted
closing observation. Filter arithmetic rejection still preserves prior history.

The output flag can be mapped from the gap counter change in the same update
that returns a candidate, using serialized callbacks. An input gap does not
necessarily erase all post evidence. If one or more eligible pre-gap samples
were received on each side, the core may still provide both medians.

A restart begins a new detector run and local ID sequence. Downstream storage associates a recording/run identity separately.

## ScenarioWindow v1 approved contract

**Status:** Approved, implemented and verified on macOS and Ubuntu
24.04 CI on 2026-12-27. See the [approved lesson](engineering-notes/M2_4B_LESSON.md), its
[results](engineering-notes/M2_4B_LESSON.md#10-implementation-and-local-results) and
[QoS](QOS.md#approved-m24b-window-endpoints).
Topic: `/sts/scenario/window`. Type: `sts_interfaces/msg/ScenarioWindow`.

```text
uint8 CLOSURE_READY=0
uint8 CLOSURE_CAPACITY_LIMIT=1
uint8 CLOSURE_END_OF_INPUT=2

std_msgs/Header header
uint64 window_id
BrakeEvent event
builtin_interfaces/Time requested_start_time
builtin_interfaces/Time requested_end_time
uint8 closure
bool complete
bool start_covered
bool end_covered
bool gap_observed
bool truncated
int64 max_input_gap_ns
EgoState[] ego_states
```

The producer is `window_manager` in `sts_window_manager_cpp`. The
[field table](engineering-notes/M2_4B_LESSON.md#2-proposed-message-scenariowindow-v1)
defines every field. The rules that consumers rely on are:

- `header.stamp` is the source time at which the window could be closed. The frame is
  `base_link`, with speeds along ego X in SI units.
- `window_id` starts at one per node run and counts published windows without gaps. Use
  it, not `event.event_id`, to tell windows apart. Event IDs repeat after a detector
  restart. Storage adds the identity of the recording.
- `event` is the received `BrakeEvent` without changes, in every evidence class.
- `closure` says why the window closed. `complete` says whether anything is known to be
  missing. The two are independent.
- `complete` means no pause above `max_input_gap_ns`. It does not promise that no sample
  was lost. The stamps in `ego_states` show the real spacing.
- `ego_states` holds the accepted samples in time order, with original stamps and the
  `EgoState v1` validity rules. An empty array is possible and is never complete.

M5 will extend this message with actors, risk and ranking. A receiver built with a newer
version gets nothing from an older sender, and no error appears. Rebuild the whole
workspace after a change.

### `/window_manager/finish`

Type: `sts_interfaces/srv/FinishInput`. It declares the end of both input streams.

```text
builtin_interfaces/Time last_ego_stamp
uint64 last_event_id
---
bool finished
builtin_interfaces/Time last_ego_stamp
uint64 last_event_id
uint64 last_window_id
```

The node finishes only when it has accepted an ego sample and both request values equal
its last accepted ego stamp and event ID. Zero stands for no event. It then publishes
every open window with `CLOSURE_END_OF_INPUT`. Otherwise it changes nothing. The response
always holds the node's own values. Later input is rejected, and a repeated request gets
the same answer. The caller first waits until no new braking event has arrived for 1 s
after the last sample, because the detector may still be working.

## ActorStateArray v1 and ActorState v1 approved contract

**Status:** Approved by the product owner on 2026-12-31. Implemented and tested between
Python and C++ on macOS the same day and on Ubuntu 24.04 CI on 2027-01-01. See the
[approved lesson](engineering-notes/M3_LESSON.md#3-proposed-messages-actorstate-v1-and-actorstatearray-v1)
and [QoS](QOS.md#approved-m3-source-endpoints).
Topic: `/sts/actors/tracked`. Type: `sts_interfaces/msg/ActorStateArray`.

```text
# ActorStateArray
std_msgs/Header header
ActorState[] actors
```

```text
# ActorState
uint8 CLASS_UNKNOWN=0
uint8 CLASS_VEHICLE=1
uint8 CLASS_CYCLIST=2
uint8 CLASS_PEDESTRIAN=3

uint32 track_id
uint8 classification
geometry_msgs/Point position
float64 yaw_rad
geometry_msgs/Vector3 velocity
geometry_msgs/Vector3 size
bool yaw_valid
bool velocity_valid
bool size_valid
```

Every provider, synthetic, ground-truth or perception, publishes this same message.

- `header.stamp` is the source time that all actors in the message describe.
  `header.frame_id` is `base_link`, with the [origin](TF_TREE.md#base_link-origin) on the
  ground below the middle of the rear axle.
- `actors` is sorted by `track_id`, with each ID at most once. IDs start at 1 and keep their
  meaning during one run of the source. A restarted source starts a new set of IDs.
- An empty array means that the provider looked and found nobody. A missing message means
  that nothing is known.
- `position` is the centre of the actor's box in metres: x forward, y left, z up. It is
  always valid, because an actor without a position is left out.
- `yaw_rad` is the heading relative to the ego heading in radians, positive to the left,
  from -π to π.
- `velocity` is the velocity **over ground** in m/s, written along the `base_link` axes. It
  is not relative to the ego vehicle. On a straight road the closing speed is the ego speed
  minus `velocity.x`. `EgoState v1` has no turning rate, so curves need their own rule in M5.
- `size` is length, width and height of the box in metres.
- A validity flag that is false means that the matching value is a `0.0` placeholder and
  must not be used.
- Version 1 carries no uncertainty. A valid value is not a promise that it is exact.

## Signals-to-Semantics topics

| Topic | Intended payload | Status |
| --- | --- | --- |
| `/sts/ego/state` | `sts_interfaces/EgoState` | **Implemented and cross-language verified** (v1) |
| `/sts/actors/tracked` | `sts_interfaces/ActorStateArray` | Implemented and verified on macOS and Ubuntu 24.04 CI (v1, M3) |
| `/sts/risk/actors` | `ActorRiskArray` | Planned |
| `/sts/events/braking` | `sts_interfaces/BrakeEvent` | Implemented and verified on macOS and Ubuntu 24.04 CI (v1, M2.3C/D) |
| `/sts/scenario/window` | `sts_interfaces/ScenarioWindow` | Implemented and verified on macOS and Ubuntu 24.04 CI (v1, M2.4B) |
| `/sts/actors/ranked` | `RankedActorArray` | Planned |
| `/sts/scenario/evidence` | Evidence payload; exact interface not yet approved | Planned |
| `/sts/scenario/semantics` | `ScenarioSemantic` | Planned |
| `/sts/visualization/markers` | `visualization_msgs/MarkerArray` | Approved for M4.3, see the [lesson](engineering-notes/M4_3_LESSON.md#2-what-is-drawn) |

## Contract checklist for implementation

Before a topic or custom message becomes **Implemented**, document and test:

1. Producer and consumer responsibilities.
2. Exact message type and schema.
3. Header, clock, and timestamp semantics.
4. Frame IDs and required TF relationships.
5. Units and coordinate conventions.
6. Stable actor, event, scenario, and track identity rules where applicable.
7. Valid, unavailable, invalid, and non-applicable value representation.
8. Ordering and array consistency rules.
9. QoS profile and compatibility tests.
10. Cross-language serialization behavior when both `rclcpp` and `rclpy` consume
    the contract.

Changing an approved contract requires explicit review and, when architectural,
an ADR. It must never happen silently inside a producer or consumer.
