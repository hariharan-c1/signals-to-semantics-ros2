# M2.3C — Connect the braking detector to ROS 2

**Versioned input contract.** The experiments below used strict zero tolerance.
[M2.3E](M2_3E_STANDSTILL_TOLERANCE.md) amends the input domain and startup
configuration. Add `standstill_tolerance_mps: 0.10` to ros__parameters for
signed standstill measurements down to −0.10 m/s inclusive. Use `0.0`
for the historical domain. Both settings require an explicit read-only
double. Values below the limit leave accepted history intact. Preserve
signed velocities in conditioning, boundaries and raw medians.

**Status:** Product owner approved the complete local M2.3C scope. Implemented,
verified locally and [independently reviewed](M2_3C_ROS_ADAPTER.md#independent-review).

The [M2.3B core](M2_3B_BRAKING_CANDIDATES.md) has been implemented,
tested and independently reviewed locally. This proposal connects that
library to the existing ego state stream using [ADR-010](../adr/ADR-010-braking-candidates.md).
The following contract supersedes the earlier draft alternatives for M2.3C.
The [ROS interface catalogue](../ROS_INTERFACE_SPEC.md) and
[QoS policy](../QOS.md) must record the approved values before coding.

## 1. ROS graph and node responsibility

```text
/vehicle/odometry              nav_msgs/msg/Odometry
        |
        v
ego_state                      implemented
        |
        v
/sts/ego/state                 sts_interfaces/msg/EgoState
        |
        v
event_detector                 proposed ROS node
        |                      owns one BrakingDetector instance
        v
/sts/events/braking             sts_interfaces/msg/BrakeEvent
        |
        v
future scenario window manager (M2.4)
```

Install executable `event_detector_node` in the existing
`sts_event_detector_cpp` package. Its default node name is
`event_detector`. It subscribes to the existing EgoState contract,
validates inputs, calls the library once per observation and publishes
one message for every returned candidate, including weak and unavailable
velocity evidence. It owns the persistent detector and uses the
single-threaded executor through `rclcpp::spin`.

The library needs to process samples sequentially because every update
depends on the preceding filtered velocity and state. A subscription
callback receives a delivered message. The executor schedules the
callback. The publisher serializes a candidate for subscribers. ROS
parameter services expose the startup configuration. The C++ class
continues to calculate EMA, the trigger, medians and extrema.

Reading: [Jazzy executors](https://github.com/ros2/ros2_documentation/blob/jazzy/source/Concepts/Intermediate/About-Executors.rst).

## 2. Input, source time and continuity

- Accept only `base_link` as header frame. Reject a nanoseconds component
  outside [0, 1000000000), invalid velocity flag, non-finite velocity and
  negative forward velocity. The signed negative velocity case is outside
  the M2.3B forward-driving evaluation domain.
- Use `int64_t(sec) * 1000000000 + nanosec` with integer arithmetic.
  Canonical signed seconds are supported, including epochs before zero.
  Negative timestamps must be serialized back using normalized seconds
  and nonnegative nanoseconds.
- Use the incoming longitudinal velocity only, because the library derives
  its own conditioned acceleration and jerk. EgoState derivative flags do
  not gate this separate conditioning path.
- Suppress rejected observations, including duplicate or decreasing stamps,
  without altering the detector's accepted sample history. Maintain rejection
  and reset observability through logs and the core telemetry counters.
- A discontinuity greater than the configured maximum accepted-sample gap
  discards a running candidate, closes an eligible pending candidate using
  the preceding segment's available evidence, and resets filter history.
  The new sample becomes history for the next segment. An interrupted
  tentative onset is cleared. There is no wall-time or end-of-stream flush.
  A restarted or rewound recording starts with a fresh node instance.

For a clean short brake the library reports start 2.05 s, end 2.40 s
and confirmation 2.65 s. Publication happens when the closing observation
is processed. Its decision stamp remains 2.65 s even if DDS or executor
scheduling delays the callback.

Reading: [Jazzy Time.msg](https://github.com/ros2/rcl_interfaces/blob/jazzy/builtin_interfaces/msg/Time.msg).

## 3. Proposed BrakeEvent v1 wire schema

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

Generate this in `sts_interfaces` by adding the message and
`builtin_interfaces` dependency to the existing interface generation.
The same definition generates C++ and Python types. A Python test consumer
must observe the actual C++ publisher output.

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
header.stamp. Confirmed intervals retain the core timestamps. The experimental
100 ms timing adjustment remains an evaluation result, and later review can
consider an additional estimate with explicit provenance.

The output flag can be mapped from the gap counter change in the same update
that returns a candidate, using serialized callbacks. An input gap does not
necessarily erase all post evidence. If one or more eligible pre-gap samples
were received on each side, the core may still provide both medians.

For the clean short example, boundary velocities are 14.85 and 14.10 m/s,
while the independently measured medians are 15.0 and 14.1 m/s. The reported
drop is 0.90 m/s. Deriving it by subtracting boundary velocities would change
Method C. Future M2.4 must associate candidate IDs and intervals with retained
observations. Recording/run identity is added when associating runs with
stored scenarios, since a local event number repeats after restart.

## 4. Proposed QoS and startup

| Endpoint | Reliability | History | Depth | Durability |
| --- | --- | --- | ---: | --- |
| EgoState subscription | Reliable | Keep Last | 10 | Volatile |
| BrakeEvent publication | Reliable | Keep Last | 10 | Volatile |

Leave deadline, lifespan and liveliness at defaults. The input matches the
existing publisher, which remains governed by EgoState v1. The output follows
the approved event-delivery direction. Reliable DDS supports retransmission.
Keep Last depth bounds the middleware history. Volatile durability means a
new subscriber receives new events after matching. Start downstream
recorders and consumers before beginning a drive or replay.

The DDS queue and the library's 256-observation buffer serve distinct
purposes. A callback can only use observations it actually receives.
Reliable QoS does not recover an Odometry sample that was lost upstream,
provide persistence across restart, or guarantee absence of queue overflow
under overload. Measure delivered input and event counts during verification.

Reading: [Jazzy QoS policies](https://github.com/ros2/ros2_documentation/blob/jazzy/source/Concepts/Intermediate/About-Quality-of-Service-Settings.rst).

## 5. Startup parameters

Install an explicitly selected `config/development.yaml` for the node
under the package share directory. These values reproduce the tested synthetic
configuration. Require all ten parameters at startup and reject unspecified,
wrong-type, out-of-range or incompatible configurations with a nonzero exit.
Declare parameters read-only to keep the runtime configuration consistent
with the persistent detector. Full parameters can be saved using
`ros2 param dump /event_detector` for experiment reproducibility.

| Parameter (double) | Development value | Constraint |
| --- | ---: | --- |
| ema_tau_s | 0.15 | finite, positive |
| a_min_mps2 | −1.3355918960530604 | finite, negative |
| j_min_mps3 | −6.227569436108014 | finite, negative |
| min_delta_v_mps | 0.8 | finite, nonnegative |
| hint_max_age_s | 0.10 | finite, nonnegative |
| entry_sustain_s | 0.10 | finite, positive |
| min_duration_s | 0.25 | finite, positive |
| merge_gap_s | 0.20 | finite, positive |
| max_input_gap_s | 0.25 | finite, positive |
| evidence_window_s | 0.20 | finite, positive, at most merge_gap_s |

Convert durations to nearest integer nanoseconds once, checking representable
range before conversion and validating constraints in the integer representation.
Require strictly positive durations to remain at least 1 ns. Reject a
window larger than the merge interval in either representation. Tau stays in
seconds. The core retains its explicit configuration API and fixed capacity.
Align the detector maximum gap with the existing ego estimator's 0.25 s
development setting. If a trial changes that setting, document both values.

The ten parameters are probes, pending data-based calibration. The seven
misses identified in M2.3B remain a detector research issue, to be assessed
against realistic input separately from the ROS adapter.

## 6. Proposed implementation and local acceptance

- Add and generate the interface. Link the executable against the existing
  detector library, `rclcpp`, `rcl_interfaces`, `builtin_interfaces`
  and `sts_interfaces`. Declare dependencies in the manifest, install
  the node and config, and follow the existing macOS build patterns.
- Add the thin node adapter and explicit mapping/validity checks.
  Observe rejected frames, stamps, velocities, arithmetic, input gaps and
  capacity losses. Reuse the library for every valid sample. The node only
  publishes actual candidate emissions and must not filter evidence classes.
- Build the interfaces and affected packages in the locked Pixi environment.
  Run existing detector tests, the Python/C++ synthetic regression and
  earlier unit and ROS integration suites.
- Verify the actual installed event node via a Python fixture. Check exact
  field values, identity and stamps, validity and evidence enum mapping,
  including normal, below-threshold, and missing-median events. Test normal
  and gap closure. Verify input/output endpoints match the proposed QoS.
  Capture the clean short fixture from the existing C++ estimator through
  the new detector as a two-node smoke test. Use controlled delivery, bounded
  waits and assertions. Compare finite numeric fields to the core within
  1e-9 absolute tolerance on these fixtures.
- Check that invalid configuration fails at startup and runtime parameter
  mutation is rejected. Include a signed-epoch conversion check and ensure
  no early publication at the inclusive merge boundary.
- Record build, test, cross-language smoke results and ROS observations in
  the shared handoff. The broader M2.3D acceptance will exercise the full
  ROS boundary matrix, callback-delay invariance, irregular streams and
  failure recovery with measured timing and delivery.

## 7. CLI lab after implementation

From the activated, built and sourced workspace, use these commands
while the new node is running with the supplied development configuration:

```bash
ros2 interface show sts_interfaces/msg/BrakeEvent
ros2 node info /event_detector
ros2 topic info /sts/ego/state --verbose
ros2 topic info /sts/events/braking --verbose
ros2 topic echo /sts/events/braking
ros2 param get /event_detector ema_tau_s
ros2 param dump /event_detector
```

The interface command displays types and field names. The node command
reveals its subscriptions and publishers. The detailed topic commands
inspect discovered connections and QoS. Echo displays events published
after matching. Parameter commands reveal the effective configuration.
These let an engineer diagnose whether a failure originates in the graph,
serialization, configuration, delivery or the braking algorithm.

## Self-check

1. If a sample at source time 2.65 s reaches the callback much later,
   what should be stored in BrakeEvent.header.stamp?
2. Why should a duration-qualified event below 0.8 m/s still be sent?
3. If an event's pre-median is valid and its post-median is unavailable,
   what do the numeric placeholders and validity fields tell the consumer?
4. Which layer controls delivery history, and which retains observations
   for physical decisions?

**Answers.** The source time 2.65 s. Later context can assess weak braking.
The available median remains meaningful, while the missing post median
and drop are unavailable. DDS history is controlled by QoS, and the detector
library controls its own observation buffer.
