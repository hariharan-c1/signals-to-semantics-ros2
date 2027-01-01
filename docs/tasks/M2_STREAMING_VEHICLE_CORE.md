# M2 — Streaming Vehicle Core

**Status:** Implemented — v0.2 accepted by the product owner on 2026-12-28. M2.2D ego-state integration verified on macOS and Ubuntu 24.04 CI. M2.3C implementation independently reviewed. M2.3D acceptance checks passed on macOS and Ubuntu 24.04 CI, with local reference rate gates passed and independently reviewed. M2.3E standstill tolerance independently reviewed and verified on macOS and Ubuntu 24.04 CI. The M2.4A window core is implemented and verified on macOS and Ubuntu 24.04 CI. The M2.4B window message and node are implemented and verified there too, and so are the M2.4C whole-chain checks.\
**Release:** v0.2 Streaming Vehicle Core\
**Branch:** `feat/streaming-vehicle-core`\
**Architecture authority:** [V2 baseline](../DESIGN_SESSION_0_V2.md) and [V3 amendment](../DESIGN_SESSION_1_V3.md)

## Objective and delivery boundary

Implement the approved deterministic, causal conversion of an ego odometry stream
into the existing `EgoState v1` contract, with separate numerical and ROS verification.
M2.0, M2.1, and M2.2A were documentation-only: this task and the
[engineering note](../engineering-notes/M2_STREAMING_VEHICLE_CORE.md) record the
approved decisions and verification requirements. Those documentation steps did
not establish test evidence. M2.2B now provides local implementation and estimator
unit evidence; it does not establish ROS end-to-end runtime acceptance.

M1 / v0.1 ROS 2 Foundation is **Implemented / Accepted**; its contracts and
[evidence](../engineering-notes/M1_ROS2_FOUNDATION.md) remain unchanged. M2 / v0.2
is **Implemented** and [accepted](#v02-acceptance-record). Later milestones remain **Planned**. The release roadmap also
includes event detection and rolling temporal state. M2.3B and M2.3C approvals
and evidence are recorded below. The M2.4A rolling-history core and its M2.4B
ROS node are implemented. Local M2.4C measurements are recorded below.
Production calibration is pending.

Relevant decisions: [ADR-002](../adr/ADR-002-cpp-python-boundary.md),
[ADR-004](../adr/ADR-004-online-vs-offline.md), and
[ADR-007](../adr/ADR-007-standard-ros-interfaces.md). Applicable contracts:
[ROS interfaces](../ROS_INTERFACE_SPEC.md), [QoS](../QOS.md),
[TF tree](../TF_TREE.md), and [online/offline modes](../ONLINE_VS_OFFLINE.md).

## Approved input and output contract

| Item | Approved M2.0/M2.1 decision |
| --- | --- |
| Input topic | `/vehicle/odometry` |
| Input type | `nav_msgs/Odometry` |
| Production package / node | `sts_ego_state_cpp`, C++ / `rclcpp`; ROS node `ego_state`; implemented locally in M2.2B; M2.2D node-level ROS integration verified on macOS and Ubuntu 24.04 CI |
| Primary longitudinal velocity source | `twist.twist.linear.x`, signed m/s |
| Required twist frame | `child_frame_id == "base_link"` before interpreting `linear.x` as ego longitudinal velocity |
| Pose | `nav_msgs/Odometry.pose` is intentionally not used to reconstruct velocity in M2 |
| TF2 | No TF2 conversion in M2 |
| Measurement/source time | Input `header.stamp`; zero is permitted as an initial simulation/replay timestamp |
| Output topic and type | `/sts/ego/state`, `sts_interfaces/EgoState` (`EgoState v1`) |
| Output timestamp | Preserve the input `header.stamp` exactly in `EgoState.header.stamp` |
| Output frame | `EgoState.header.frame_id = "base_link"` |
| Output QoS | Existing Reliable, Keep Last, depth 10, Volatile profile remains unchanged |
| Input QoS | KEEP_LAST, depth 5 (100 since [M4.1](../QOS.md#approved-m41-queues-and-transport)), BEST_EFFORT, VOLATILE; deadline/lifespan/liveliness remain defaults; use `rclcpp::SensorDataQoS()` semantics |
| Gap limit | `max_sample_gap_s = 0.25` s; finite positive ROS parameter; discontinuity iff `dt > max_sample_gap_s` |
| Filtering | No smoothing/filtering in the first implementation |
| Physical clipping/clamping | None |
| Deterministic unit-test absolute tolerance | `1e-9` for valid computed numeric quantities |

Odometry pose is expressed in `header.frame_id`; its twist is expressed in
`child_frame_id`. The output body frame follows the validated twist frame, not the
pose frame. A different or missing child frame cannot be treated as `base_link` or
fixed by merely relabeling the output; it fails the input precondition. M2 performs
no transform lookup or conversion to accommodate it.

The original thesis derived kinematics from ego pose because direct vehicle
telemetry was not assumed available. The ROS input already supplies velocity
through Odometry twist. Pose-derived reconstruction is deferred to a later
offline-parity/replay/regression study and must not be implemented in M2.

## Finalized M2.1 subscription and parameter contract

Odometry is timely streaming state: prioritize freshness with the semantics of
`rclcpp::SensorDataQoS()`, retaining at most the latest five samples in the
subscription history. A BEST_EFFORT subscription is compatible with both
BEST_EFFORT and RELIABLE publishers under ROS 2 requested/offered reliability
rules, provided the other QoS policies are compatible. Compatibility does not
guarantee receipt of every sample. The approved profile and future compatibility
tests are recorded in [QoS policy](../QOS.md).

The ROS parameter `max_sample_gap_s` has approved default `0.25` seconds and must
be finite and strictly positive. Reject zero, negative, NaN, or infinite parameter
values before they can be used. The discontinuity comparison is strictly `>`;
an exact 0.25 s interval is continuous with the default parameter. Frame semantics
and derivative equations are fixed contracts, not configurable parameters.

## M2.2A approved package/API design — implemented locally in M2.2B

```text
sts_ego_state_cpp
├── ROS-facing EgoStateNode
└── ROS-independent EgoKinematicsEstimator
```

```yaml
package: sts_ego_state_cpp
estimator class: EgoKinematicsEstimator
executable: ego_state_node
ROS node name: ego_state
```

Frozen layout, now present in the M2.2B package:

```text
sts_ws/src/sts_ego_state_cpp/
├── CMakeLists.txt
├── package.xml
├── include/sts_ego_state_cpp/ego_kinematics_estimator.hpp
├── src/ego_kinematics_estimator.cpp
├── src/ego_state_node.cpp
└── test/test_ego_kinematics_estimator.cpp
```

### Responsibility and API boundary

- `EgoStateNode` is ROS-facing. It validates `child_frame_id`, the ROS timestamp
  representation, parameter input, and message contracts before forwarding data.
  It owns subscription/publication, output-frame assignment, source-stamp
  preservation, and logging/diagnostics. Failed frame/component validation does
  not call the estimator or mutate its history.
- `EgoKinematicsEstimator` accepts `int64_t timestamp_ns` and
  `double velocity_mps`. It must not depend on ROS messages, DDS, executors,
  logging, or frame names. It owns numerical validation, ordering, continuity,
  history, and causal finite-difference behavior. The input velocity has already
  been checked for the required twist frame by the node.
- Ordering and gap comparisons use integer nanoseconds. Validate
  `max_sample_gap_s` as finite and positive, then convert it once when establishing
  the accepted configuration into an integer nanosecond threshold, not on every
  sample. The default `0.25` s corresponds exactly to `250000000` ns. Discontinuity
  is strictly `dt_ns > threshold_ns`; only a positive continuous delta is converted
  to seconds for derivative calculation. Conversion must preserve M2.1 boundary
  behavior at nanosecond resolution; no new rounding/clamping policy is approved.
  Integer timestamp arithmetic must avoid overflow for supported inputs.
- `EgoStateNode` owns its estimator instance. No global/static estimator state is
  permitted; independent nodes and test fixtures have independent history.

### History and optional quantities

Use one optional history object, rather than independent mutable validity
booleans. That object contains the last accepted timestamp in nanoseconds, signed
velocity in m/s, and an optional previous valid acceleration in m/s². Use
`std::optional<double>` for unavailable acceleration/jerk inside the estimator;
absence is different from a valid physical zero. Never store a non-finite
acceleration as present valid history.

| Representation | Conceptual state |
| --- | --- |
| No history object | `EMPTY` |
| History present, acceleration absent | `HAVE_VELOCITY` |
| History present, valid acceleration present | `HAVE_ACCEL` |

These states emerge from history presence and its optional acceleration. Do not
maintain a separate mutable state enum that can disagree with history. Jerk is an
optional output; a previous jerk is not required in derivative history.

### Update result and ROS mapping

The update result must distinguish accepted, accepted-reset, and rejected outcomes
and carry enough reason information for node diagnostics. These are semantic
categories; exact enum identifiers, result/member names, and private method names
are not frozen here.

| Outcome | Required result and history behavior |
| --- | --- |
| Accepted | Output contains current valid velocity/time and optional valid A/J. Includes first-sample warm-up, ordinary continuous updates, and valid A with non-finite J; retain history as specified by M2.1. |
| Accepted-reset | Output contains current valid velocity/time, with A/J absent. A large gap or non-finite calculated A clears derivative history and retains the current velocity/time baseline. |
| Rejected | No output and no history mutation, including duplicate/decreasing timestamps and non-finite input velocity. |

The estimator reports outcomes/reasons without logging or publishing. The node
emits the required warning for `dt <= 0`, diagnoses other outcomes, and publishes
one `EgoState` for each accepted or accepted-reset result. It maps present A/J
optionals to numeric fields with true validity flags, and absent optionals to
`0.0` placeholders with false flags. Accepted velocity is valid. Rejected results
produce no ROS publication. The existing source stamp, `base_link` frame, units,
field order, and QoS contract remain unchanged.

### Testing boundary and implementation discretion

Pure estimator logic is tested with GoogleTest through ament, using
`test/test_ego_kinematics_estimator.cpp`. Unit tests must link only what is needed
for the ROS-independent estimator and test harness; they require no DDS, ROS graph
startup, ROS messages, or executor. ament supplies build/test integration, not a
middleware runtime dependency for the estimator. ROS integration tests separately
verify message validation, serialization, publication, callback-delay invariance,
and QoS compatibility.

The estimator header (`.hpp`) declares the C++ API and types shared with callers;
its implementation (`.cpp`) defines the numerical behavior. The node `.cpp` owns
the ROS adaptation. A constructor establishes validated configuration and empty
history before updates; `explicit` on a converting constructor prevents accidental
implicit construction from a configuration scalar. The
[engineering note](../engineering-notes/M2_STREAMING_VEHICLE_CORE.md) explains
these concepts, optionals, and ownership in detail. Exact constructor signatures,
unnecessary private method names, and enum identifiers may be chosen clearly
during implementation without changing the approved behavior.

Do not create the planned package, C++, CMake, `package.xml`, tests, or any other
runtime files in M2.2A. This design refines representation and responsibility only;
M2.1 equations, validity transitions, parameter default, input/output QoS, numerical
tolerance, rejection, and derivative-recovery semantics remain frozen.

## Approved causal estimator behavior

State is based on accepted source samples. Let `t_k` be the current source time,
`v_k` its longitudinal velocity, and `dt = t_k - t_(k-1)` in seconds, measured
against the last accepted sample.

Validate timestamp components before conversion: `sec` must be a signed 32-bit
integer and `nanosec` an integer in `[0, 999999999]`, as in the standard ROS Time
representation. Reject malformed components without silently normalizing them,
publishing, or updating state. `(sec=0, nanosec=0)` is permitted. Form an exact
integer nanosecond timestamp, compare ordering and subtract at nanosecond
resolution. Compare a strictly positive delta with the configured integer
nanosecond gap threshold; convert to seconds only for derivatives. Do not subtract
floating-point absolute timestamps: it can erase a small interval at a large epoch.

For continuous accepted samples, use the fixed backward differences:

```text
a_k = (v_k - v_(k-1)) / (t_k - t_(k-1))
j_k = (a_k - a_(k-1)) / (t_k - t_(k-1))
```

Acceleration is a causal backward finite difference. Jerk is a causal backward
finite difference between valid accelerations associated with their source sample
times. Only current and previously accepted information may contribute; future
samples, centered differences, and completed-window smoothing are excluded.

Conceptual states are frozen:

- `EMPTY`: no accepted velocity/time baseline.
- `HAVE_VELOCITY`: accepted velocity/time baseline; no valid acceleration history.
- `HAVE_ACCEL`: accepted velocity/time baseline plus valid acceleration history.

The state tracks available derivative history, not whether the last jerk was valid.
`V`, `A`, and `J` below denote true velocity, acceleration, and jerk validity flags;
every unlisted flag is false and its numeric field uses the v1 `0.0` placeholder.

| Incoming sample / state | Publication and next state |
| --- | --- |
| First valid sample in `EMPTY` | Publish V only; retain current velocity/time; transition to `HAVE_VELOCITY`. |
| Next continuous sample in `HAVE_VELOCITY`, finite acceleration | Publish V/A; retain current velocity/time and valid acceleration; transition to `HAVE_ACCEL`. |
| Further continuous sample in `HAVE_ACCEL`, finite acceleration and jerk | Publish V/A/J; retain current velocity/time and acceleration; remain `HAVE_ACCEL`. |
| `dt <= 0` | Reject, warn, publish nothing, and leave state and all history unchanged. Covers duplicate/decreasing source timestamps. |
| Invalid/missing child frame, malformed timestamp, or non-finite input velocity | Reject, publish nothing, and leave state and all history unchanged. |
| `dt > max_sample_gap_s` (default `0.25` s) | Accept current velocity, reset derivative history, publish V only, retain current velocity/time, and transition to `HAVE_VELOCITY`. |
| Non-finite calculated acceleration | Retain current valid velocity/time as the new baseline, publish V only, reset derivative history, and transition to `HAVE_VELOCITY`. |
| Valid acceleration but non-finite calculated jerk | Publish V/A with jerk invalid, retain current velocity/time and valid acceleration history, and remain `HAVE_ACCEL`. |
| Every otherwise accepted sample | Publish one `EgoState` with the preserved source stamp and `base_link` frame. |

Frame, timestamp-component, and input-velocity validation precedes state mutation;
ordering rejection precedes gap handling; gap handling precedes derivative
calculation. Non-finite derivative recovery applies only to otherwise accepted
inputs, so it does not override input rejection. No physical clipping/clamping is
used, including for finite extreme values.

Zero time must be distinguished from absence of estimator history: a first sample
at `t=0` is allowed; a later duplicate at `t=0` is rejected by `dt <= 0`. Rejected
samples do not become the reference for any later difference. A gap equal to the
approved limit does not satisfy the strict `>` discontinuity condition.
After a gap reset, the next continuous accepted sample has valid acceleration and
invalid jerk; the following continuous sample can have both derivatives valid.

The existing per-field validity flags and SI units remain unchanged. An invalid
acceleration or jerk uses `0.0` only as the `EgoState v1` transport placeholder;
consumers must check the matching flag. A physical zero with a true flag is valid.
Non-finite results must never be advertised as valid. M2.1 freezes the derivative
recovery policies above and deterministic unit-test absolute tolerance `1e-9`.
Check validity flags, source timestamps, frames, publication counts, and states
exactly; numerical tolerance does not apply to timestamp ordering or gap decisions.

## Deterministic reference sequence

Assume `child_frame_id = "base_link"`, finite velocities, and the default
`max_sample_gap_s = 0.25`, making every 0.10 s interval continuous. Every listed
sample publishes with velocity valid and with its input source timestamp preserved.
Times are seconds, velocity is m/s, acceleration is m/s², and jerk is m/s³.

```ini
t=0.00, v=10.00 -> a invalid, j invalid
t=0.10, v=10.00 -> a=0.0,  j invalid
t=0.20, v=9.80  -> a=-2.0, j=-20.0
t=0.30, v=9.60  -> a=-2.0, j=0.0
t=0.40, v=9.40  -> a=-2.0, j=0.0
```

These are the approved mathematical reference values. M2.2B unit tests compare
computed outputs against them using absolute tolerance `1e-9`, with exact checks
of timestamps and optional presence. M2.2D verifies the same sequence through the
installed node: ROS frame, validity flags, placeholders, source stamps, and
publication count.

## M2.1 deterministic test matrix

Unless stated otherwise, each row starts with `EMPTY`, required `base_link` child
frame, default gap parameter `0.25`, and canonical source timestamps. `(t,v)` pairs
use seconds and m/s; derivative units remain m/s² and m/s³. For pure estimator
tests, compare each valid numeric result with absolute tolerance `1e-9` and check
optional presence, exact nanosecond timestamps, update outcomes, and history
transitions. Node-boundary tests check numeric placeholders, validity flags,
exact source stamps, output frame, and publication count. Frame and ROS component
validation cases belong to that boundary, not to the scalar estimator API.
This matrix remains the approved acceptance contract. M2.2B implements estimator
unit cases; M2.2D implements the ROS boundary, parameter, and integration cases.
Executed local evidence is recorded separately below.

| Case / test layer | Deterministic input or stimulus | Expected result |
| --- | --- | --- |
| Constant velocity / unit | `(0,10), (.1,10), (.2,10), (.3,10)` | V → V/A → V/A/J → V/A/J; valid A and J are zero; `HAVE_VELOCITY` then `HAVE_ACCEL`. |
| Constant acceleration / unit | `(0,1), (.1,1.2), (.2,1.4), (.3,1.6)` | Warm-up V → V/A → V/A/J; valid A = 2, valid J = 0. |
| Braking onset / unit | Complete M2.0 reference sequence above | A = 0, -2, -2, -2 after first sample; J = -20, 0, 0 after first valid A; correct flags and states. |
| Irregular positive intervals / unit | `(0,1), (.05,1.1), (.20,1.4), (.40,1.8)` | Use actual intervals .05, .15, .20; valid A = 2, valid J = 0 with normal warm-up. |
| Signed reverse motion / unit | `(0,-1), (.1,-1.2), (.2,-1.4)` | Preserve negative V; A = -2; final J = 0; no magnitude conversion or clipping. |
| First timestamp zero / unit + ROS boundary | First source components `(0,0)`, V = 10 | Accept and preserve zero stamp; publish V only, transition to `HAVE_VELOCITY`; normal recovery on later increasing stamps. |
| Duplicate timestamp / unit + ROS boundary | `(0,10), (.1,10), (.1,99), (.2,9.8)` | Third input rejected with warning, no publication/history change; last A = -2, J = -20 from accepted history. |
| Decreasing timestamp / unit + ROS boundary | `(0,10), (.1,10), (.05,99), (.2,9.8)` | Third input rejected with warning, no publication/history change; last A = -2, J = -20. |
| Exact .25 s gap boundary / unit | `(0,0), (.25,.5), (.5,1)` | No reset at 250000000 ns; V → V/A → V/A/J, A = 2 and final J = 0. |
| Greater-than-.25 gap / unit | `(0,10), (.1,10), (.350000001,20), (.450000001,20), (.550000001,20)` | 250000001 ns gap accepts V = 20, publishes V only, resets to `HAVE_VELOCITY`; then V/A with A = 0, then V/A/J with J = 0. |
| NaN/+Inf/-Inf input / unit + ROS boundary | In separate runs inject each after `(0,10), (.1,10)` at .15, then send `(.2,9.8)`; repeat injections in `EMPTY` | No publication or state change for each injection; final A = -2, J = -20; `EMPTY` remains empty on rejection. |
| Wrong/missing child frame / ROS boundary | Inject `child_frame_id = "odom"` or `""` at .15 after `(0,10), (.1,10)`, then valid `(.2,9.8)`; also test from `EMPTY` | Reject with no publication/state change; no TF2/relabeling; subsequent accepted history produces A = -2, J = -20. |
| Rejected-sample history preservation / unit + ROS boundary | Repeat ordering, velocity, frame, and malformed-stamp rejections in `EMPTY`, `HAVE_VELOCITY`, and `HAVE_ACCEL`; compare with a run omitting rejected samples | Same later values, flags, state, accepted source stamps and publication sequence; rejections add zero publications. |
| Malformed timestamp components / ROS boundary | `nanosec = 1000000000`; at an untyped validation boundary also noninteger/out-of-range components; then a valid increasing sample | Reject rather than carry/borrow/normalize components; preserve state and history. Wire-typed `sec`/`nanosec` cannot represent values outside their integer types. |
| Nanosecond ordering / unit + ROS boundary | Large epoch `sec = 2000000000`, successive `nanosec = 0,1,2`, V = 0 throughout; duplicate/decrease by 1 ns | Positive 1 ns intervals are accepted and produce zero derivatives after warm-up; duplicate/decrease rejected before float conversion. |
| Non-finite acceleration / unit | Let `B = 2^1023` (finite float64). `(0,-B), (.125,B), (.25,B), (.375,B)`; also `(0,0), (.125,B), (.25,B), (.375,B)` to exercise division overflow | Subtraction or division overflow gives V only with current valid V as baseline and `HAVE_VELOCITY`; next continuous constant samples recover V/A then V/A/J with zero derivatives. |
| Non-finite jerk / unit | Let `U = 2^1019`. `(0,0), (.125,-U), (.25,0), (.375,U)` | Finite A values -`2^1022`, +`2^1022`, +`2^1022`; jerk overflows at .25: publish V/A, retain +`2^1022` acceleration, remain `HAVE_ACCEL`; final J = 0 is valid. No clamping. |
| Callback-delay invariance / estimator harness + ROS integration | Replay the same source-stamped inputs in the same order with different callback delays, ensuring identical delivered samples | Identical numerical outputs, flags, source stamps, and state transitions; callback intervals never substitute for source intervals. |
| BEST_EFFORT publisher / ROS integration | Odometry publisher KEEP_LAST 5, BEST_EFFORT, VOLATILE, remaining defaults; approved subscriber profile | Discover compatible endpoints and verify received accepted source samples produce correct EgoState; assert subscriber settings. Do not require lossless delivery from Best Effort. |
| RELIABLE publisher / ROS integration | Same profile as preceding row except publisher RELIABLE; approved BEST_EFFORT subscriber | Requested/offered reliability remains compatible; verify actual reception and accepted-sample outputs, with other policies held compatible. |
| Parameter validation / parameter boundary | Default .25, other finite positive values; zero, negative, NaN, +Inf, -Inf | Default .25 and finite positive values accepted; invalid values rejected before use; frame and equations remain fixed. |

This matrix separates deterministic numerical unit tests from message validation
and DDS/executor integration checks. Delivery differences under loss are not
callback-delay invariance failures unless the same samples were delivered.

Filtering is evaluated only after the deterministic raw causal baseline has been
verified and its noise sensitivity measured. No filtering constants are approved.
Later comparisons must state information horizons and avoid future-data leakage.

## M2.0 documentation acceptance — historical scope

- [x] Record the approved source, frame, time, derivative, rejection, gap, warm-up,
  publication, and filtering decisions without changing `EgoState v1`.
- [x] Explain the streaming concepts and thesis-to-ROS velocity-source decision in
  the engineering note, including the deterministic sequence.
- [x] Identify input QoS and `max_sample_gap_s` as M2.1 open decisions.
- [x] Distinguish implemented M1, in-progress M2 design, and planned runtime work.
- [x] Create no ROS package, production code, new schema, dependency, dataset,
  checkpoint, Dockerization, or placeholder component.

Those M2.0 open decisions are resolved by the approved M2.1 specification above.

## M2.1 documentation acceptance

- [x] Freeze input SensorDataQoS semantics, default gap parameter, timestamp
  validation, three estimator states, and all acceptance/recovery transitions.
- [x] Freeze no filtering, no physical clipping/clamping, and unit absolute
  tolerance `1e-9`; specify future package/estimator/node boundaries.
- [x] Record the complete deterministic test matrix with expected outputs and
  separate unit and ROS integration responsibilities.
- [x] Preserve `EgoState v1`, output QoS, M1 evidence, and documentation-only scope.

## M2.2A documentation acceptance

- [x] Freeze planned package layout, names, ROS/domain boundary, and scalar API.
- [x] Specify integer ordering/gap comparison and once-per-configuration conversion.
- [x] Derive conceptual states from one optional history object and optional A/J.
- [x] Specify diagnostic outcomes, rejection immutability, node ownership, ROS
  mapping, and GoogleTest/ament testing without middleware startup.
- [x] Explain headers/source files, constructors, `explicit`, `std::optional`, and
  ownership without freezing unnecessary implementation details.
- [x] Preserve M2.1 numerical behavior and create no runtime files.

Documentation completion through M2.2A did not mean that M2 runtime acceptance
criteria had passed. Package creation was separately authorized for M2.2B.
`EgoState v1`, approved numerical behavior, and M1 evidence remain unchanged.

## M2.2B local implementation and verification

`sts_ego_state_cpp` now contains the ROS-independent `EgoKinematicsEstimator`,
ROS-facing `EgoStateNode`, executable `ego_state_node`, package/build metadata,
and pure GoogleTest/ament estimator tests. ROS runtime/integration verification
was not part of M2.2B; it is recorded under M2.2D below. v0.2 remains **In Progress**. Event detection and
rolling temporal state remain **Planned** and are not implemented by this package.

Before hardening, **30 estimator GoogleTest cases passed locally**. Five ament
lint tools executed successfully: copyright, cpplint, CMake lint, uncrustify, and
XML lint. The installed cppcheck tooling skipped its four M2 file checks because
cppcheck 2.22.0 has known performance issues. The aggregate workspace count also
contained historical M1 result files; it was not a count of M2 estimator tests.

The pre-commit hardening adds an acceleration-overflow case starting in
`HAVE_ACCEL`, adds the requested nonzero jerk case with 0.10/0.20 s intervals,
and completes division-overflow warm-up recovery. All numeric assertions retain
absolute tolerance `1e-9`; no production behavior changes are included.
After hardening, **32 estimator GoogleTest cases passed locally** on 2026-10-02
(macOS arm64), with zero estimator errors/failures/skips. The selected build
finished both `sts_interfaces` and `sts_ego_state_cpp` successfully. The package
test run completed seven CTest entries without failure; five lint tools executed
successfully and cppcheck again skipped four file checks.

The package-only result report contains **57 records**, comprising seven CTest
wrappers, 32 estimator cases, and 18 lint file/check records: zero errors, zero
failures, four cppcheck skips. This count excludes historical M1 results and is
not a count of 57 distinct numerical tests. The ROS boundary/integration rows of
the M2.1 matrix were not exercised by M2.2B; see M2.2D below. No M2 Linux result
is claimed by M2.2B.

RoboStack/macOS incremental interface installation emitted `install_name_tool`
RPATH/signature diagnostics while colcon returned build success. This is an
environment observation, not evidence of a functional estimator failure. M2 ROS
runtime acceptance is not inferred from a successful build or pure unit tests.

## M2.2D ROS boundary and integration verification design

**Status:** Approved by the product owner on 2026-11-01 and implemented. Local
macOS and GitHub Actions Ubuntu 24.04 CI verification are recorded
[below](#m22d-local-verification). No production source file or behavior changed.

### Objective and boundary

Verify the installed `ego_state_node` executable over real DDS against the ROS
boundary, parameter boundary, and ROS integration rows of the
[M2.1 matrix](#m21-deterministic-test-matrix), and add `sts_ego_state_cpp` to
Linux CI. No production behavior, `EgoState v1`, topic, frame, QoS, parameter,
or estimator equation changes. Event detection, `BrakeEvent`, rolling temporal
state, filtering, noise sensitivity, and performance measurement remain out of
scope and Planned.

Before M2.2D, the GitHub Actions workflow built and tested only the three M1
packages, so its green runs on `feat/streaming-vehicle-core` were not M2 evidence.

### Harness

- Use ROS 2 Jazzy `launch_pytest`, following the M1.4 precedent, to launch the
  real installed `sts_ego_state_cpp/ego_state_node` with an isolated test-only
  `ROS_DOMAIN_ID`, temporary `ROS_LOG_DIR`, bounded shutdown, and the existing
  macOS child-process library-path restoration.
- The test process owns an `rclpy` probe node with: an Odometry publisher on
  `/vehicle/odometry` (profile per test); an `EgoState` subscriber on
  `/sts/ego/state` using the approved Reliable, Keep Last 10, Volatile profile;
  and a `/rosout` subscriber filtered to logger name `ego_state`.
- File: `sts_ego_state_cpp/test/test_ego_state_node_integration.py`,
  registered with `ament_add_pytest_test` (600 s CTest timeout). Added test-only
  `package.xml` dependencies: `ament_cmake_pytest`, `ament_index_python`, `launch`,
  `launch_pytest`, `launch_ros`, `python3-pytest`, `rclpy`; `nav_msgs`,
  `rcl_interfaces`, and `sts_interfaces` were already dependencies. All are present
  in the locked Pixi environment; no `pixi.toml` or `pixi.lock` change.
- On macOS only, the test registration passes the installed `sts_interfaces`
  library directory through `APPEND_LIBRARY_DIRS`. The in-process probe imports
  `sts_interfaces` type support whose RoboStack libraries rely on
  `DYLD_LIBRARY_PATH`, which macOS strips during colcon test activation (the M1
  child-process issue, here affecting the pytest process). The path comes from
  CMake discovery; Linux registration is unchanged.
- Each scenario launches a fresh node so estimator history starts `EMPTY`.
- Rejected alternative: in-process C++ GoogleTest of `EgoStateNode` would require
  moving the class out of `ego_state_node.cpp` into a header/library, changing the
  frozen M2.2A layout. Black-box testing verifies the shipped executable instead.

### Lockstep acknowledgement protocol

The node subscribes with BEST_EFFORT, so transport loss is permitted. To keep
boundary tests deterministic without assuming lossless delivery, the probe sends
one Odometry sample and waits, within a bounded timeout, for its acknowledgement:

| Expected outcome | Acknowledgement |
| --- | --- |
| Accepted / accepted-reset / non-finite jerk | One `EgoState` whose stamp equals the input stamp exactly |
| Rejected | One `ego_state` WARN `/rosout` record with the matching rejection reason, and no `EgoState` |

A missing acknowledgement fails the test; the probe never silently resends,
because a late acknowledgement could otherwise duplicate an input. After each
sequence a settle interval confirms the total publication count equals the
accepted count. A rejection run is compared with a control run that omits the
rejected samples: flags, stamps, frame, and count exactly; numerics within `1e-9`.

### Coverage map

| M2.1 row | Planned node-level check |
| --- | --- |
| Message mapping (reference sequence) | Exact source stamps, `base_link` frame, `0.0` placeholders with false flags, A/J within `1e-9`, one output per sample |
| First timestamp zero | `(0,0)` preserved; V only |
| Duplicate / decreasing timestamp | WARN, no output; later A = -2, J = -20 |
| NaN / +Inf / -Inf velocity | From `EMPTY` and after `(0,10), (.1,10)`; WARN, no output; recovery as specified |
| Wrong / missing child frame | `"odom"` and `""`, from `EMPTY` and mid-sequence; no relabeling |
| Malformed timestamp components | `nanosec = 1000000000`; wire types make other untyped cases unrepresentable |
| Rejected-sample history preservation | Rejections in `EMPTY`, `HAVE_VELOCITY`, `HAVE_ACCEL` versus control run |
| Nanosecond ordering | `sec = 2000000000`, `nanosec = 0, 1, 2`; duplicate and 1 ns decrease rejected |
| Callback-delay invariance | Reference sequence at wall spacings of lockstep-only, 0.05 s, and 0.40 s (exceeding the gap limit in wall time); identical outputs |
| BEST_EFFORT / RELIABLE publisher | KEEP_LAST 5, VOLATILE publisher with each reliability; discovered compatibility; correct outputs for delivered samples |
| Parameter validation | Default and `0.5` accepted (`0.5` makes a 0.30 s interval continuous); `0`, `-1`, `.nan`, `.inf`, `-.inf` exit non-zero with the startup error and publish nothing |

The YAML spellings `.nan`, `.inf`, and `-.inf` passed through `--ros-args -p`
reach the node as doubles: each case exits non-zero with the node's own
`max_sample_gap_s must be finite and positive` error, so no invalid-parameter case
is unexercised. Invalid values fail before the `EgoState` publisher is created.

### Measured QoS introspection limit

A local probe on 2026-11-01 (macOS arm64, RoboStack Jazzy) showed that ROS graph
introspection of the running node reports reliability (subscription
BEST_EFFORT, publisher RELIABLE) and durability (VOLATILE) but reports history
as UNKNOWN and depth as 0 for discovered endpoints. Integration tests can
therefore assert reliability and durability through discovery, but not
KEEP_LAST depths 5 and 10. Those remain verified by source review of
`rclcpp::SensorDataQoS()` and `rclcpp::KeepLast(10)`; no stronger claim is made.

### CI extension

Add `sts_ego_state_cpp` to the build and test package selections in
`.github/workflows/ros2-ci.yml`, giving the first Linux evidence for the 32
estimator unit tests and the new integration tests. CARLA, Docker, and GPU
remain excluded.

### Acceptance

- [x] All coverage rows pass locally (macOS arm64).
- [x] All coverage rows pass on GitHub Actions Ubuntu 24.04.
- [x] Missing-acknowledgement failure is demonstrated once by a temporary negative
  check, as in M1.4, without adding it to the repository.
- [x] Evidence counts are recorded separately from M1 and estimator-only counts.
- [x] v0.2 remains **In Progress**: event detection and rolling temporal state
  contracts are not yet approved.

### M2.2D local verification

Executed on 2026-11-01, macOS arm64, Pixi 0.81.0, RoboStack Jazzy, from `sts_ws/`
outside the execution sandbox (DDS discovery needs local networking):

```bash
pixi run --locked colcon build --packages-select sts_interfaces sts_ego_state_cpp
pixi run --locked bash -c 'source install/setup.bash; colcon test --packages-select sts_ego_state_cpp --return-code-on-test-failure --pytest-args -v'
pixi run --locked colcon test-result --test-result-base build/sts_ego_state_cpp --verbose --all
```

- **24 node integration cases passed**: 13 `test_scenario` rows, 3 callback-delay
  spacings, 2 publisher reliabilities, 1 configured gap, and 5 invalid gap values.
  The suite took 30.0–32.8 s across four consecutive runs; all four runs passed
  (96 of 96 cases). Each case launches a fresh installed node.
- The 32 estimator GoogleTest cases still pass unchanged.
- The package result report contains **87 records**: 10 CTest wrappers, 32
  estimator cases, 24 integration cases, and 21 lint file/check records. Zero
  errors and zero failures; four cppcheck skips (the known cppcheck 2.22.0
  tooling skip). `ament_flake8` and `ament_pep257` pass on the new Python file.
- Running the CI package selection locally (all three M1 packages plus
  `sts_ego_state_cpp`) gave M1 23 records, 1 skip (unchanged) and M2 87 records,
  4 skips. The workspace-wide aggregate also includes historical `build/m1_4`
  results and is not used as evidence.
- Temporary negative check: a scratchpad copy expected an `EgoState` for the
  duplicate-timestamp rejection. It failed after the 5 s acknowledgement timeout
  with the missing-acknowledgement assertion, the node's
  `source timestamp did not increase` warning visible in the diagnostic, and no
  node process left running. The copy was deleted; it was not added to the
  repository.
- `launch_pytest` emits the documented M1 dependency warning
  `There is no current event loop`; it is not suppressed.

This evidence uses a synthetic test-side Odometry source; replay and CARLA
sources remain Planned.

### M2.2D Ubuntu CI verification

The CI workflow now includes `sts_ego_state_cpp` in its build and test
selections. The GitHub Actions **ROS 2 foundation** workflow passed on
**Ubuntu 24.04** for commit `aeae311` ([run 41330674372](https://github.com/hariharan-c1/signals-to-semantics-ros2/actions/runs/41330674372), 2026-11-01). It built all four
packages (**4 packages finished**). The M2.2D integration suite reported
**24 passed** in 26.4 s, and the final summary was **110 tests, 0 errors,
0 failures, 5 skipped**: the same per-workspace counts as the local CI-selection
run (M1 23 records with 1 skip; M2 87 records with 4 skips). The Apple-only
library-path registration does not apply on Linux.

## M2.3 Event detector contract

**Status:** M2.3B implemented and independently reviewed. M2.3C's
[approved ROS contract](../engineering-notes/M2_3C_LESSON.md) governs local
integration. The [wire specification](../ROS_INTERFACE_SPEC.md#brakeevent-v1-approved-contract)
and [QoS policy](../QOS.md#approved-m23c-braking-endpoints) are authoritative.

The detector emits duration-qualified S0/S1A braking candidates with separate
velocity-drop evidence. Each candidate is confirmed by a later delivered source
sample, following the inclusive merge interval or a discontinuity. Actor
attribution, learned verification, calibration and M2.4 rolling history await
their respective tasks.

### Traceability to the thesis candidate detector

Source: thesis repository `hariharan-c1/Signals_to_Semantics`, commit `b97e719`,
`signals_to_semantics/detection/braking_events.py` and `configs/thresholds.yaml`.
Behavior marked "verified" was confirmed by running the thesis functions on small
test masks, not only by reading them.

| Thesis step | Thesis behavior | Causal online? | Online development treatment |
| --- | --- | --- | --- |
| Sampling | Pose resampled to a uniform 20 Hz grid (`TARGET_HZ = 20`) | n/a | Use actual source intervals |
| Smoothing | Savitzky-Golay, window 9 samples, order 2, centered | No: uses 4 future samples (0.2 s at 20 Hz) | Detector-local causal EMA |
| Derivatives | `np.gradient` central differences for a, then for j | No: each interior difference uses 1 further future sample (2 total beyond smoothing for jerk) | Backward differences of EMA |
| Flagging | sample flagged if `a <= a_min` OR `j <= j_min` | Yes, given the signals | Jerk-assisted sustained acceleration |
| Segments | run of flagged samples; the segment end index is the **first unflagged sample** after the run (verified) | Yes, known when the run breaks | Same end convention |
| Merging | next segment merged if `t[next start] - t[previous end] <= max_gap_s` | Needs `max_gap_s` of waiting | Inclusive source-time merge interval |
| Minimum duration | keep if `t[end] - t[start] >= min_dur_s` | Known at close | Same duration rule |
| Minimum speed drop | keep if `v[start] - v[end] >= min_delta_v` on the smoothed speed | Known at close | Method C evidence; retain duration-qualified candidates |

Thesis constants (`configs/thresholds.yaml`, mode OR):

| Parameter | Thesis value | Note |
| --- | --- | --- |
| `a_min` | -1.3355918960530604 m/s^2 | global 10th percentile of acceleration, stored as a fixed number |
| `j_min` | -6.227569436108014 m/s^3 | global 10th percentile of jerk, stored as a fixed number |
| `min_dur_s` | 0.25 s | |
| `max_gap_s` | 0.20 s | |
| `smooth_window`, `smooth_poly` | 9 samples, 2 | at 20 Hz |
| `min_delta_v` | 0.8 m/s | commented in the thesis as a recall-oriented value |

Parity facts verified by running the thesis functions:

1. A run of N flagged samples gives a segment from the first flagged sample to the
   first unflagged one, so its duration is N sample intervals, not N-1.
2. The merge gap is measured from the first unflagged sample of the earlier segment
   to the first flagged sample of the next.
3. At the exact nominal boundary the thesis result depends on floating-point
   rounding: with 4 unflagged samples at 20 Hz (nominal gap 0.200 s) the segments
   were **not** merged. The ROS detector compares integer nanoseconds, so its
   boundaries are exact. Parity tests must stay away from exact boundaries.
4. The thesis thresholds are fixed numbers, so no whole-log percentile (which would
   need future data) is computed at run time.

### Conditioning and thresholds

The thesis reference above documents historical behavior. M2.3A evaluated
raw backwards differences, causal EMA and a centered SG reference (six future
samples for jerk, 0.30 s at 20 Hz). ADR-010 selects detector-local EMA and
jerk-assisted acceleration onset with Method C evidence for development.
Production calibration, held-out vehicle logs and offline pose/twist parity
remain open.

**M2.3A local synthetic pilot:** Completed and reviewed.
The [evaluation protocol and measured results](../engineering-notes/M2_3A_CONDITIONING_PILOT.md)
compare the existing raw equations, time-aware velocity EMA, and delayed centered
SG using fixed thesis probes. AV2 calibration and held-out verification remain
pending. The pilot approves no production setting, schema or implementation.

The [M2.3A trigger comparison](../engineering-notes/M2_3A_TRIGGER_COMPARISON.md)
reproduced the open-run failure and compared four rules against known physical
intervals. Review the short-event speed-drop definition and assisted onset
alongside acceleration alone. Production decisions remain open.

The [M2.3A velocity-reduction experiment](../engineering-notes/M2_3A_VELOCITY_REDUCTION.md)
compared three measurements at the same closure time. The product owner
selected jerk-assisted EMA with Method C as the leading design for review
and set a 100% candidate recall goal. The [recall diagnostic](../engineering-notes/M2_3A_VELOCITY_REDUCTION.md#recall-diagnostic)
separates candidate coverage from interval recall. M2.3B retains velocity
reduction as evidence and preserves strict selection for comparison. The
original OR rule and boundary-velocity calculation remain historical alternatives. Production settings remain open.

### M2.3B proposal for the local C++ core

**Implemented, verified locally and [independently reviewed](../engineering-notes/M2_3B_LESSON.md#independent-review-protocol).** See the
[development decision](../adr/ADR-010-braking-candidates.md) and
[contract, frozen checks and results](../engineering-notes/M2_3B_BRAKING_CANDIDATES.md).
The baseline matched 67/72 existing and 109/140 fresh labels. A separate
timing experiment matched 72/72 and 133/140. Seven fresh events produced
no candidate, leaving the recall goal open.

Isolate the experiment in a
ROS-independent C++ library and tests in `sts_event_detector_cpp`. Document
the conditioning decision and test configuration before coding. Preserve
the existing ego estimator. Defer ROS messages, nodes, topics and QoS to
separate review. Use these synthetic probes only for development.

- Consume one validated, forward-driving ego observation at a time. Use
  signed longitudinal velocity in m/s in `base_link` and integer source
  nanoseconds. Ignore invalid velocity and non-increasing stamps without
  changing history. Compute derivatives locally from time-aware 150 ms
  EMA velocity using actual intervals, respecting warm-up and validity.
- Reproduce the [assisted trigger](../engineering-notes/M2_3A_TRIGGER_COMPARISON.md#rules)
  with the fixed acceleration and jerk probes. A jerk hint may move the
  start up to 100 ms earlier. Require 100 ms of sustained acceleration
  evidence for entry. Keep the 250 ms minimum duration, inclusive 200 ms
  merge and first subsequent sample strictly beyond the merge window.
  A gap over 250 ms closes pending candidates with pre-gap evidence,
  counts discarded active runs and resets all history. Never flush on
  wall time or end of input.
- Return an optional candidate with start, end, confirmation time and
  signal extrema. Keep the [Method C](../engineering-notes/M2_3A_VELOCITY_REDUCTION.md#protocol-fixed-before-execution)
  pre/post medians separate from boundary velocities. Retain the candidate
  with evidence marked at or above 0.8 m/s, below it or unavailable.
  Never invent a missing measurement. Recover the strict baseline by
  selecting only candidates meeting the threshold.
- Use bounded sample storage, snapshot pre-event evidence and count any
  capacity failures. A long run must not grow the buffer indefinitely.
  Measure per-sample processing time and peak buffered samples under
  sustained input, separately from source-time confirmation delay.

Verify exact baseline event decisions and times against the synthetic
Python reference, including the 144 existing traces. Reproduce the
[recall diagnostic](../engineering-notes/M2_3A_VELOCITY_REDUCTION.md#recall-diagnostic)
before exploring timing refinements. Test equality boundaries, invalid
inputs, gaps, resets, long streams, replay and prefix causality. Investigate
short-event timing with observations available by confirmation. Keep any
refinement separate from baseline results. Freeze fresh test cases and
scoring before evaluation. Target 100% one-to-one event recall at IoU ≥ 0.5,
report any-overlap coverage separately, and count false positives, duplicates
and timing errors. Disclose misses and retain the baseline if a refinement
fails to generalize. Real-log calibration remains a separate decision.

### M2.3C approved ROS adapter and interface

The [M2.3C lesson and contract](../engineering-notes/M2_3C_LESSON.md)
specifies the approved `BrakeEvent v1` schema, source-time semantics,
QoS, explicit development configuration, adapter behavior and local
acceptance checks. This proposal reflects the implemented M2.3B core
and records product owner approval.
The experimental timing adjustment and real-data calibration remain
separate decisions. M2.3C local implementation, verification and independent review are complete.
The [adapter verification](../engineering-notes/M2_3C_ROS_ADAPTER.md)
records 16 installed-node cases, 22 core tests, Python regression, static
analysis and the two-node smoke result.

### Detector verification matrix

The M2.3B pure core tests and Python comparison cover trigger, duration,
evidence, gaps, ordering, replay, capacity and timing. M2.3C adds installed-node
checks of message generation, exact mapping, normalized signed stamps,
rejections, no premature publication, weak/unavailable evidence, gap closure,
startup validation, read-only parameters, QoS and an Odometry-to-BrakeEvent
two-node smoke. The [approved M2.3D acceptance contract](../engineering-notes/M2_3D_LESSON.md)
specifies the extended ROS boundary matrix, delay invariance, irregular
delivery, failure recovery, load experiments and numerical local latency
targets. M2.3D local implementation, verification and independent review are complete. The
[M2.3D evidence](../engineering-notes/M2_3D_ROS_ACCEPTANCE.md) records 15
new installed-node tests, 209 aggregate test records (five known tooling
skips, zero failures or errors), all three 20 Hz reference-run gates
passed, and the 500 Hz burst delivery limitation. Pooled nine-event
closing-sample-to-consumer latency was p95/max 21.789 ms. A separate
500 Hz burst accepted 1,975/5,001 source observations and matched the pure
core on that delivered sequence.

### M2.3E approved standstill amendment

The [approved verification protocol](../engineering-notes/M2_3E_STANDSTILL_TOLERANCE.md)
and [amended ADR-010](../adr/ADR-010-braking-candidates.md) govern the signed
near-zero input range, eleventh required startup parameter and migration.
Implemented, verified and independently reviewed locally. See the
[measured stop and parked results](../engineering-notes/M2_3E_STANDSTILL_TOLERANCE.md#local-stop-and-parked-evidence).
Existing M2.3B–D evidence describes the strict development configuration.

Use the explicit, required, read-only finite double
`standstill_tolerance_mps: 0.10` in the detector's development file. Values
down to −0.10 m/s inclusive retain their signed magnitude in filter, history,
boundary and median evidence. A below-band reading increments invalid
velocity telemetry and preserves accepted history. Zero tolerance restores
the earlier velocity domain. The producer preserves signed velocity.
The adapter accepts weak and unavailable evidence under the existing
candidate rules. Persistent reverse motion outside the band may prevent
candidate confirmation. The synthetic development results support the
20 Hz demonstration and still require source-specific calibration.

### Contract acceptance

- [x] Product owner approved the candidate-detector interpretation in V3.
- [x] Product owner approves the state machine and `BrakeEvent v1` fields.
- [x] Development parameters and QoS approved; conditioning decision made from evaluation.
- [x] `ROS_INTERFACE_SPEC.md` and `QOS.md` updated to match, and the ADR for the
  conditioning decision recorded.
- [x] Rolling state and window manager contract started as a separate step (M2.4A below).

## M2.4A rolling ego history and capture

The [lesson and approved core contract](../engineering-notes/M2_4A_LESSON.md)
define the candidate-triggered history, source watermark, configurable
retention, resource limits, partial-window semantics and tests. The product
owner approved it with three amendments on 2026-12-25. The core is implemented
in `sts_window_manager_cpp` and verified on macOS and Ubuntu 24.04 CI. The
[results](../engineering-notes/M2_4A_LESSON.md#5-implementation-and-local-results)
list the evidence and limits.

## M2.4B scenario window message and node

The [approved contract](../engineering-notes/M2_4B_LESSON.md) defines `ScenarioWindow v1`, the
`finish` service, QoS and the `window_manager` node. It also lets the window manager
survive a detector restart. The product owner approved it on 2026-12-27. It is
implemented and verified on macOS and Ubuntu 24.04 CI. The [results](../engineering-notes/M2_4B_LESSON.md#10-implementation-and-local-results)
list the evidence and limits.

## M2.4C installed-chain acceptance

The product owner approved [sections 5–7](../engineering-notes/M2_4C_LESSON.md#5-what-will-be-built)
for local work. The ego and detector nodes now warn on publication sequence
jumps from one writer on Odometry and EgoState respectively. A skip in
publication order and a gap in source time are distinct observations.
The [verification record](../engineering-notes/M2_4C_ACCEPTANCE.md) includes
the installed tests, per-reader core replay, every reference attempt, forced
loss, memory snapshots, stress and reproduction commands.

### v0.2 acceptance record

The local synthetic chain converts signed ego motion to causal acceleration
and jerk, braking candidates with velocity evidence, and bounded rolling
windows with coverage flags. Seven 20 Hz graphs delivered 1,827 of 1,827
observations at every stage and 21 complete matching windows. On the
final build window p95 was 8.070 ms and maximum 12.810 ms after transmission of the decision sample.
The ten-minute graph delivered all 12,001 observations and 138 matching
windows. At 500 Hz in bursts, 3,111 observations were lost before ego and
one more before detection. One of 1,301 was lost at 100 Hz. All jumps matched the warnings. A complete window
can contain missing observations.

Evidence covers synthetic ego motion, development thresholds and local
UDPv4. Real vehicle data, production calibration, other actors, recordings,
default transport performance and real-time guarantees remain open.

- [x] Local macOS measurement gates and delivered-sequence checks.
- [x] [Independent M2.4C review](../engineering-notes/M2_4C_ACCEPTANCE.md#independent-review).
- [x] Automatic checks on Ubuntu 24.04: [run 52293169374](https://github.com/hariharan-c1/signals-to-semantics-ros2/actions/runs/52293169374) for `bac64a8`.
- [x] Product owner confirmation of v0.2 on 2026-12-28, for the scope and limits above.
  The product owner merged the pull request into `main` the same day (`416d360`).
