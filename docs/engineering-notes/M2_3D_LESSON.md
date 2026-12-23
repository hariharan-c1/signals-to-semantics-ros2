# M2.3D — Verify and characterize the connected ROS 2 pipeline

**Status:** Approved by the product owner, implemented and verified locally,
with [independent review](M2_3D_ROS_ACCEPTANCE.md#independent-review) complete.

The [M2.3C report](M2_3C_ROS_ADAPTER.md) establishes the installed detector,
its BrakeEvent message mapping and the two-node smoke test. M2.3D expands
verification from individual delivered observations to complete streams,
delivery timing and failure recovery. The [approved M2.3C contract](M2_3C_LESSON.md)
and [ADR-010](../adr/ADR-010-braking-candidates.md) govern behavior.

## 1. Three time domains and what to measure

For a clean short brake, source onset is 2.05 s, source end is 2.40 s
and source confirmation is 2.65 s. The 250 ms confirmation delay follows
the state machine and arrival of the next eligible source sample.

Record a monotonic wall-clock time immediately before publishing each
source observation in the test harness. Record another monotonic time
when the Python consumer receives a BrakeEvent. Match the event's
confirmation stamp to the corresponding observation's recorded send time.
The difference estimates closing-observation-to-consumer latency in the
local DDS graph, including observation transport, node scheduling, work
and event transport, plus the test receiver's scheduling. In the two-node
test it includes the ego estimator as well. Use the same host monotonic
clock for both measurements. Report source confirmation delay separately.

Wall-clock latency is measured end to end by this harness. It is not a
direct measurement of DDS transport alone, individual callback CPU time,
or physical onset-to-publication delay.

## 2. Deterministic replay and delivered observations

The detector uses source stamps, so changing arrival spacing must preserve
the result for an equivalent delivered stream. Reuse the compiled C++
probe and the [installed ROS fixture](../../sts_ws/src/sts_event_detector_cpp/test/test_event_detector_node_integration.py).
Record acknowledged accepted source timestamps when checking correctness.
Compare record counts, IDs, canonical stamps, evidence and all validity
and gap fields exactly. Compare finite numeric fields within 1e-9 absolute
tolerance. Missing values use the contracted placeholders.

Run the same irregular, multi-event stream at fast lockstep, paced arrival
and deliberately uneven arrival spacing with pauses longer than the 250 ms
source-gap threshold. Start a new node for each run. Include multiple
events, a weak candidate, a negative control and a pending interval
closed on a source gap. Require identical events and accepted sample order
for equivalent deliveries, including no extra or premature events.
This models replay timing differences using a deterministic publisher.
Actual rosbag2 recording and replay remain part of M4.

## 3. Failure and boundary matrix

Build on M2.3C cases and M2.3B's pure unit coverage. New installed-node
checks cover these cases. Use acknowledged delivery or explicit matching
before asserting results, with bounded deadlines and test-only ROS domains.

| Case | Expected contract behavior |
| --- | --- |
| Irregular source intervals at normal operating rates | Same events as the pure core fed those observations |
| Valid next sample after exactly 250 ms and after 250 ms + 1 ns | Continuous history at equality, reset strictly beyond it |
| Source gap during Hint, Tentative or Running | Clear incomplete state, with running discard observable, and restart conditioning |
| Source gap during Pending | Emit an eligible pending candidate with gap flag and only available pre-gap evidence |
| Two qualified runs separated by merge gap exactly or one ns greater | Merge at equality, separate after; compare to the pure core |
| Duplicate, decreasing and malformed inputs at different states | Rejection observable and accepted history unchanged |
| Source stream pauses during Running or Pending | No output solely because wall time advances; correct continuation when observations resume |
| Restart or rewind | Fresh process accepts a new stream and starts IDs at one; backward stamps in a live process are rejected |
| Explicit non-default development configuration | Read back all active values and apply selected parameters consistently; invalid or dynamic changes rejected per M2.3C |
| High-density source-time observations | Check bounded 256-observation history and explicit missing evidence if the capacity limit is exceeded, using controlled input and known core expectations |
| Late-joining BrakeEvent subscriber | With Volatile durability, no replay of already-published candidate; subsequent candidates received after matching |

Use the approved development values by default. When an exact boundary
fixture needs a different valid startup configuration to isolate a rule,
declare that configuration, compare it against the same pure algorithm
and keep results distinct from the default-development measurements.
Do not introduce a new production behavior for a test.

## 4. Proposed load and latency protocol

Define a synthetic 10 s drive at 20 Hz containing repeated braking,
recovery and cruise segments, with known oracle events. Include enough
steady tail to close the final expected candidate in source time. Freeze
the fixture, expected core decisions and metric definitions before running.
Run three repetitions through the installed Odometry-to-EgoState-to-BrakeEvent
pipeline, starting a fresh node pair, matching consumers before publishing.
Use paced sends scheduled by a monotonic clock and continuously spin the
observer. For this reference-rate acceptance, acknowledge detector acceptance
using existing debug logs as instrumentation, and observe intermediate
EgoState messages. Quantify any scheduling slips. Keep send timing independent
of per-sample acknowledgement so overload cannot be hidden by lockstep.

| Metric | Proposed development acceptance |
| --- | --- |
| Source observations | All sent samples observed at ego and acknowledged by detector at 20 Hz on these runs |
| Events | Every core-oracle event emitted exactly once with the approved mapping |
| Timing | Source stamp, ordering and confirmation as predicted by the oracle |
| Closing-sample latency | At 20 Hz, empirical p95 at most 100 ms and maximum at most 250 ms across the reference repeats |
| Diagnostics | Zero unexpected rejections/resets in ordinary continuous streams |

The timing bounds are proposed local engineering budgets for the existing
development laptop and synthetic workload. They are not certified worst-case
or production real-time requirements. Report each measurement, sample count
and percentile convention. If a target is missed, diagnose the cause and
document it; do not silently change a gate after observing results.

Characterize 50 Hz and 100 Hz with the same motion and at least one run per
rate, and perform a denser burst experiment (for example 500 Hz source
stamps sent in bounded wall-time bursts). These are descriptive stress tests.
Report intended and achieved send rate, intermediate observed and detector
accepted count, losses at each observable boundary, actual callback/event
latency where matchable, gaps, capacity warnings, and observed resource
behavior. Compare to the core on actual acknowledged ordered input if
delivery differs, with source loss explicitly visible. If instrumentation
cannot establish exact delivery order, say which claims remain unverified.
Run a repeat with debug logging disabled for a representative normal-rate
latency comparison, using monitored intermediate observations and event
outputs; distinguish that run's weaker input visibility.

Use a controlled subscriber pause or delayed receiver to characterize
bounded queues and volatile delivery without interfering with other ROS
processes. QoS depth ten is also verified in source, since macOS discovery
can report unknown depth. No guaranteed loss-free operation is inferred
from Reliable QoS during overload.

## 5. Acceptance and next step

- Implement reproducible test fixtures and a local benchmark/measurement
  harness within the existing package and test/tool structure. Fix any
  adapter defects within the approved contract and regression-test changes.
- Rebuild the five packages and rerun prior pure, integrated and static
  checks. Report exact records, failures and documented tooling skips.
- Verify the approved development reference-rate and deterministic checks
  above; document stress-test outcomes, recovery, timing and limitations
  with exact commands and fixture inputs. Independent review precedes closure.
- Prioritize securing as many plausible braking episodes as possible for
  downstream scrutiny, as clarified by the product owner. Report candidate
  coverage, localization and false positives. Keep the seven synthetic
  misses tracked separately.
  M2.3D verifies ROS behavior against the approved causal algorithm.
  Qualification-rule changes and calibration require separate review.
- M2.4 uses the verified BrakeEvent source interval and confirmation time
  to capture surrounding history. A delayed or lost event affects context
  capture, so the results inform future history retention requirements.

## Self-check

1. If messages stamped 50 ms apart arrive one second apart, which time
   difference should determine filter behavior?
2. If the detector's standalone oracle produces three events but the ROS
   run receives only part of the source stream, how should agreement be scored?
3. Why measure confirmation delay and closing-sample-to-consumer latency
   separately?

**Answers.** Use the 50 ms source interval. Compare algorithm behavior to
the actual delivered ordered inputs and separately report any delivery losses
and changes in expected scenario coverage. Source confirmation describes the
information needed to recognize the event, while the wall-clock measurement
captures execution and delivery delay after the closing observation is sent.
