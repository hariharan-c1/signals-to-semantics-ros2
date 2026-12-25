# M2.3E — Standstill tolerance for braking candidates

**Status:** Implemented and verified locally after product owner approval.
Independent local review complete. Published in `fe2dff8`; [Ubuntu 24.04 CI](https://github.com/hariharan-c1/signals-to-semantics-ros2/actions/runs/51822498322)
passed on 2026-12-25 with 225 test records, zero failures and five known skips. This
contract amends [ADR-010](../adr/ADR-010-braking-candidates.md).

## Failure and approved behavior

The M2.3D detector rejected every negative velocity before advancing its
filter or closing a pending candidate. A small negative resting offset can
therefore prevent confirmation indefinitely. An eventual input gap can
also discard a still-active run. The signed EgoState producer already
preserves these measurements.

Add a mandatory finite, nonnegative, read-only double startup parameter
`standstill_tolerance_mps` with explicit development value 0.10 m/s. Use
the same validated value in the standalone configuration and the ROS node.
After the existing validity and finite checks, accept v ≥ −tolerance,
including equality. Preserve accepted signed values in the EMA, derivatives,
history, boundary observations and raw medians. A candidate may therefore
have a measured drop exceeding its initial forward velocity by a small amount.
Do not clamp. Zero tolerance restores the original domain. A reading below
the limit changes only rejection telemetry. This rule cannot distinguish
true low-speed reversing from measurement noise.

Preserve BrakeEvent v1, EgoState v1, topics, QoS, the ego-state estimator,
thresholds, duration rules and candidate retention policy. Record the approved
amendment to ADR-010, the M2.3B/C development contracts and BrakeEvent field
notes before implementation. Development YAML needs an eleventh parameter.
Document migration for existing ten-parameter files. Keep the original
results and versioned experimental conditions visible.

## Evidence

The owner's synthetic shift experiment reported 4,802/5,400 stops for
strict rejection, 5,350 with 0.05, 5,395 with 0.10, and 5,397 with
0.20 m/s tolerance. Clamping at 0.10 also yielded 5,395. A constant shift
can emulate a threshold for many inputs but changes raw measurement fields
and may affect floating-point comparisons. The revised core must be run
directly on the original signed traces.

Independent M2.3D baseline check using the built braking_probe: hold 10 m/s
through source t = 1 s, decelerate linearly over 2.5 s to the requested
resting offset and hold through 5 s at 20 Hz (101 observations). The zero
case emitted one event with start/end/confirmation 1.05/3.70/3.95 s.
For −0.000001, −0.01 and −0.10 m/s the probe emitted no event and exited
1 because it enforces full acceptance. An exploratory positive shift of
0.10 m/s emitted one event per case. This reproduces the failure and only
checks the emulation.

## Approved verification

1. Compare exact −0.10 with the next representable lower double. Verify
   history preservation on rejection, including a retry at the rejected
   stamp. Cover tolerance zero, zero velocity, unavailable and nonfinite
   inputs, signed even medians, measured boundaries, post-event evidence
   and safe arithmetic with extreme inputs. Review the existing median
   calculation's nonnegative assumption.
2. Require exactly one candidate per clean stop in the four cases above.
   Verify preservation of measured negative evidence in the core and
   installed ROS node, including a forward brake to a slightly negative rest.
3. Check startup rejection of missing, negative, nonfinite and wrong-type
   values. Verify readback and reject runtime changes. Update all configuration
   consumers, benchmark and oracle invocations.
4. Preserve strict probe failure on unexpected rejections. Provide a
   separate test mode that reports accepted, rejected and emitted counts
   while continuing through a full drive. Compare both configurations
   on all 324 existing drives with exact IDs, source timestamps, validity,
   classification and all numeric evidence within 1e-9 absolute.
5. Freeze seeds, profiles, offsets, noise distribution, matching rule
   and stopping horizon before measuring. Reuse the owner's original
   generator when available. Otherwise identify the new runs as a separate
   replication. Exercise 20/50/100 Hz, three braking strengths, three rest
   offsets and 200 repeats per cell with ±0.08 m/s noise. Pair the same
   traces at 0, 0.05, 0.10 and 0.20 m/s. Run 100 one-minute parked trials
   per rate at 20 and 100 Hz. Report matched stops, misses, extra candidates,
   parked false positives, worst cell, rejected samples, gaps and timing.
   Investigate deviations and any parked events. Score candidate coverage
   by positive overlap with the labeled episode. Report one-to-one
   IoU ≥ 0.5 separately for localization.
6. Rerun prior core, ROS and workspace regressions and frozen M2.3D
   reference-rate checks. Document the risk of reverse motion outside
   tolerance before confirmation. Keep 20 Hz as the initial synthetic
   demonstration rate. Evaluate short-event timing separately.

## Downstream implications

For M3, propose a cut-in followed by an explicit ego braking response plus
a negative control, and stream at least 3 s of steady follow-up after the
final brake. Check that the actual source stream reaches confirmation and
the requested post boundary. At M5, review an independent actor-risk trigger
for cut-ins without braking, including duplicate handling for simultaneous
triggers. These later scopes need their own contract reviews.

## Frozen independent replication protocol

The checkout contains no original owner generator. These independent trials
use the signed C++ core with each unmodified input paired across 0, .05,
.10 and .20 m/s. All other development probes are fixed. Trials use
Python random.Random with a fresh seed per drive. Stop seeds are 2300000
+ 10000 × rate index + 1000 × strength index + 200 × offset index + repeat,
with zero-based indices in the order below and repeats 0–199. Parked seeds
are 2400000 + 1000 × rate index + repeat (0–99). Every sample has independent
uniform additive noise in [−.08,.08] m/s, including cruise and rest.

- At 20, 50 and 100 Hz hold 10 m/s for one second, decelerate at 2, 4
  or 6 m/s² to zero, then hold for three more seconds through the first
  grid stamp at or beyond this horizon. Add constant offsets 0, −.01
  and −.03 m/s across each drive before noise. Label [1, 1 + 10/strength]
  seconds. Generate integer ns on the uniform grid using exact index
  multiplication. The separate clean fixtures use the 101-point profile above.
- Parked controls hold physical zero at 20 and 100 Hz from 0 through
  60 s inclusive with the same noise model and zero bias.
- Count positive-duration overlap once per drive for coverage. Match
  at most one candidate by highest IoU ≥ .5 (earliest on ties) and report
  unmatched detections separately. Count every parked emission as false.
  Report source timing relative to physical boundaries and confirmation
  relative to estimated end. Each tolerance runs one fresh core per trace
  through the entire fixed horizon, with no flush. Record accepted/rejected
  samples, gap resets, discards, and candidate count. Report worst cells
  and inspect misses or parked events. Compare all 324 existing drives
  using strict replay and absolute tolerance 1e-9 for continuous fields.
  The controls and positive labels are synthetic. No parameter tuning.

## Configuration and signed evidence

The installed [development YAML](../../sts_ws/src/sts_event_detector_cpp/config/development.yaml)
now specifies eleven probes. Existing ten-parameter overlays need one
additional double under `event_detector.ros__parameters`. Use
`standstill_tolerance_mps: 0.10` for current development or
`standstill_tolerance_mps: 0.0` for the published M2.3D velocity domain.
Supply the new parameter to the standalone DetectorConfig too. Omission,
wrong type, negative values, NaN and either infinity fail startup. All
eleven parameter reads and read-only protections are checked over DDS.

A signed even median uses half the sum when the two middle readings have
opposite signs and the lower reading plus half the difference otherwise.
This avoids overflow of a same-sign sum or a mixed-sign difference.
Independent review exposed a further issue at extreme tolerances. Two
representable medians can have an unrepresentable signed difference.
The regression uses pre/post +1e308/−1e308 m/s, one-second samples and
a test-only tolerance of 1e308 m/s. The final core keeps both valid medians,
emits ID 1 with unavailable evidence and counts one arithmetic anomaly.
All nine samples including closure advance history and the next valid update
continues from that sample. The installed node warns about unavailable drop
and transports the 0.0 placeholder with DROP_UNAVAILABLE. A failure during
derivative conditioning instead rejects the input and preserves history.

## Local stop and parked evidence

The [replication tool](../../tools/m2_3e_standstill.py) executes the compiled
C++ core directly. Its separate `--trial-tolerance` probe mode reports drive
ID, accepted, domain-rejected, emitted, gaps, discarded runs and too-short
counts on stderr and keeps the original event record on stdout. Ordinary
and explicitly configured oracle modes require full acceptance. Trial
accounting also fails on unexpected ordering or arithmetic rejection.
The strict default probe returned 1 for the adjacent double below −0.10
and 2 for a malformed velocity token.

Each clean profile yielded one candidate at 0.10 m/s from 101 accepted
samples. Zero tolerance emitted one for exact zero. In each negative
case it accepted 70, rejected 31 and emitted zero before the input ended.
Each installed two-node path preserved the original signed velocities,
with 404 observations and four candidates across the four cases. All
four candidates used start/end/confirmation times of 1.05/3.70/3.95 s
relative to drive start. The raw end and post median were the specified
rest, including −0.10 m/s, and measured drops were 10, 10.000001,
10.01 and 10.10 m/s. The EMA boundary at −0.10 rest was still positive
(approximately 0.03459 m/s), as expected for decaying filter history.

The two configurations agreed across the 324 original drives and all
239 candidates including IDs, all three stamps, availability, classification
and all emitted continuous measurements to absolute 1e-9. M2.3B's
Python comparison and 802 causal prefixes were also rerun. The earlier
short-event timing issue and seven missed noisy short events persist.

### Paired synthetic stops

Each row replays 5,400 stops (2,165,400 observations) across all 27
cells. Coverage is positive overlap. IoU localization uses the independent
one-to-one criterion above. The observed counts were equal on these
long stops. Each covered drive had exactly one emission. Every miss
corresponded in aggregate to one discarded active run. There were zero
extra or unmatched detections and zero duration failures at each setting.

| Tolerance (m/s) | Coverage | IoU ≥ .5 | Misses | Accepted | Rejected | Gaps | Active discards |
| ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 0 | 5049 | 5049 | 351 | 1625140 | 540260 | 3228 | 351 |
| .05 | 5377 | 5377 | 23 | 1915380 | 250020 | 174 | 23 |
| .10 | 5400 | 5400 | 0 | 2146189 | 19211 | 0 | 0 |
| .20 | 5400 | 5400 | 0 | 2165400 | 0 | 0 | 0 |

| Tolerance (m/s) | 20 Hz / 1800 | 50 Hz / 1800 | 100 Hz / 1800 | Worst of 27 cells |
| ---: | ---: | ---: | ---: | --- |
| 0 | 1474 | 1777 | 1798 | 118/200 at 20 Hz, 6 m/s², −.03 bias |
| .05 | 1777 | 1800 | 1800 | 190/200 in the same cell |
| .10 | 1800 | 1800 | 1800 | All cells 200/200 |
| .20 | 1800 | 1800 | 1800 | All cells 200/200 |

The −.03 m/s bias plus bounded noise reaches −.11 m/s, placing some
rest samples below the approved domain. At .10 the 19,211 rejections
were spread across the three rates (2,273 / 5,678 / 11,260). Enough
observations arrived before the 250 ms continuity limit to confirm all
episodes in this draw. In the strict worst cell 8,522 observations were
rejected and 526 resets occurred, with 82 active discards. Shorter sample
intervals give more opportunities to obtain a valid observation before
the gap threshold. This explains the rate sensitivity and the recovery
from small signed offsets.

This replication differs from the owner's reported counts by +247, +27,
+5 and +3 matched stops in tolerance order. The independent seeds, profiles,
offsets, horizon, coverage rule and direct signed arithmetic can all affect
counts. Without the original generator, attributing the differences to any
one cause would require more evidence. Every input was reused unshifted
across all four settings. Both .10 and .20 covered every cell. The approval
fixes .10 for development, pending real measurement studies.

### Source timing

Timing for the highest-overlap match, in milliseconds (minimum / median /
maximum). Onset and end use signed estimate minus physical time. Confirmation
uses confirmed minus estimated end.

| Tolerance (m/s) | Onset error | End error | Confirmation delay |
| ---: | --- | --- | --- |
| 0 | −60 / 50 / 500 | 20 / 200 / 500 | 210 / 240 / 1150 |
| .05 | −60 / 50 / 500 | 20 / 200 / 483.33 | 210 / 220 / 500 |
| .10 | −60 / 50 / 500 | 20 / 200 / 333.33 | 210 / 220 / 350 |
| .20 | −60 / 50 / 500 | 20 / 200 / 333.33 | 210 / 220 / 250 |

### One-minute parked controls

Each row represents 100 paired 60 s controls per rate. There were zero
candidate emissions in all 800 evaluations, including the 200 with
approved tolerance. Active discards and duration-qualified false alarms
were zero. Unbiased noise is bounded to ±0.08 m/s here.

| Tolerance (m/s) | 20 Hz accepted / rejected / gaps | 100 Hz accepted / rejected / gaps |
| ---: | --- | --- |
| 0 | 60407 / 59693 / 1801 | 300074 / 300026 / 0 |
| .05 | 97709 / 22391 / 27 | 487751 / 112349 / 0 |
| .10 | 120100 / 0 / 0 | 600100 / 0 / 0 |
| .20 | 120100 / 0 / 0 | 600100 / 0 / 0 |

A vehicle moving slowly backwards inside the band can look like a noisy
standstill. Persistent motion below −0.10 m/s before confirmation can
still starve the core or trigger an active discard on the next accepted
source gap. An open run has no timeout flush. Treat the signed readings
as evidence and retain input validity and source timestamps in subsequent
analysis. Keep the 20 Hz demonstration and the separate short-braking
research question. These synthetic stops do not validate field recall.


## Diagnosis and separate short-event timing

For seed 2302401 at 20 Hz, 6 m/s² and −.03 bias, strict rejection
accepted 68 of 115 samples, with a gap between 2.70 and 3.20 s.
At .05 the first gap instead reached 3.15 s. Both runs discarded the
active candidate. At .10 and .20 the stop was covered. A repeat of the
200 paired drives in this worst cell associated each of the 82 strict
and ten .05 misses with a discarded active run. None of the matched
drives in this cell had such a discard. Accepted samples control continuity,
so a future source stamp can reveal a reset after intervening rejections.

For the 44 frozen M2.3B drives tagged `short`, both zero and .10 emitted
42 overlapping candidates. Signed onset errors were 0 / 70 / 160 ms
(minimum / median / maximum), end errors 90 / 132.5 / 202 ms and
confirmation delays after estimated end 232 / 250 / 268 ms. The two
short drives with interrupted entry still emitted no candidate. On the
broader labeled sets, retained localization was 67/72 and 109/140 with
25 and 38 unmatched detections. Earlier short-event numbers and the
separate experimental shift are preserved in the
[M2.3B engineering note](M2_3B_BRAKING_CANDIDATES.md#local-results).
Keep the signed development boundaries available for later evaluation.

## Installed ROS, regression and frozen delivery checks

The Release build completed for all five packages with locked Pixi on
macOS arm64. The final installed detector suite has 115 colcon records,
zero failures, errors or skips. This includes 28 GoogleTests, 26 ROS
adapter cases, 15 acceptance cases, the Python/C++ comparison, lints and
CTest wrappers. The 26 include a ten-parameter migration failure, signed
limit retries, zero rollback, the four two-node stops, finite validation,
read-only probes and extreme signed evidence. The two-node regression
verified each delivered Odometry, corresponding EgoState and all candidate
fields. One earlier revision failed C++ formatting checks due to a long
condition line. Splitting the condition resolved both diagnostics.

The earlier four packages reported 5, 12, 6 and 87 test records for
interfaces, contract publisher, contract subscriber and ego respectively.
Five-package total 225 records, zero errors/failures and five historical
cppcheck skips. The first run forced slow cppcheck for the entire workspace
and exposed the existing ego GoogleTest macro parse failure at line 49.
The earlier four were rerun under their established tooling policy.
A separate GoogleTest-aware cppcheck scan parsed all earlier C++ files
and reported five existing possible uninitialized aggregate-member warnings
in the estimator header. The expanded detector scan passed all six C++
files. The earlier consumer event-loop warning and macOS incremental
install-name/signature diagnostics were present. The benchmark accepted
one million observations, emitted 500 candidates and reached 100 buffered
observations with zero capacity losses, averaging 87.22 ns/update in one
Release run on this host. Timing is descriptive.

The [frozen M2.3D measurement](M2_3D_ROS_ACCEPTANCE.md) passed all three
20 Hz gates. Each run delivered 201/201 in order to the EgoState monitor
and detector, with 3/3 exact core candidates. The nine measured wall
latencies from final source send to consumer callback were 5.375, 12.919,
9.719 / 15.020, 12.905, 10.276 / 16.563, 12.297, 28.960 ms. Median
12.905 ms, nearest-rank p95 and max 28.960 ms, within 100/250 ms.
Source-time delays after estimated end remained 250 ms apiece. No resets,
rejections or capacity losses occurred at reference rate.

| Descriptive case | Sent / ego monitor / detector accepted | Candidates | Longest observed closing latency (ms) |
| --- | --- | --- | ---: |
| 50 Hz | 501 / 501 / 501 | 3/3 | 13.220 |
| 100 Hz | 1001 / 1000 / 1000 | 3/3 | 29.058 |
| 500 Hz bursts | 5001 / 1818 / 2028 | 3/3 | 106.251 |
| 20 Hz debug off | 201 / 201 / unobserved | 3/3 full reference | 17.530 |

All debug runs matched the oracle on ordered accepted measurements. The
burst differed from the complete source oracle. Both 100 Hz and burst
observations show the delivery limitation. The independent graph monitor
and detector have separate subscriptions. Debug-off acceptance is inferred
only through intermediate observations and complete event agreement.

## Reproduction

From the repository root, build from `sts_ws/` using the first command in
the [M2.3D protocol](M2_3D_ROS_ACCEPTANCE.md#commands). The direct paired
replication runs from the repository root. Every row and all seeds are
regenerated locally. Two protocol runs, including the final binary after
the arithmetic correction, yielded byte-identical reports.

```sh
pixi run --locked python -B tools/m2_3e_standstill.py > /private/tmp/sts-m23e-final.txt
sts_ws/build/sts_event_detector_cpp/braking_probe --benchmark
.pixi/envs/default/bin/cppcheck --std=c++17 --language=c++ --library=googletest \
  --enable=warning,performance,portability --error-exitcode=1 \
  -Ists_ws/src/sts_event_detector_cpp/include -Ists_ws/src/sts_event_detector_cpp/test \
  sts_ws/src/sts_event_detector_cpp/include/sts_event_detector_cpp/*.hpp \
  sts_ws/src/sts_event_detector_cpp/src/*.cpp sts_ws/src/sts_event_detector_cpp/test/*.cpp \
  sts_ws/src/sts_event_detector_cpp/test/*.hpp
```

From `sts_ws/` with writable local logs and separate test domains over DDS:

```sh
pixi run --locked bash -c 'source install/setup.bash
export ROS_LOG_DIR=/private/tmp/sts-m23e-ros-logs
export AMENT_CPPCHECK_ALLOW_SLOW_VERSIONS=1
colcon test --packages-select sts_event_detector_cpp --return-code-on-test-failure --pytest-args -v'
pixi run --locked bash -c 'source install/setup.bash
export ROS_LOG_DIR=/private/tmp/sts-m23e-ros-logs
colcon test --packages-select sts_interfaces sts_contract_publisher_cpp sts_contract_subscriber_py sts_ego_state_cpp --executor sequential --return-code-on-test-failure --pytest-args -v'
pixi run --locked bash -c 'source install/setup.bash
export ROS_LOG_DIR=/private/tmp/sts-m23e-ros-logs
export BRAKING_PROBE="$PWD/build/sts_event_detector_cpp/braking_probe"
python -B src/sts_event_detector_cpp/test/measure_braking_pipeline.py > /private/tmp/sts-m23e-measurements.jsonl'
pixi run --locked colcon test-result --test-result-base build/sts_event_detector_cpp --verbose --all
```

For the reviewer's extreme-value check, pass the nine samples at t=0…8 s
(1 s intervals, velocities 1e308, 1e308, 5e307, 0, −5e307, −1e308,
−1e308, −1e308, −1e308) to `braking_probe --oracle-config 1e-12 -1.3
-6.2 0.8 100000000 100000000 250000000 1000000000 1500000000 1000000000
1e308`. The output ends in `1e+308 -1e+308 NA unavailable`.

## Independent review

The lessons chat compared all 324 drives against the pre-change probe.
At both 0 and 0.10 m/s the 239 candidate lines were byte-identical to the
baseline (SHA-256 `928b5cd3a49192066306c20452a8e952c233ec7ebc03dd160db30eec919eecb3`).
The reviewer also recomputed the paired stop and parked totals and checked
the five package test summaries.

On 270 additional signed streams (92,970 observations), the C++ output
matched the causal Python reference in time and evidence category, with
numeric agreement within 1e-9. These included 170 negative post medians.
Use 20, 50 and 100 Hz, decelerations 2, 4 and 6 m/s², offsets −0.02,
−0.01 and 0 m/s and trials 0 through 9. Seed Python Random with
`62000 + hz*1000 + int(rate)*100 + int(-offset*1000)*10 + trial`.
Sample from one second before braking through two seconds after stopping
(round the final index up). With t relative to onset, use
`max(0, 10-rate*max(0,t)) + offset + rng.uniform(-0.08,0.08)`.

Four clean 20 Hz stops each yielded one event. Rejecting the representable
value immediately below −0.10 and retrying a valid value at the same stamp
preserved the output and counted one rejection. An independent installed
two-node run with 91 samples produced one event with end velocity −0.04 m/s,
post median −0.065 m/s and drop 9.065 m/s. Extreme finite medians whose
difference overflowed produced unavailable drop evidence after correction.
