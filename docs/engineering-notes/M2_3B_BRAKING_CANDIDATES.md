# M2.3B local braking candidate core

**Versioned input contract.** The experiments below used strict zero tolerance.
[M2.3E](M2_3E_STANDSTILL_TOLERANCE.md) amends the input domain and startup
configuration. Add `standstill_tolerance_mps: 0.10` to ros__parameters for
signed standstill measurements down to −0.10 m/s inclusive. Use `0.0`
for the historical domain. Both settings require an explicit read-only
double. Values below the limit leave accepted history intact. Preserve
signed velocities in conditioning, boundaries and raw medians.

The [companion lesson](M2_3B_LESSON.md) walks through a short brake and
includes the [independent review](M2_3B_LESSON.md#independent-review-protocol)
with additional stream, sampling-rate and sanitizer checks.

## Contract and development probes fixed before coding

[ADR-010](../adr/ADR-010-braking-candidates.md) governs this ROS-independent
C++17 library in `sts_event_detector_cpp`. One instance owns one sequential
stream. The caller supplies forward-driving, signed longitudinal velocity
in m/s along `base_link` X and an int64 source timestamp in ns. Zero velocity
and zero time are valid. Missing, nonfinite or negative (outside this forward
domain) velocity and non-increasing time increment rejection telemetry only.
Use ordered unsigned differences across the full signed timestamp range.
Reject nonfinite arithmetic before mutating history.

The constructor requires explicit probes. The test configuration uses the
[assisted rule](M2_3A_TRIGGER_COMPARISON.md#rules). Initialize EMA to observed
velocity. Compute `alpha = -expm1(-dt / 0.15)` for actual elapsed seconds and
update by `alpha * (observed - previous EMA)`. Backward differences of EMA
velocity and then acceleration become available at samples two and three.
Use valid acceleration ≤ −1.3355918960530604 m/s² and jerk ≤ −6.227569436108014
m/s³. A new acceleration run must span ≥100 ms continuously. Its onset may
use the latest preceding jerk hint within 100 ms of the first qualifying
acceleration. A failed tentative run consumes the hint. Only acceleration
sustains a run or resumes it within 200 ms of its first unflagged sample.

Confirm on the first sample strictly more than 200 ms past that end, then
process the sample for a new onset. A gap >250 ms closes a pending run
using pre-gap observations, counts and discards an active run, and clears
all signal and evidence history. The arriving sample starts fresh. No timer
or EOF flush. Return at most one candidate per update, when end minus start
is ≥250 ms. IDs start at 1 per detector and advance only on emission, across
gaps. A fresh instance starts a new replay. Report rejections, gaps, discarded
active runs, short runs, emissions, capacity losses and peak buffered samples.

Preserve start/end raw and EMA velocities, source times, confirmation time,
and minimum valid conditioned acceleration and jerk over the inclusive
interval, including any merged pause. Keep unavailable quantities optional.
Snapshot raw median in [start − 200 ms, start) at prospective onset. Use
(end, end + 200 ms] for the post median at closure. Average the middle pair
for even counts. One delivered sample per side suffices. Exclude gap-crossing
data. Retain up to 256 rolling observations and a fixed median workspace.
Count each capacity eviction of still-needed history, mark affected windows
unavailable and recover as the missing timestamps age out. A missing median
makes the drop unavailable. Otherwise record pre minus post and classify at
or above 0.8 m/s versus below. Strict selection uses the former only.

## Frozen verification and fresh cases

- Require exact decisions, IDs, evidence categories, timestamps and validity.
  Compare finite SI values with absolute tolerance 1e-9. Check warm-up, ignored
  samples, exact timing boundaries, hint consumption, merging, gap recovery,
  extrema, evidence, telemetry, independent replay, prefixes and sustained runs.
- First reproduce all 144 [M2.3A drives and the recall diagnostic](M2_3A_VELOCITY_REDUCTION.md#recall-diagnostic)
  against the existing Python implementation. Require 65 strict and 67 retained
  IoU matches, 70 and 72 covered labels, zero cruise/mild detections and 2
  and 20 supplemental detections respectively. Verify all closed candidates.
- After parity, test a timing hypothesis outside the library. Estimate both
  boundaries 100 ms earlier (the sustained-entry interval), limited by segment
  start. Keep the decision time, identity, evidence and selection fixed. This
  preserves duration away from startup and uses only information available
  at confirmation. Retain the C++ baseline for independent review.
- Freeze 180 fresh 8 s drives from 18 m/s. Cross the nine rows below with
  40 ms and repeating 32/58/42/68 ms intervals. For each grid and row run
  one clean and nine independent uniform velocity noise sequences ±0.08 m/s
  using Python Random seeds `23000 + 100*row + 10*grid + replicate` with
  zero-based row/grid and replicates 1–9. Integrate the piecewise accelerations
  exactly, zero elsewhere. Include 0 and 8 s. Keep noise through the end.
  Use the same frozen settings for every run. Report all misses without tuning.

| Profile | Intervals in seconds and acceleration in m/s² | Physical labels |
| --- | --- | --- |
| Cruise | None | None |
| Mild | 1.73–3.91 at −0.70 | None |
| Near negative | 2.13–2.43 at −2.6 | None (0.78 m/s) |
| Short | 1.73–2.03 at −2.9 | 1.73–2.03 |
| Near positive | 2.17–2.53 at −2.3 | 2.17–2.53 |
| Sustained | 1.37–2.62 at −2.4 | 1.37–2.62 |
| Interrupted | 2.11–2.58 and 2.70–3.23 at −3.2 | 2.11–3.23 |
| Pair | 1.23–1.80 at −3.4 and 3.17–3.88 at −2.6 | Both separately |
| Sharp | 3.09–3.35 at −4.0 | 3.09–3.35 |

Use M2.3A greedy one-to-one highest IoU ≥0.5, chronological ties, targeting
100% event recall. Separately count labels with any positive overlap,
unmatched detections (FP), unmatched labels, duplicate detections (unmatched
detections also meeting IoU for an already matched label), and control FP.
Report matched mean absolute start/end error, confirmation delay from detected
and physical end, strict and retained results, and correction effects. Measure
release-build steady-clock time per update and peak rolling sample count over
at least one million updates. Performance is descriptive.

## Local results

The [C++ library](../../sts_ws/src/sts_event_detector_cpp/) reproduced all
92 reference candidates on 144 existing drives and 147 on 180 fresh drives
under the tolerances above. Replay was exact, including 328 and 474 prefix
checks respectively. Two standalone [verification](../../tools/m2_3b_verify.py)
runs produced identical output. The **100% recall goal remains unmet**.

Strict selects only passing drop evidence. Retained includes every emitted
candidate. The shift is a separate scoring experiment. The C++ output keeps
the original boundaries. Coverage counts labels with any overlap. FP includes
unmatched intervals on positive drives as well as control detections.

| Drives | Selection | Shift earlier | Covered | IoU matches | FP | Misses | Near-negative FP |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Existing | Strict | 0 ms | 70 | 65/72 | 7 | 7 | 2/24 |
| Existing | Retained | 0 ms | 72 | 67/72 | 25 | 5 | 20/24 |
| Existing | Strict | 100 ms | 70 | 70/72 | 2 | 2 | 2/24 |
| Existing | Retained | 100 ms | 72 | 72/72 | 20 | 0 | 20/24 |
| Fresh | Strict | 0 ms | 119 | 103/140 | 19 | 37 | 3/20 |
| Fresh | Retained | 0 ms | 133 | 109/140 | 38 | 31 | 14/20 |
| Fresh | Strict | 100 ms | 119 | 119/140 | 3 | 21 | 3/20 |
| Fresh | Retained | 100 ms | 133 | 133/140 | 14 | 7 | 14/20 |

Every row had zero duplicates and zero cruise or mild detections. Controls
near the cutoff lost 0.75 m/s on existing drives and 0.78 m/s on fresh drives.
After the shift, retaining weak evidence recovered 14 fresh labels at the cost
of 11 more control detections. Later verification must handle this extra load.

Mean timing in ms over one-to-one matches follows. Confirmation stays at the
same source sample. The matched population changes between rows, so mean
delay from physical end can change too.

| Drives | Selection | Shift earlier | Absolute onset error | Absolute end error | Confirmation from estimated end | Confirmation from physical end |
| --- | --- | ---: | ---: | ---: | ---: | ---: |
| Existing | Strict | 0 | 56.9 | 140.2 | 248.9 | 389.2 |
| Existing | Retained | 0 | 56.5 | 139.0 | 248.7 | 387.8 |
| Existing | Strict | 100 | 43.6 | 41.5 | 349.4 | 390.6 |
| Existing | Retained | 100 | 44.0 | 40.3 | 349.2 | 389.2 |
| Fresh | Strict | 0 | 78.4 | 138.8 | 244.5 | 383.3 |
| Fresh | Retained | 0 | 79.6 | 136.2 | 244.8 | 381.0 |
| Fresh | Strict | 100 | 49.0 | 47.2 | 344.6 | 388.2 |
| Fresh | Retained | 100 | 48.0 | 45.1 | 344.6 | 384.1 |

### Why events were missed

- **Late intervals.** Five existing short events and 24 fresh events (eight
  short, five near positive and eleven sharp) overlapped a retained candidate
  below IoU 0.5. Fresh starts were 30–190 ms late and ends 70–250 ms late.
  The shift recovered all 29. It neither creates candidates nor accelerates
  confirmation. Preserve measured samples and evidence if a later interface
  exposes separate timing estimates.
- **No candidate.** On seven noisy fresh drives the first acceleration streak
  broke before 100 ms, consuming the onset hint. The retry sustained entry
  but failed the 250 ms duration check. The verifier reconstructs each streak
  from conditioned observations. Short grid/replicate 0/1 and 1/6 lasted
  240 and 242 ms. Near positive 0/3, 0/4, 0/5, 0/9 and 1/8 lasted 200, 240,
  160, 200 and 232 ms. Changing evidence selection cannot recover them.
- **Strict selection.** The drop check additionally excluded two existing
  short events and 14 fresh events (three short, eleven near positive).

Keep the baseline. The shift improved both synthetic sets but remains
experimental. Review interrupted entry and the near-negative cost together
before deciding whether to test another rule. These profiles cover limited
noise, sampling and motion. No thresholds were refitted and no held-out
vehicle logs, ROS transport or production settings were evaluated.

### Verification and cost

From `sts_ws/` with the locked Pixi environment on macOS arm64, Apple M1 Pro,
Clang 21.1.8, Release `-O3 -DNDEBUG`:

```sh
pixi run --locked colcon build --packages-select sts_event_detector_cpp --cmake-args -DCMAKE_BUILD_TYPE=Release
env AMENT_CPPCHECK_ALLOW_SLOW_VERSIONS=1 pixi run --locked colcon test --packages-select sts_event_detector_cpp --return-code-on-test-failure
pixi run --locked colcon test-result --test-result-base build/sts_event_detector_cpp --verbose --all
```

One package built. Colcon reported 53 records, zero failures, errors or
skips, including 22 [GoogleTests](../../sts_ws/src/sts_event_detector_cpp/test/test_braking_detector.cpp),
one Python regression, lint and CTest wrappers. The installed cppcheck
version normally skips analysis. Enabling it exposed a GoogleTest macro
parse error. Registering its GoogleTest model allowed checking all five
C++ files. The first long-run test assumed an earlier hint and end. The
Python reference confirmed the latest hint at 88 ms, end at 100.3 s and
confirmation at 100.55 s. The test expectation was corrected.

The additional cppcheck pass found uninitialized aggregate members and a
configuration copy. Empty candidates now start with unavailable evidence,
omitted probes fail validation and the constructor takes a const reference
while retaining its own copy. A new GoogleTest covers empty aggregates.
The expanded scan passed on all five files alongside the ament checks.

From the repository root, repeat the verifier twice and the benchmark five
times. The final command uses the existing local M2.2 estimator build.

```sh
.pixi/envs/default/bin/cppcheck --std=c++17 --language=c++ --library=googletest \
  --enable=warning,performance,portability --error-exitcode=1 \
  -Ists_ws/src/sts_event_detector_cpp/include -Ists_ws/src/sts_event_detector_cpp/test \
  sts_ws/src/sts_event_detector_cpp/include/sts_event_detector_cpp/*.hpp \
  sts_ws/src/sts_event_detector_cpp/src/*.cpp sts_ws/src/sts_event_detector_cpp/test/*.cpp \
  sts_ws/src/sts_event_detector_cpp/test/*.hpp
python3 -B tools/m2_3b_verify.py
sts_ws/build/sts_event_detector_cpp/braking_probe --benchmark
python3 -B tools/m2_3a_conditioning_pilot.py
python3 -B tools/m2_3a_trigger_comparison.py
python3 -B tools/m2_3a_velocity_reduction.py
sts_ws/build/sts_ego_state_cpp/test_ego_kinematics_estimator --gtest_brief=1
```

All three earlier experiments and 32 estimator tests passed. Each benchmark
processed one million updates at simulated 500 Hz with a repeating four-second
profile. Each emitted 500 candidates, peaked at 100 buffered observations and
lost none to capacity. Median of the five run averages after review was
**87.3 ns/update** (86.7–142.9), compared with 86.6 (85.7–87.7) initially.
The steady clock measures the loop including sample generation.
This excludes ROS and gives no worst-case scheduling guarantee. Separate
overflow tests reached the 256-sample limit and verified unavailable evidence
and recovery.
