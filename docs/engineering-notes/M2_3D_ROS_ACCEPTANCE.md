# M2.3D local ROS acceptance and measurement

## Frozen protocol before execution

The [approved contract](M2_3D_LESSON.md) governs this test. All observations
use base_link longitudinal m/s, source integer ns and explicit development
configuration. The default configuration remains the M2.3B/C probe set.
Use the compiled pure detector as oracle on the exact accepted sequence
for every fixture. Record candidate count, ID, start/end/confirmation,
gap flag, evidence and validity exactly, numeric fields to 1e-9 absolute.
For a gap flag, compare the confirmation observation with the previous
accepted stamp using the configured max gap. The oracle's event output
is frozen before sending the ROS fixture.

### Motion fixture and scoring

Start at 15 m/s, integrate the piecewise accelerations below exactly at
each source stamp, and hold acceleration zero elsewhere. Duration 10 s
inclusive. No measurement noise. The deliberate braking intervals
are the positive physical labels, including the weak third-of-a-second
episode. Cruise and positive recovery are negative controls.

| Start–end (s) | Acceleration (m/s²) | Label |
| --- | ---: | --- |
| 1.0–1.6 | −3.0 | Brake |
| 2.0–3.0 | +1.8 | Recovery |
| 3.5–3.8 | −2.5 | Weak brake |
| 4.5–5.25 | +1.0 | Recovery |
| 6.0–6.8 | −2.8 | Brake |
| 7.5–8.3 | +2.8 | Recovery |

Use the same motion for uniform 20, 50, 100 and 500 Hz source sampling,
and for the irregular fixture with successive 40/60/45/55 ms intervals.
Include both zero and 10 s. Score physical coverage as any positive
interval overlap, localization using one-to-one highest IoU ≥0.5 with
chronological ties, false positives as unmatched candidates, and absolute
start/end errors for matches. Score actual output and full-input oracle
separately where delivery differs. These labels support comparison of the
test fixture and delivery. The earlier 324-drive evaluation is the broader
synthetic evidence and its seven misses remain tracked.

For arrival invariance append the established 20 Hz clean short brake
fixture at 11 s, stopping at its first unflagged sample at 13.4 s, then
send (13.8 s, 14.1 m/s). Run fresh installed detector instances with the
same accepted sequence: fastest acknowledged lockstep, minimum 15 ms wall
spacing, and lockstep with 350 ms wall pauses after samples at or just
after 1.2 s, 1.8 s and 13.4 s. Compare the full ordered candidates and
accepted stamps. Assert no newly emitted event during each pause.

### Boundary and recovery fixtures

Exact state-machine boundary fixtures explicitly select the existing
test configuration with EMA tau 1e-12 s and other development parameters
unchanged. This isolates thresholds from smoothing.

- Gap limit: (0,10), (250 ms + delta,9), (350 ms + delta,8),
  (500 ms + delta,8), (600 ms + delta,8), (750 ms + delta,8),
  delta = 0 and 1 ns. Check strict reset boundary.
- Hint, tentative, running: prefixes respectively
  (−100,10),(0,10),(100,9.9); (0,10),(100,9.5);
  (0,10),(100,9.5),(200,9) in ms. Add 300 ms to the final stamp,
  start next segment at 10 m/s and follow with the common run below.
  Running discard warns, and the recovered event has ID 1.
- Common run relative to its segment start (ms, m/s)
  (0,10),(100,9.5),(200,9),(350,9),(450,9),(600,9).
  Check no event before confirmation and restart identity.
- Pending gap: common run through 350 ms and then (700,0), closes on gap
  with unavailable post median.
- Merge equality and +1 ns: common run through 350 ms, (450,9),
  (550 ms + delta,8), (650 ms + delta,7), (850 ms + delta,7),
  (950 ms + delta,7), (1100 ms + delta,7). Require one merged event at
  equality and two events at +1 ns.
- Rejections and pauses: common run with duplicate, decreasing and malformed
  stamps inserted after accepted samples at 0, 100, 200 and 350 ms.
  Pause 350 ms wall time at 200 and 350 ms. Rejection warnings and exact
  accepted history required. Restart with the common run and compare ID 1.
- Non-default configuration: common run with tau 1e-12 s, drop threshold
  1.1 m/s and evidence window 0.15 s. Verify parameter readback/mutation
  rejection and the resulting below-threshold candidate and metadata.
- Dense capacity: 300 constant 10 m/s observations at 1 ns intervals
  starting zero, then common run from 100 ms through 600 ms, followed
  by another common run shifted 800 ms. Require capacity warnings,
  first pre median unavailable, and later full evidence; core peak 256.
- Late join and delayed observer: common run repeated every 1 s with
  the boundary configuration for 15 candidate intervals. After ID 1,
  match a new Reliable/Volatile depth-ten subscriber and spin it briefly;
  require no replay. Verify ID 2 after joining. Then suspend its executor
  while the primary probe drives IDs 3–15 in lockstep. Resume for 1 s
  and record IDs delivered from this bounded history. The primary probe
  must see all 15. Late observer backlog is descriptive.

### Load measurement

Run the installed two-node path three times at paced 20 Hz with debug
acknowledgements, then one run each at 50 Hz and 100 Hz, one 500 Hz source
burst (25 observations published back-to-back every 50 ms), then paced
20 Hz once with debug disabled. Each fresh graph observes intermediate
EgoStates and BrakeEvents and starts only after all endpoints match.
Schedule sends by monotonic absolute deadlines, without waiting for individual
acknowledgements. Spin the observer between sends, record the wall send
timestamp immediately before each publish and receive timestamp at callback
entry. After the last send, drain callbacks for 1 s. Record raw counts and
ordered stamp sequences, gaps, capacity warnings, wall-time send spacing
and scheduling slip, sampled process RSS at start/end, and compare actual
accepted ordered input to the oracle. Debug-disabled run uses intermediate
observations and has no independent detector acceptance count.

For the paced reference gate each of the 201 observations must be seen and
acknowledged, all oracle candidates must match, and there must be zero
unexpected resets/rejections. Pool closing-observation-to-consumer latency
from the three runs. Report median, nearest-rank p95 (sorted element
ceil(0.95*N), one-based), maximum and all event latencies. Gate p95 ≤100 ms
and max ≤250 ms. Source confirmation delay uses confirmation minus end
in source ns and is reported independently. Stress runs are descriptive.
No thresholds or gates change after measurement.

The compiled oracle was evaluated before any ROS load or replay run.
Expected IDs are 1, 2, 3 (and 4 for irregular + gap) in order. Each cell
contains start/end/confirmation in source ms and evidence class.

| Sampling | Candidate 1 | Candidate 2 | Candidate 3 | Candidate 4 |
| --- | --- | --- | --- | --- |
| 20 Hz | 1050/1750/2000 pass | 3600/3900/4150 below | 6050/6950/7200 pass | |
| 50 Hz | 1080/1720/1940 pass | 3600/3880/4100 below | 6080/6920/7140 pass | |
| 100 Hz | 1080/1720/1930 pass | 3610/3880/4090 below | 6090/6920/7130 pass | |
| 500 Hz | 1088/1720/1922 pass | 3618/3872/4074 below | 6096/6912/7114 pass | |
| Irregular + gap | 1040/1745/2000 pass | 3600/3900/4145 below | 6040/6945/7200 pass | 13050/13400/13800 unavailable, gap |

All full-input rate oracles cover 3/3 physical intervals, with 3/3 IoU
matches at 20/50/100 Hz and 2/3 at 500 Hz. The latter weak episode
overlaps but misses the IoU threshold. Irregular + gap has 251 observations,
four candidates and two source gaps.

## Commands

From `sts_ws/` in the locked Pixi workspace, build then run the
detector tests with the workspace overlay, local DDS networking, and a
writable log directory. The dedicated load script reports one compact
JSON record per run and the pooled reference gate:

```sh
pixi run --locked colcon build --packages-select sts_interfaces sts_contract_publisher_cpp sts_contract_subscriber_py sts_ego_state_cpp sts_event_detector_cpp --cmake-args -DCMAKE_BUILD_TYPE=Release
pixi run --locked bash -c 'source install/setup.bash
export ROS_LOG_DIR=/private/tmp/sts-m23d-ros-logs
export AMENT_CPPCHECK_ALLOW_SLOW_VERSIONS=1
colcon test --packages-select sts_event_detector_cpp --return-code-on-test-failure --pytest-args -v'
pixi run --locked bash -c 'source install/setup.bash
export ROS_LOG_DIR=/private/tmp/sts-m23d-ros-logs
export BRAKING_PROBE="$PWD/build/sts_event_detector_cpp/braking_probe"
python -B src/sts_event_detector_cpp/test/measure_braking_pipeline.py > /private/tmp/sts-m23d-measurements.jsonl'
pixi run --locked bash -c 'source install/setup.bash
export ROS_LOG_DIR=/private/tmp/sts-m23d-ros-logs
colcon test --packages-select sts_interfaces sts_contract_publisher_cpp sts_contract_subscriber_py sts_ego_state_cpp --return-code-on-test-failure --pytest-args -v'
```

## Installed-node results

All 15 additional acceptance cases passed (41.61 s). The three arrival
patterns each acknowledged the same 251 irregular observations in order,
and each emitted the four exact oracle candidates, including the weak
candidate and pending gap closure. Wall-time pauses had no premature
publication or source-gap reset. Two source-time gaps were intentional.
The equality and +1 ns gap and merge cases, incomplete-state resets,
pending closure, twelve rejection injections, paused running/pending
streams, and rewind via a new process all passed. The alternate startup
configuration returned the applied .15 s window and 1.1 m/s threshold and
rejected mutation of every parameter. The dense test produced explicit
46 capacity-loss warnings across 311 accepted observations and an unavailable
pre median, then recovered full evidence. The core oracle reached the fixed
256-observation limit.

The late subscriber matched after ID 1, received no replay and observed
ID 2 after joining. In a separate focused repeat, its executor was paused
while the primary consumer received IDs 3–15. The primary received all
15 candidates and the resumed subscriber received IDs 6–15 (the latest
ten of the thirteen candidates emitted while paused). IDs 3–5 were absent
from this receiver's observed backlog. This is measured behavior of the
local bounded QoS profile.

To print the paused-backlog result from the repository's `sts_ws/` directory:

```sh
pixi run --locked bash -c 'source install/setup.bash
export ROS_LOG_DIR=/private/tmp/sts-m23d-ros-logs
export BRAKING_PROBE="$PWD/build/sts_event_detector_cpp/braking_probe"
python -B -m pytest -s -q src/sts_event_detector_cpp/test/test_braking_acceptance.py -k late_join'
```

## Measured load results

All seven runs used the installed two-node path. Each reference run matched
every oracle field and delivered every source observation in order. The
detector debug acknowledgements provide evidence of actual detector input
in runs 1–6. The intermediate Python EgoState monitor and the detector
subscribe separately, so differences between their counts cannot locate
where an individual sample was lost.

| Run | Intended Hz | Achieved Hz | Source sent | Ego monitor | Detector accepted | Events / delivered oracle | Full oracle agreement |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | --- |
| 1 | 20 | 19.995 | 201 | 201 | 201 | 3/3 | Exact |
| 2 | 20 | 20.005 | 201 | 201 | 201 | 3/3 | Exact |
| 3 | 20 | 20.001 | 201 | 201 | 201 | 3/3 | Exact |
| 4 | 50 | 49.997 | 501 | 501 | 501 | 3/3 | Exact |
| 5 | 100 | 100.011 | 1001 | 1001 | 1001 | 3/3 | Exact |
| 6, bursts of 25 | 500 | 499.982 | 5001 | 1621 | 1975 | 3/3 | Different intervals |
| 7, debug off | 20 | 20.001 | 201 | 201 | Unobserved | 3 emitted | Exact |

Runs 1–5 had zero loss at either observed boundary. In run 6, 3,380
source stamps were absent at the ego monitor and 3,026 at the detector
(39.5% of sent observations accepted by the detector). There were 386
detector-only stamps and 32 ego-monitor-only stamps. The actual accepted
order was established, so the pure oracle was rerun on those 1,975
observations and matched all emitted event fields. The burst introduced
one source-gap reset, while other runs had zero. No observed run had a
rejection, discarded active candidate or capacity warning. The calculated
peak oracle buffer counts were 4, 4, 4, 10, 20, 74 and 4 (last using the
ego monitor proxy). The full-input 500 Hz oracle would have peaked at 100.

These are loss observations after the fixed one-second receiver drain.
The Best Effort Odometry path, middleware/executor queues, and the two
independently scheduled EgoState subscriptions can all affect delivery.
The harness cannot assign each missing stamp to a specific transport or
queue. The burst's achieved send rate was near 500 Hz in aggregate, but
its median wall send spacing was 0.070 ms because of back-to-back sends.

### Event latency

Each row gives the three latencies in source event order. Timing begins
immediately before publishing the closing Odometry observation and ends
at the Python BrakeEvent callback. These are measurements of the test
graph on one host. The separately measured source confirmation delay
follows the state machine.

| Run | Three wall latencies (ms) | Source confirmation delay (ms each) |
| --- | --- | ---: |
| 1 | 18.577, 17.544, 17.732 | 250 |
| 2 | 21.789, 11.932, 14.670 | 250 |
| 3 | 2.529, 3.894, 18.881 | 250 |
| 4 | 13.286, 17.858, 19.267 | 220 |
| 5 | 11.565, 13.861, 6.631 | 210 |
| 6 | 47.752, 19.883, 297.258 | 202 |
| 7, debug off | 12.898, 21.367, 11.560 | 250 |

**Reference gates passed.** The nine 20 Hz reference wall latencies have
median 17.544 ms, nearest-rank p95 21.789 ms and maximum 21.789 ms.
With N=9, p95 selects the ninth ordered observation. This satisfies the
100 ms p95 and 250 ms maximum budgets. The burst exceeded the reference
maximum on one event and was evaluated descriptively as specified.

Debug-disabled run 7 matched the full oracle and all 201 intermediate
observations. Its median and maximum closure latencies were 12.898 and
21.367 ms. A direct detector acceptance count is unavailable because debug
instrumentation was disabled. The small number of events and scheduling
variation preclude attributing the difference to logging alone.

### Send scheduling, monitor latency and resources

All timing values are ms. RSS columns report snapshots of the ego and
detector process resident sizes in KiB before/after each run.

| Run | Send slip p95 / max | Send spacing median / p95 | Intermediate receive median / p95 / max | Ego / detector RSS start → end |
| --- | --- | --- | --- | --- |
| 1 | 3.308 / 8.005 | 50.042 / 52.016 | 9.137 / 92.015 / 568.751 | 23776 / 22720 → 23824 / 22928 |
| 2 | 2.902 / 7.276 | 49.943 / 51.949 | 10.046 / 22.898 / 122.348 | 23712 / 22864 → 23744 / 23056 |
| 3 | 6.989 / 10.513 | 49.867 / 54.105 | 9.232 / 19.516 / 119.961 | 23744 / 22912 → 23792 / 23136 |
| 4 | 4.177 / 17.663 | 19.993 / 22.707 | 8.709 / 17.523 / 38.590 | 23648 / 22688 → 23680 / 23040 |
| 5 | 4.330 / 32.679 | 9.964 / 13.348 | 7.767 / 15.613 / 64.714 | 23776 / 22944 → 23824 / 23296 |
| 6 | 8.067 / 23.143 | 0.070 / 0.769 | 9.223 / 51.700 / 1440.781 | 23744 / 22848 → 16992 / 16352 |
| 7 | 4.065 / 11.095 | 50.016 / 52.848 | 9.014 / 16.020 / 144.069 | 23712 / 22848 → 23744 / 22912 |

High individual intermediate monitor delays occurred even in the continuous
reference runs, and the burst contained a delay of 1.44 s. These include
the independent observer's scheduling and delivery. The harness has no
per-middleware-stage timestamps to establish the cause. The closing event
latency gate therefore measures its specified path independently of
intermediate monitor timing. RSS values are process snapshots, not peaks
or a memory-leak assessment. Short synthetic loads and 256-sample core
capacity tests support bounded state for this scope.

### Physical interval score and limitations

All repeat/normal-rate deliveries covered 3/3 deliberate braking intervals
and matched 3/3 at IoU ≥0.5, with zero unmatched detections. Mean values
are unnecessary for the three labels; the start/end absolute errors in ms
were (50,150), (100,100), (50,150) in physical order at 20 Hz,
(80,120), (100,80), (80,120) at 50 Hz and
(80,120), (110,80), (90,120) at 100 Hz. The weak candidate was retained.

The 500 Hz full-input oracle covered all three but matched only two
intervals; its weak candidate was the unmatched detection. The burst
with missing samples produced coverage and IoU scores of 3/3 with zero
unmatched detections. Its timestamp errors in physical order were
(98,140), (98,90), (98,106) ms and the event ranges were
1098–1740, 3598–3890 and 6098–6906 ms. These scores depend on the
observed deliveries and limited labels. They give no general evidence
that discarding samples improves detection. The broader M2.3B synthetic
recall results (including seven misses after separate timing correction)
remain the evidence for candidate-qualification research.

## Build and regression

All five packages built successfully in the locked Pixi macOS arm64
environment (Release). The detector package reported 99 test records,
zero errors, failures or skips, including 22 core GoogleTests, the existing
16 M2.3C installed-node cases, 15 M2.3D cases, the existing 324-drive /
802-prefix Python comparison and lint wrappers/checks. The expanded
cppcheck warning/performance/portability scan passed on six C++ files.
The static-check invocation is recorded in the
[M2.3C report](M2_3C_ROS_ADAPTER.md#reproduction-on-macos-arm64-locked-pixi).

The final earlier-package regression also passed. Counts include CTest
wrappers and lint records. Each package's result was read with
`pixi run --locked colcon test-result --test-result-base build/<package> --verbose --all`.

| Package | Test records | Errors / failures | Skips |
| --- | ---: | ---: | ---: |
| sts_interfaces | 5 | 0 / 0 | 0 |
| sts_contract_publisher_cpp | 12 | 0 / 0 | 1 |
| sts_contract_subscriber_py | 6 | 0 / 0 | 0 |
| sts_ego_state_cpp | 87 | 0 / 0 | 4 |
| sts_event_detector_cpp | 99 | 0 / 0 | 0 |
| Total | 209 | 0 / 0 | 5 |

The five skips are the previously documented cppcheck tooling skips in
earlier packages. The prior 32 estimator unit cases and 24 ego-state node
integration cases passed. The existing RoboStack incremental-install
Mach-O diagnostics and M1 event-loop warning were observed.

This submilestone extends only test and measurement code. The adapter,
causal algorithm, wire schema and approved QoS remain as independently
reviewed in M2.3C. The next review must consider M2.4 history retention
against source confirmation delay plus delivery/scheduling latency,
including the measured burst delivery losses. Real-data thresholds,
production real-time assurance and rosbag2 equivalence require later
milestone evidence.

## Independent review

The lessons and approvals chat inspected the test-only changes, verified
the recorded measurement rows and independently recalculated the nine-event
reference latency median and nearest-rank p95. All three reference delivery
gates and both timing gates passed with the originally approved limits.

A separate two-node fixture used a 10 s repeated 2.5 s profile. Velocity
started at 18 m/s, decelerated by 3 m/s² from 0.5–1.0 s in each cycle,
recovered at +3 m/s² from 1.5–2.0 s and held constant elsewhere. Each
sample was a floating-point velocity. The wall-replay run used the same
20 Hz stamped samples as the paced run, with additional 350 ms wall
pauses. All intermediate stamps and values and accepted detector stamps
were checked, and each published candidate was compared field by field
against the compiled core.

| Independent run | Observations sent / accepted | Exact candidates | Closing latency maximum (ms) |
| --- | ---: | ---: | ---: |
| Paced 20 Hz | 201 / 201 | 4/4 | 15.479 |
| Variable wall replay | 201 / 201 | 4/4 | 17.510 |
| Paced 50 Hz | 501 / 501 | 4/4 | 14.565 |

An initial independent attempt encountered a sender scheduling stall and
received 195 of 201 observations. Another attempt revealed an integer
assigned to a Python float64 field, which produced incorrect received
velocity values in this runtime. The fixture was corrected to explicitly
construct floats and assert every intermediate velocity against the source.
The successful repeats above used that corrected fixture. The earlier
delivery loss remains evidence of sensitivity to scheduling and queueing.

The four preceding packages passed an independent regression run, and the
final package summaries were checked. There are 209 records, zero failures
or errors and five existing tooling skips. The detector has 99 records with
zero skips. No production change was needed.

## GitHub publication and Ubuntu CI

The approved implementation commit
[`1880956`](https://github.com/hariharan-c1/signals-to-semantics-ros2/commit/1880956854a58e35c9735568a784187e0743d18d)
was published to `feat/streaming-vehicle-core`. The updated workflow built
all five packages in the locked Pixi environment on Ubuntu 24.04.
[GitHub Actions run 12](https://github.com/hariharan-c1/signals-to-semantics-ros2/actions/runs/51463051718)
completed successfully on 2026-12-23. Its logs report 209 test records,
zero errors or failures, five earlier tooling skips, and 16 M2.3C plus
15 M2.3D installed-node tests passed. The paced load and latency measurements
above were performed locally on the Apple M1 Pro.
