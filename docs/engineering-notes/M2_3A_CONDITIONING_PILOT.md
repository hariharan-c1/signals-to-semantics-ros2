# M2.3A — Synthetic signal-conditioning pilot

**Scope:** Approved local experiment. The production M2.3 contract remains a
draft. AV2 calibration and held-out evaluation remain pending.

## Protocol (fixed before execution)

Compare three methods on the same longitudinal velocity observations (m/s,
`base_link`, source timestamps in integer nanoseconds). Python standard library,
no ROS runtime or external data. The [M2 draft](../tasks/M2_STREAMING_VEHICLE_CORE.md#m23-event-detector-contract-draft-for-product-owner-review)
supplies the experimental detector semantics and threshold probes.

| Method | Signal used for flags and speed-drop check | Availability |
| --- | --- | --- |
| Raw | Input velocity, M2 causal backward differences with actual dt | Current sample |
| EMA | Velocity EMA with `alpha = 1 - exp(-dt / 0.15 s)`, first sample initializes the EMA, then the same backward differences | Current sample |
| SG reference | Centered 9-point order-2 Savitzky–Golay velocity, then two centered differences at 20 Hz | Six future samples (0.30 s), reported only when received |

The SG interior coefficients are `[-21, 14, 39, 54, 59, 54, 39, 14, -21]/231`.
Each centered differentiation extends the required future horizon by one sample.
All three SG quantities are delivered together after six samples. No extrapolation,
padding or one-sided edge gradient is used, so the first/last six samples of each
continuous segment are unavailable and the reference approximates the thesis
interior rather than claiming exact edge parity. SG is excluded for irregular
timestamps instead of silently assigning them a 20 Hz interval or resampling.

### Fixed input traces

All traces start at 15 m/s and span 0–8 s inclusive on a 50 ms grid unless
specified. Velocity is the integral of the stated piecewise constant acceleration,
plus the deterministic cyclic noise sequence `[0, .08, -.06, .04, -.08, .02,
-.04, .06]` m/s where indicated. Outside stated intervals acceleration is zero.

| Trace | Physical acceleration (m/s²) and sampling |
| --- | --- |
| noisy cruise | Zero with noise |
| mild decel | -0.65 from 2–4 s with noise |
| clear braking | -3 from 2–3 s, clean |
| interrupted braking | -3 from 2–2.65 s and 2.8–3.45 s, clean |
| irregular timestamps | -3 from 2–3 s with noise, repeating intervals 35/65/45/55 ms |
| gap reset | -3 from 2–4 s, clean, omit samples 3.00–3.45 s inclusive |

### Experimental rules and metrics

- All methods use the identical thesis probes: acceleration <= -1.3355918960530604
  m/s² OR jerk <= -6.227569436108014 m/s³, minimum duration 250 ms, merge gap
  200 ms, minimum speed drop 0.8 m/s. These values and the EMA time constant are
  fixed probes, with no tuning or production approval.
- Preserve source timestamps and actual availability times separately. Raw and
  EMA use M2 warm-up validity and reset derivative history when input gap is
  strictly greater than 250 ms. EMA resets its velocity too. SG clears its
  stencil on the same discontinuity. A flag requires a valid triggering quantity.
- A segment begins on the first flag and ends on the first unflagged sample.
  Merge a new flagged segment within or at the 200 ms boundary. Confirm only on
  a sample strictly later than end + 200 ms, before processing that sample as a
  possible new start. If a gap arrives, discard an open unclosed run for this
  pilot, close a pending run if it meets duration/drop, and restart empty.
  Report gap-discard counts and do not flush open events at EOF. These are pilot
  conventions for draft decisions that remain open.
- Report flagged source sample count, confirmed event count, event intervals,
  source confirmation time/delay (confirmation availability minus end), and
  gap-discard counts. Relative to SG, pair events by temporal intersection over
  union >= 0.5, greedily highest IoU first, one-to-one (ties in chronological
  order). Report matched count, precision and recall as agreement metrics with
  SG, signed candidate-minus-reference start/end offsets, and confirmation
  delay. Undefined denominators and unavailable references are reported as such.
- Measure RMS acceleration and jerk on the noisy cruise over source timestamps
  common to all methods with valid derivatives. True cruise acceleration/jerk
  are zero. Counts and delay are observed metrics, not performance benchmarks.

### Numerical pilot checks

Use absolute tolerance `1e-9` for valid analytic scalar expectations and exact
integer timestamps. Verify the M2 raw reference sequence (warm-up then expected
velocity/acceleration/jerk), actual-dt EMA update and reset, gap threshold equality
and strict crossing, and the SG analytic quadratic velocity/acceleration/jerk
with the exact six-sample availability delay. A hand-built flag sequence tests
merge equality and strict confirmation, gap discard, and no EOF flush. Clean
constant velocity must have no flags or events in all methods. For each trace,
compare prefix outputs/events against full-run outputs available by the prefix
end, ensuring that future inputs cannot affect already-available results. Run
the entire script twice and compare stdout byte-for-byte. These checks validate
the experiment, not the production selection criteria.

## Executed results

Run from the repository root with Python 3.9.6 (macOS), using
[`tools/m2_3a_conditioning_pilot.py`](../../tools/m2_3a_conditioning_pilot.py).

```bash
python3 tools/m2_3a_conditioning_pilot.py
```

Two independent executions exited successfully, and `cmp` confirmed identical
stdout. All analytic, boundary, matching, cruise and source-prefix causality
assertions passed. The latter compare the output and confirmed event sequence
at every input prefix across the applicable methods and fixtures.

### Event observations

Intervals and delays are in source seconds. `—` means no confirmed event, or
unavailable SG on irregular input. Flags count individual source timestamps
meeting either probe, including those subsequently merged or discarded.

| Trace | Method | Flags | Events | Gap discards | Event interval | Confirmation | Delay |
| --- | --- | ---: | ---: | ---: | --- | ---: | ---: |
| Noisy cruise | Raw | 80 | 0 | 0 | — | — | — |
| | EMA | 80 | 0 | 0 | — | — | — |
| | SG | 0 | 0 | 0 | — | — | — |
| Mild decel | Raw | 80 | 0 | 0 | — | — | — |
| | EMA | 80 | 0 | 0 | — | — | — |
| | SG | 2 | 0 | 0 | — | — | — |
| Clear braking | Raw | 20 | 1 | 0 | 2.050–3.050 | 3.300 | 0.250 |
| | EMA | 22 | 1 | 0 | 2.050–3.150 | 3.400 | 0.250 |
| | SG | 23 | 1 | 0 | 1.900–3.050 | 3.600 | 0.550 |
| Interrupted braking | Raw | 26 | 1 | 0 | 2.050–3.500 | 3.750 | 0.250 |
| | EMA | 30 | 1 | 0 | 2.050–3.600 | 3.850 | 0.250 |
| | SG | 29 | 1 | 0 | 1.900–3.500 | 4.050 | 0.550 |
| Irregular timestamps | Raw | 80 | 0 | 0 | — | — | — |
| | EMA | 72 | 0 | 0 | — | — | — |
| | SG | — | — | — | — | — | — |
| Gap reset | Raw | 29 | 1 | 1 | 3.550–4.050 | 4.300 | 0.250 |
| | EMA | 30 | 1 | 1 | 3.600–4.150 | 4.400 | 0.250 |
| | SG | 21 | 0 | 1 | — | — | — |

Both candidates match both SG events on the clean braking traces (IoU >= 0.5).
For each matched event, raw has start/end offsets +0.150/0.000 s and EMA
+0.150/+0.100 s. Across the five traces with an SG result, each has 2 matches,
3 candidate events and 2 SG events (precision 2/3 = 0.67, recall 2/2 = 1.00).
The gap trace contributes the unmatched event for each candidate. On noisy
cruise and mild deceleration both event lists are empty, so precision and recall
are undefined for those individual comparisons. These figures measure agreement
with the interior SG reference; its gap-dependent coverage limits comparisons.

### Noise on cruise

RMS on the same 149 valid source timestamps across all methods:

| Method | Acceleration RMS (m/s²) | Jerk RMS (m/s³) |
| --- | ---: | ---: |
| Raw | 1.9662 | 77.0629 |
| EMA | 0.3536 | 12.9479 |
| SG | 0.2357 | 3.3245 |

EMA reduces RMS relative to raw by about 82% for acceleration and 83% for jerk,
but its jerk still triggers often at the thesis probe; both flagged 80 cruise
samples. The duration/drop/merge logic produced zero confirmed cruise events.
Neither causal candidate confirmed the irregular/noisy trace despite its known
physical -3 m/s² braking interval. The test combines noise and varying sampling,
so it cannot isolate their individual effects. The fixed probes and the shared
event rules can fail in this setting.

Both clean braking cases demonstrate the trade-off in timing: EMA ends 100 ms
later than raw; the delayed SG starts 150 ms earlier than raw in source time
because its stencil incorporates later observations. SG requires 300 ms of
measurement availability delay plus 250 ms confirmation on the 20 Hz grid.
The gap reset discards each pre-gap open run under the pilot convention. SG has
insufficient centered coverage to confirm a post-gap event on that fixture.

## Mentor review after the pilot

The raw acceleration and jerk values and their availability matched a temporary
probe of the existing C++ `EgoKinematicsEstimator` on all 956 source samples
across the six traces (absolute tolerance `1e-9`, including gap recovery).

**Zero confirmed events can hide an open candidate.** On noisy cruise, mild
deceleration and irregular braking, each causal method still had an active
run at 8.00 s. For mild deceleration the longest interval from a provisional
end to the next flag was 50 ms. For irregular braking it was 65 ms for raw
and 165 ms for EMA. All fit within the 200 ms merge gap.

As a follow-up check, append 20 identical velocity readings at 50 ms intervals
after the last sample of the mild and irregular traces. For each trace, both
methods now report one event spanning **0.10–8.05 s**, confirmed at **8.30 s**.
The mild trace produces a false candidate and the irregular trace loses the
true 2–3 s braking boundaries. The additional samples expose the effect of
repeated threshold crossings without changing the original pilot metrics.

Reproduce the follow-up from the repository root with Python.

```python
from tools import m2_3a_conditioning_pilot as pilot

for name, samples in pilot.traces():
    if name in ("mild decel", "irregular timestamps"):
        stamp, velocity = samples[-1]
        tail = [(stamp + i * pilot.STEP, velocity) for i in range(1, 21)]
        for method in ("raw", "EMA"):
            events, _ = pilot.detect(pilot.condition(samples + tail, method))
            print(name, method, events)
```

In the next comparison, report open runs at the end of the stream and test
whether sustained deceleration should be required to extend a jerk trigger.

## Contract implications and next decision

- Confirm whether to retain raw or EMA as candidates for further evaluation, and
  whether delayed SG should remain only an offline reference or also a tested
  fixed-latency option. Any fixed-latency output must convey its true availability.
- The pilot fixes no production threshold, time constant, sample-rate policy,
  gap/EOF treatment, speed-drop source, wire schema or QoS. Review these against
  the M2.3 draft after lesson discussion. M2.3B–D remain pending.
- AV2 calibration on a development split and evaluation on held-out logs, along
  with numeric acceptance bounds defined before that evaluation, remain pending.
  The synthetic inputs, analytic interior SG implementation and agreement
  metrics cannot substitute for real-log event accuracy, filter edge parity,
  transport verification or measured ROS latency.
