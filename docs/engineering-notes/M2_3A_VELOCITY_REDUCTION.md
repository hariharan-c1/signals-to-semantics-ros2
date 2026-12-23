# M2.3A velocity reduction at candidate closure

## Protocol fixed before execution

Use the [trigger comparison](M2_3A_TRIGGER_COMPARISON.md#protocol-fixed-before-execution)
fixtures, physical labels, time-aware velocity EMA (150 ms), acceleration-only
and jerk-assisted triggers. Keep the 100 ms hint and sustained onset rules,
250 ms minimum duration, inclusive 200 ms merge gap and **0.8 m/s** minimum
drop. All times use integer source nanoseconds. No fitting or tuning.

Run both triggers on the same 120 drives (72 positive, 48 controls). Score a
separate negative control with −2.5 m/s² over 2.00–2.30 s, a 0.75 m/s drop,
on both grids with clean, cyclic and ten seeded noise sequences (24 drives).
Each 8 s trace receives the same 20 copies of its final observed velocity at
50 ms intervals. No forced closure at stream end.

For each duration-qualified candidate use its detected start S, first
unflagged end E after merging and original confirmation time. Compute these
three drops in m/s from observations already delivered at that decision.

| Method | Measurement |
| --- | --- |
| A | EMA at S minus EMA at E |
| B | EMA immediately before S minus EMA at E |
| C | Median raw velocity in [S − 200 ms, S) minus median raw velocity in (E, E + 200 ms] |

Use an ordinary sample median, averaging the middle pair for even counts.
B requires one predecessor. C requires at least one observation in each
window. Count insufficient evidence separately and reject that measurement
without fallback or extra waiting. Use the same continuous segment only.
On a gap over 250 ms discard active runs and close pending candidates with
pre-gap observations only, then clear history. Normal confirmation uses the
first sample strictly after E + 200 ms.

Score by greedy one-to-one interval IoU ≥ 0.5 against physical labels.
Count matches, unmatched detections (FP), misses, clear and interrupted
matches, cruise and mild FP, and separate supplemental FP. For short events
report duration qualification, drop passes, matches and overlap failures.
An unmatched detection on a missed drive contributes both an FP and a miss.
Measure matched mean absolute start/end errors and mean confirmation delay
from detected and physical end. Inspect one clean regular short trace.

Verify original event equality for A, shared timestamps for A/B/C, prefix
causality through confirmation, window endpoints, missing evidence, gaps and
unfinished streams. Compare two independent runs byte for byte.

## Measured results

Run the [experiment](../../tools/m2_3a_velocity_reduction.py) from the repository root.

```bash
python3 -B tools/m2_3a_velocity_reduction.py
```

All six combinations matched 24/24 clear and 24/24 interrupted events.
Cruise and mild controls produced zero detections. In the 120-drive set,
every false positive was a short detection with insufficient overlap.
The last column reports the separate 0.75 m/s negative control.

| EMA trigger | Drop | TP / FP / misses on 120 | Short drop passes / 24 | Short matches / 24 | Passed but IoU < 0.5 | Control FP / 24 |
| --- | --- | --- | ---: | ---: | ---: | ---: |
| Acceleration only | A | 48 / 0 / 24 | 0 | 0 | 0 | 0 |
| Acceleration only | B | 48 / 1 / 24 | 1 | 0 | 1 | 0 |
| Acceleration only | C | 53 / 17 / 19 | 22 | 5 | 17 | 2 |
| Assisted | A | 49 / 0 / 23 | 1 | 1 | 0 | 0 |
| Assisted | B | 55 / 1 / 17 | 8 | 7 | 1 | 0 |
| Assisted | C | 65 / 5 / 7 | 22 | 17 | 5 | 2 |

Both triggers produced one duration-qualified candidate for every short drive.
Before the drop check, 7 acceleration-only and 19 assisted intervals met the
overlap criterion. This sets the maximum possible matches at fixed boundaries.
With assisted C, two misses failed the drop check and five passed it but missed
overlap. For both triggers, C accepted the supplemental control on both grids
with noise seed 5. The repeated errors across grids limit how far those two
observations generalize. All scored measurements had sufficient samples.

### Timing

Mean source times in ms for matches only. The first two metrics are absolute
errors. The last two measure confirmation relative to each end. Differences
across drop methods reflect which candidates matched. A, B and C shared each
candidate's timestamps and required zero additional samples for confirmation.

| EMA trigger | Drop | Start error | End error | From detected end | From physical end |
| --- | --- | ---: | ---: | ---: | ---: |
| Acceleration only | A | 117.9 | 144.0 | 249.0 | 392.9 |
| Acceleration only | B | 117.9 | 144.0 | 249.0 | 392.9 |
| Acceleration only | C | 116.2 | 139.8 | 248.2 | 388.0 |
| Assisted | A | 59.7 | 145.1 | 248.9 | 394.0 |
| Assisted | B | 58.1 | 146.0 | 249.5 | 395.5 |
| Assisted | C | 56.9 | 140.2 | 248.9 | 389.2 |

On clean regular short braking (2.00–2.30 s), assisted onset yielded
2.05–2.40 s with confirmation at 2.65 s. A measured 0.689158 m/s, B measured
0.731679 m/s and C recovered the physical 0.900000 m/s drop. Only C passed.

Two Python 3.9.6 runs produced byte-identical output. The original trigger
comparison also produced identical output before and after adding the
optional candidate observer and fixture input. Checks passed for A event
equality, first eligible closure, replay just before and at each decision,
the pre-tail prefix, median endpoints, missing evidence, gaps and open runs.

## Independent review

I regenerated the 144 drives and independently grouped acceleration crossings
into intervals. Across 864 drive, trigger and method combinations, candidate
timestamps and acceptance decisions agreed. All 549 computed drop values
agreed within 1e-9 m/s.

For jerk-assisted onset, the mean absolute error against the true 0.90 m/s
drop over **all 24 short drives**, including rejected cases, was 0.1845 m/s
for A, 0.1391 m/s for B and 0.0389 m/s for C. I recommend C for the next
validation step, retaining B as the conservative comparison. Prioritize
independent noise samples near the threshold and review event timing
separately. The 200 ms post-event window fits inside the existing merge wait.

## Recall diagnostic

After the comparison, the product owner selected assisted EMA and C as the
leading design and prioritized candidate recall. I rescored the same 144
traces without changing the original results. In the experiment's
`evaluate("Assisted")` loop, compare `accepted(candidates, "C")` with
`[event for event, _ in candidates]` after the duration check. Count a
positive drive as covered if a candidate and the label share positive time.
Keep the original one-to-one IoU threshold for event recall.

| Use of the 0.8 m/s check | Positive drives covered | IoU ≥ 0.5 matches | Cruise or mild detections | Separate 0.75 m/s detections |
| --- | ---: | ---: | ---: | ---: |
| Reject below threshold | 70/72 | 65/72 | 0/48 | 2/24 |
| Retain for later review | 72/72 | 67/72 | 0/48 | 20/24 |

Five short intervals still start 100–150 ms late and end 135–200 ms late.
Coverage alone would hide these errors. The extra 18 near-threshold
detections measure the cost of retaining weak candidates in these controls.
This is an exploratory rescore of the same fixtures. It provides no
independent estimate of generalization or approval of a new output contract.

## Implications for the detector draft

Review assisted C for short-event recovery and assisted B for fewer false
positives. C still needs evidence on noisy near-threshold controls. With
fixed event boundaries the drop check alone cannot resolve the five assisted
overlap failures.

The [draft](../tasks/M2_STREAMING_VEHICLE_CORE.md#m23-event-detector-contract-draft-for-product-owner-review)
allows consumers to derive the drop from boundary velocities. B uses an earlier
sample and C uses two observed windows. Either choice requires review of how
consumers identify the velocity source, measurement times and unavailable
evidence. The experiment establishes synthetic behavior only. Calibration,
held-out AV2 evaluation and production contract approval remain pending.
