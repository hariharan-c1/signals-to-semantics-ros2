# M2.3A synthetic braking trigger comparison

## Protocol fixed before execution

Can a causal rule preserve the braking interval when noise keeps the
[pilot](M2_3A_CONDITIONING_PILOT.md#mentor-review-after-the-pilot) candidate
open? This experiment uses fixed probes without fitting or selecting thresholds.

### Inputs and physical labels

Start at 15 m/s along ego X and integrate the acceleration below, zero elsewhere.
Each trace runs from 0 through 8 s. Append 20 copies of the final **observed**
velocity at 50 ms intervals. Inspect state at 8 and 9 s without forcing closure.

| Fixture | Acceleration in m/s² and time in seconds | Target interval (s) |
| --- | --- | --- |
| Cruise | 0 | None |
| Mild | −0.65 over 2–4 | None |
| Clear | −3 over 2–3 | 2–3 |
| Interrupted | −3 over 2–2.65 and 2.8–3.45 | 2–3.45, one episode across the 150 ms pause |
| Short | −3 over 2–2.30, physical drop 0.90 m/s | 2–2.30 |

Cross each fixture with regular 50 ms and repeating 35/65/45/55 ms intervals.
Use clean velocity, the pilot cycle [0, .08, −.06, .04, −.08, .02, −.04, .06]
m/s, and ten sequences of independent uniform errors in [−.08, .08] m/s
from Python `random.Random` seeds 0–9. Restart each sequence for every fixture
and grid so errors match by sample index. Each method and rule sees the same
120 traces, comprising 72 positives and 48 controls. The repeated errors and
simple motion profiles limit generalization.

### Rules

Reuse pilot raw and velocity EMA (time constant 150 ms) backward differences
with actual source intervals. A and J mean valid acceleration ≤ −1.3355918960530604
m/s² and valid jerk ≤ −6.227569436108014 m/s³ respectively.

| Rule | Entry and continuation |
| --- | --- |
| OR | A or J throughout, as in the pilot |
| A only | A throughout |
| Assisted | Require consecutive A samples spanning at least 100 ms for a new run. Use the first A as onset, extended back to the latest preceding J within 100 ms of that first A if available. A break before qualification cancels the tentative start. Once qualified, only A sustains or resumes the run during the merge gap. J alone cannot extend it. |
| Hysteresis | Enter or resume with A. While running, stay active with valid acceleration ≤ −0.8 m/s². |

An assisted hint expires after 100 ms without A. Its timestamp and velocity
are frozen when A begins. Count hints and tentative starts separately from
qualified runs. Each method uses its own velocity for the drop. Keep the
pilot's first unflagged end, inclusive 200 ms merge, strict confirmation on
the first sample **after** end + 200 ms, duration ≥ 250 ms and drop ≥ 0.8 m/s.
Use integer nanoseconds. On a gap > 250 ms, close pending events, discard
active runs and clear all history. Gaps are tested separately from scoring.

### Scoring and checks

- Score confirmed events after the tail using the pilot's greedy one-to-one
  interval IoU ≥ 0.5 against physical labels. An unmatched detection counts
  as a false positive (FP) even on a missed positive fixture. Count true
  positives (TP), FP, misses, FP on each control and detections during the tail.
- Report results by sampling and noise, active or pending runs before/after
  the tail, and matched mean absolute start/end errors, mean confirmation
  delay from detected end and mean signed confirmation time relative to
  physical end. All timing metrics use source time.
- Check OR event and gap-discard equality with the pilot on its six fixtures
  and the crossed traces. Reproduce the mentor's 0.10–8.05 s event confirmed
  at 8.30 s on cyclic mild regular and clear irregular inputs, raw and EMA.
  Check hint expiry, sustained entry, hysteresis, merge boundaries, resets
  and prefix causality. Compare stdout from two independent runs byte for byte.

## Measured results

Run the [comparison script](../../tools/m2_3a_trigger_comparison.py) from the
repository root. Two Python 3.9.6 runs produced byte-identical output. Pilot
equivalence, both mentor cases, transition assertions and causal checks passed.
The checks compare confirmed events at ten selected prefixes and at 8 s with
the events already available at those times in the full run.

```bash
python3 -B tools/m2_3a_trigger_comparison.py
```

Each row covers 120 traces. All rules produced zero cruise FP. The mild column
is a subset of total FP. Open counts show running / pending at 8 s. The last
column counts events first confirmed during the tail, included in the totals.

| Method | Rule | TP | FP | Misses | Mild FP | Open | Tail events |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Raw | OR | 4 | 86 | 68 | 22 | 95 / 15 | 54 |
| Raw | A only | 45 | 33 | 27 | 17 | 40 / 55 | 0 |
| Raw | Assisted | 46 | 11 | 26 | 0 | 0 / 0 | 0 |
| Raw | Hysteresis | 44 | 34 | 28 | 17 | 40 / 55 | 0 |
| EMA | OR | 24 | 46 | 48 | 10 | 50 / 50 | 8 |
| EMA | A only | 48 | 0 | 24 | 0 | 0 / 0 | 0 |
| EMA | Assisted | 49 | 0 | 23 | 0 | 0 / 0 | 0 |
| EMA | Hysteresis | 48 | 0 | 24 | 0 | 0 / 0 | 0 |

At 8 s assisted raw had 65 hints and 40 tentative starts. Assisted EMA had
55 hints and zero tentative starts. Every rule was idle after the tail.
On the mentor's two traces, raw and EMA OR each had an active run at 8 s
and confirmed **0.10–8.05 s at 8.30 s**. This creates a mild-control FP.
On irregular clear braking, the interval misses the IoU requirement for
2–3 s and counts as both an FP and a miss.

### Sampling and noise

Cells show TP / FP / misses. Each clean or cyclic cell covers three positives
and two controls. Each random cell covers 30 positives and 20 controls. On
both clean grids all eight combinations scored **2 / 0 / 1**.

| Method and rule | Regular cyclic | Irregular cyclic | Regular random | Irregular random |
| --- | --- | --- | --- | --- |
| Raw OR | 0/4/3 | 0/4/3 | 0/39/30 | 0/39/30 |
| Raw A only | 2/2/1 | 2/1/1 | 18/14/12 | 19/16/11 |
| Raw assisted | 2/0/1 | 0/0/3 | 22/5/8 | 18/6/12 |
| Raw hysteresis | 2/2/1 | 2/1/1 | 18/14/12 | 18/17/12 |
| EMA OR | 0/4/3 | 0/4/3 | 9/19/21 | 11/19/19 |
| EMA A only | 2/0/1 | 2/0/1 | 20/0/10 | 20/0/10 |
| EMA assisted | 2/0/1 | 2/0/1 | 20/0/10 | 21/0/9 |
| EMA hysteresis | 2/0/1 | 2/0/1 | 20/0/10 | 20/0/10 |

### Timing and short braking

Means in ms cover matched events only. Small matched sets, especially the
four raw OR matches, limit comparisons. The last two columns measure time
from each end to confirmation.

| Method and rule | Absolute onset error | Absolute end error | From detected end | From physical end |
| --- | ---: | ---: | ---: | ---: |
| Raw OR | 42.5 | 46.2 | 252.5 | 298.8 |
| Raw A only | 181.1 | 209.9 | 250.1 | 460.0 |
| Raw assisted | 59.7 | 235.1 | 249.8 | 484.9 |
| Raw hysteresis | 198.1 | 229.8 | 249.5 | 479.3 |
| EMA OR | 195.2 | 292.3 | 247.3 | 539.6 |
| EMA A only | 117.9 | 144.0 | 249.0 | 392.9 |
| EMA assisted | 59.7 | 145.1 | 248.9 | 394.0 |
| EMA hysteresis | 117.9 | 206.0 | 252.7 | 458.8 |

EMA A only, assisted and hysteresis each matched all 48 clear and interrupted
episodes. On these same 48 cases assisted onset reduced mean absolute start
error from 117.9 to 60.2 ms. The earlier timestamp is assigned once sustained
acceleration qualifies. Hysteresis increased mean end error to 206.0 ms.

Assisted EMA matched only 1 of 24 short episodes. On clean regular input the
0.90 m/s physical drop begins at 2.00 s. Raw measures 14.85 to 14.10 m/s from
2.05 to 2.35 s. Assisted EMA measures 14.957 to 14.268 m/s from 2.05 to 2.40 s.
Both durations pass, but the measured drops of 0.75 and 0.689 m/s fall below
the 0.8 m/s probe. Sampling the velocity at the first flagged point loses part
of the physical drop, and EMA also spreads the change beyond the detected end.

## Independent review

I reconstructed the labeled drives and grouped threshold crossings into
intervals offline to cross-check the streaming experiment. The resulting
start, end and confirmation times agreed for all 960 runs, including empty
outputs. For assisted onset, a broken tentative start consumes its earlier
jerk hint. The next attempt needs fresh evidence.

On the same 48 clear and interrupted cases, EMA acceleration alone and EMA
assisted onset both confirmed a mean 392.9 ms after the physical end. The
improvement is in the recorded start time. It does not advance publication.

To diagnose the short cases, I inspected each duration-qualified assisted EMA
candidate before the speed-drop check. All 24 passed duration. Measured speed
drops ranged from 0.554 to 0.804 m/s. Only one met 0.8 m/s. Among the 23
rejected candidates, 18 met the overlap criterion and five also missed it.
This diagnostic leaves the scored rules and totals above intact.

## Recommendation for review

Carry EMA assisted onset forward for evaluation alongside EMA acceleration
alone as the simpler baseline. Review which velocity samples should define
speed drop for short episodes before selecting a rule. The repeated jerk
failures argue against using jerk alone to extend a run at these probe values.
These synthetic labels and source-time delays support a detector discussion
only. AV2 calibration, held-out evaluation, production settings, gap and stream
termination policies, and ROS contracts remain open.
