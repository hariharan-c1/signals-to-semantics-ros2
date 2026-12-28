# M2.4A — Rolling ego history and causal scenario capture

**Status:** Approved by the product owner on 2026-12-25 with three
[amendments](#approved-amendments). The core is implemented and verified on macOS and
Ubuntu 24.04 CI ([results](#5-implementation-and-local-results)). It has no ROS node
yet and has had no independent review.

The [M2.3D verification report](M2_3D_ROS_ACCEPTANCE.md) established the
braking detector's source confirmation behavior and observed delivery
limits. [Architecture V2, section 14](../DESIGN_SESSION_0_V2.md) requires
configurable pre-event, event and post-event history. The
[V3 amendment](../DESIGN_SESSION_1_V3.md) prioritizes an online MVP with
deterministic evidence and physical ranking. The first core will capture
ego observations. Actor, risk and ranking streams enter in later milestones.

## Approved amendments

A throwaway prototype fed by the M2.3E detector reproduced the worked example
and exposed three points, resolved as follows.

1. **Retention 30 s, both sample caps 4096.** With 15 s and 2048 samples, 5 of
   16 synthetic stops (50, 80, 100 and 130 km/h at 1.5, 2, 3 and 6 m/s²) lost
   part of their requested context, at 20, 50 and 100 Hz alike. All 16 were
   complete with the amended values. The need is pre-context plus event
   duration plus confirmation delay.
2. **Start coverage.** The requested start is covered when an accepted sample
   exists at or before it and no sample at or after it was evicted before the
   event was accepted. The oldest retained sample alone cannot decide this.
3. **Repeatable decision time.** A `Ready` window reports the first accepted
   ego stamp at or after both the requested end and the confirmation, even when
   the event callback runs later. If that sample was already evicted, use the
   earliest retained later sample. Such a window is partial.

## 1. Why continuously retain history?

The detector confirms a short braking candidate at source time 2.65 s.
Its recorded start is 2.05 s and end is 2.40 s. A consumer that begins
recording only when it receives the event has already missed the event.
Keep a bounded history before any candidate arrives.

With the development context lengths of 2 s on both sides, the
requested closed interval is [0.05, 4.40] s. Capture the original stamped
ego observations in this interval, including samples exactly at each
endpoint. At 20 Hz the confirmed candidate is known roughly 1.75 s
before the desired post-context boundary. Wait for source observations
until that boundary is reached, then freeze the captured history.
If the boundary falls between samples, a later accepted sample establishes
the source watermark; it need not be included in the requested interval.

## 2. Source-time watermark and message ordering

The window manager receives ego observations and braking candidates through
separate subscriptions in the future ROS adapter. Their callbacks can
interleave. The candidate's confirmation stamp is a source observation,
and the latest accepted ego timestamp is the ego watermark.

Normal readiness is reached when the watermark is at least the later of
the requested end and the candidate confirmation stamp. This works when
the event arrives before the corresponding ego observation, while the
window is still collecting post-context, or after the entire interval.
No wall timer advances a source watermark. Record the source time at
which the freeze decision was possible and preserve the original event
times. A long pause leaves unfinished windows pending. The explicit
`finish()` operation declares the end of both input streams.

The core must produce the same selected stamped observations given
equivalent deliveries and sufficient retained history. Delays that cause
retention or capacity loss can instead produce explicit partial windows.

## 3. Approved local C++ core

Create the approved `sts_window_manager_cpp` package. Its first deliverable is
an independent C++17 library and tests. The core accepts a validated ego
observation with integer source nanoseconds, signed longitudinal m/s, and
optional acceleration and jerk in SI units.
Preserve derivative validity and values. The pure temporal trigger is
the detector's local event ID, start, end and confirmation times. Weak
and unavailable evidence candidates have the same capture rights as
above-threshold candidates.

Approved explicit development configuration:

| Parameter | Value | Purpose |
| --- | ---: | --- |
| Pre-context | 2 s | Retain approach context |
| Post-context | 2 s | Retain reaction and recovery context |
| Rolling retention | 30 s | Retain history before event confirmation and delivery |
| Maximum continuity gap | 250 ms | Match the current ego and detector development gap |
| Maximum rolling observations | 4096 | Bound memory even under high source rate |
| Maximum samples per capture | 4096 | Bound long and dense event windows |
| Maximum pending captures | 16 | Bound multiple simultaneous events |

These are explicit experimental parameters. Pre and post context must be
nonnegative. Retention and continuity gap must be positive. Validate durations
as integer nanoseconds and capacities as positive sizes. Check timestamp arithmetic
for overflow, and permit negative source epochs. Require retention at least
pre-context. A duration or event delay longer than available history can
yield a partial window. Evaluate these bounds on more realistic data later.

### Input and ownership rules

- Accept strictly increasing ego stamps and finite signed velocity.
  Valid derivative values must be finite. Unavailable derivatives remain
  optional values. Rejected observations change no accepted history.
- Maintain an ordered rolling deque, evicting readings older than the
  configured source-time retention and then enforcing the count cap.
  Track losses and observable gaps. The original source samples are
  retained; do not interpolate or reconstruct missing observations.
- Require nonzero, strictly increasing event IDs, increasing confirmation
  stamps and valid ordered start < end < confirmation. Ignore duplicates
  and stale events; count skipped IDs, including an initial ID greater
  than one, without fabricating events. Treat
  one instance as one detector run; restart the window manager with a
  new detector run or rewind. Check signed timestamp range before
  subtracting pre-context or adding post-context.
- On a valid event, copy the available in-range history into a bounded
  pending capture. Collect subsequent in-range observations into every
  applicable pending capture. This preserves pre-context that would
  otherwise be evicted during the post-context wait. Overlapping event
  windows may share physical samples in their separate snapshots.
- On normal readiness, emit one immutable value for the event with
  requested interval, actual observations, event identity and source
  decision time. Multiple captures can become ready on one observation.
  A frozen output owns its observations and must be unaffected by later
  updates.
- Track whether history covered the requested start, whether the source
  watermark covered the requested end, any observed gap greater than the
  continuity limit intersecting the requested interval (including
  bracketing observations), and count-cap truncation. Preserve available
  evidence when a window is incomplete. Report the first and last
  returned sample stamps by inspecting the returned sample vector.
  Completeness requires start/end coverage, nonempty observations, no
  observed gap and no capture-cap truncation. It certifies the accepted
  stream under this gap rule, not lossless raw sensor transport.
- On per-capture count overflow retain the first in-range samples up
  to the cap, mark truncation and continue to observe source readiness.
  When accepting a new event would exceed the pending-count limit, freeze
  the oldest pending candidate with reason `CapacityLimit` and admit the
  new event. Preserve available samples for that candidate and report
  capacity-related finalization. Its source decision time is the later
  of the oldest event's confirmation stamp and the latest accepted ego
  stamp, if any, or the new event confirmation stamp if that is later.
  A missing post boundary must be visible.
  This ensures continued candidate capture under a bounded resource budget.

### Explicit end of input

Each output reports a closure reason (`Ready`, `CapacityLimit` or
`EndOfInput`) and a separately calculated completeness result. Apply the
same accepted-stream coverage, nonempty, gap and truncation checks to
all three reasons. A normally ready window can be partial.

The caller invokes `finish()` after the last input from both streams. Return
every pending capture once in event acceptance order, keeping the collected
observations and original interval. Use the later of each event's confirmation
and the last accepted ego stamp for its source decision time, falling back
to confirmation if no ego observation exists. Close the instance even when
empty. Subsequent finish calls return nothing. Reject and count later ego
and event calls without modifying accepted state or frozen outputs. A new
run requires a new instance.

For the example above, a 20 Hz grid starting at zero produces these outputs.

| Last source stamp | Expected result |
| --- | --- |
| 4.40 s | Ready, complete, 88 observations including both requested endpoints |
| 3.50 s | EndOfInput, partial, 70 observations, missing end coverage, decision 3.50 s |
| 2.60 s | No confirmed BrakeEvent in the connected pipeline, so no window |

For a complete EndOfInput example use 100 ms post-context. The requested
end becomes 2.50 s. Deliver ego through 2.60 s and deliver the 2.65 s
confirmation only on the event stream. Normal readiness still waits for
the ego watermark to reach 2.65 s. Explicit finish returns all 50 in-range
samples as complete with decision time 2.65 s.

M2.4B must define an explicit replay completion signal with a way to establish
that both subscriptions have drained before finalizing. A service request
can arrive before an earlier topic publication. Normal shutdown is an
unreliable time to publish remaining evidence.

## 4. Local acceptance tests

Use GoogleTest with deterministic constructed observations and emitted
window records. Check exact interval arithmetic, sample values and validity.
Measure state counts and memory bounds over long and dense streams.
Test at least:

- The clean short braking event and exact inclusivity at both boundaries.
- Continuous history eviction by source duration and sample count so
  the history remains bounded and pre-context survives pending capture.
- Event delivery before its confirmation sample, during post-context
  collection and after the requested interval is already observed.
- Several overlapping candidates and multiple ready windows returned
  during one ego update.
- Startup with no or insufficient prehistory, delayed event after eviction,
  large source gaps inside or bracketing the interval, and pauses.
- Duplicate/backward ego input and event IDs, skipped event IDs, malformed
  event intervals, signed epochs and overflow rejection.
- Capture and pending capacity limits, independently assessed completeness,
  immutable frozen results, zero reconstruction, and fresh-instance replay.
- The same pure detector candidates used in prior synthetic experiments
  with direct ego samples, including above, below and unavailable evidence,
  to verify complete and partial context without ROS transport.
- All three end-of-input rows, complete EndOfInput with a shorter post
  context, multiple pending captures in order, repeated finish, empty
  history, empty pending set, post-finish rejection counts and wall pauses.

Acceptance requires all core tests, existing workspace tests and static
analysis to pass with no new unexplained failures. Document exact expected
outputs, boundary rules, telemetry and measured cost. The next approval,
M2.4B, will specify the ScenarioWindow wire schema, full BrakeEvent evidence
provenance, topics, QoS and ROS node mapping. M2.4C can verify installed-node
ordering, delivery loss, latency and the three-node pipeline.

## 5. Implementation and local results

All results are from 2026-12-25 with synthetic inputs. Except for the Ubuntu CI row,
they were measured on macOS arm64.

The public interface is
[`window_manager.hpp`](../../sts_ws/src/sts_window_manager_cpp/include/sts_window_manager_cpp/window_manager.hpp).
`WindowManager` has three calls: `add_sample()`, `add_event()` and `finish()`.
Each returns the windows it froze. The library does not use ROS and never reads
a clock.

### When a window counts as complete

`is_complete()` asks whether anything is known to be missing.

| Check | What must hold |
| --- | --- |
| `start_covered` | An accepted sample exists at or before the requested start, and no sample at or after it was evicted before the event arrived |
| `end_covered` | An accepted sample reached the requested end |
| `samples` | At least one sample |
| `gap_observed` | False |
| `truncated` | False |

The closure reason is left out on purpose. A window closed early by
`CapacityLimit` or `EndOfInput` can still hold everything, and a `Ready` window
can still be partial.

### Boundary rules settled during implementation

- **Gaps.** A pause longer than 250 ms counts when part of it lies inside the
  requested interval. A sample exactly on a requested boundary keeps a pause
  outside that boundary out of the window. The last evicted stamp is still used
  as the left neighbour of the oldest retained sample.
- **Rejected events.** A zero ID, a wrong time order or an overflowing interval
  counts in `invalid_events`. A repeated or older ID, or a confirmation that does
  not advance, counts in `stale_events`. Neither uses up an ID.
- **Late events.** An event whose window is already ready is returned at once.
  It takes no pending place and pushes no other window out.
- **Truncation.** `truncated_samples` counts each sample when it is lost, also
  for windows that are still open.

`telemetry()` counts accepted, rejected and lost inputs, skipped event IDs, each
closure reason, and the peak history and pending sizes.

### Evidence

| Check | Result |
| --- | --- |
| Package tests | 8 of 8 CTest entries and 65 test records with no failure, error or skip. They include 34 GoogleTests. |
| Independent comparison | [`m2_4a_verify.py`](../../tools/m2_4a_verify.py) defines the expected windows separately in Python. It agreed exactly with the C++ core on 5,000 random sequences and 24,490 windows, including every sample, flag, decision time and counter, and the call that returned each window. |
| Earlier braking candidates | The 324 earlier drives gave 239 windows, one per candidate: 194 above and 45 below the speed-drop threshold. 181 are complete. The other 58 are partial only because their drives start less than 2 s before the brake. |
| Delivery order | The windows were identical when events arrived on time, just before their ego sample, 1 s late or 3 s late. |
| Retention study | 16 synthetic stops at 20, 50 and 100 Hz. With 15 s and 2048 samples, 11 of 16 were complete at each rate. With the approved 30 s and 4096, all 16 were. The largest window held 2,777 samples. |
| Deliberate errors | 31 one-line errors were placed in copies of the core. The unit tests caught all 31. |
| Memory checks | Apple Clang address and undefined-behavior checks were clean on the 34 tests and 3,000 random sequences. |
| Workspace | Six packages built. 290 test records, no failure or error, five known cppcheck skips. |
| Ubuntu CI | [Run 51833314556](https://github.com/hariharan-c1/signals-to-semantics-ros2/actions/runs/51833314556) on Ubuntu 24.04: six packages, 290 test records, no failure or error, 5 known skips. It includes the unit tests and the Python comparison. |

### Measured cost

One million samples at 100 Hz source time ran three times in an optimized build
on the Apple M1 Pro. The average was 60 to 79 ns per sample including the timer,
and the slowest single call took 10 to 39 µs. The history peaked at 3,001 samples
of 48 bytes. A full history and 16 full captures would need about 3.3 MB. The
normal workspace build is not optimized and needed about 0.47 µs per sample.

### Limits and questions for M2.4B

The [M2.4B contract](M2_4B_LESSON.md) answers the last two points. It also amends the rule for old
events: only a confirmation time that does not advance makes an event stale. A repeated or
older ID with a later confirmation means that the detector restarted.

- A brake longer than about 27 s loses part of its approach, because 30 s of
  retention must hold the pre-context, the event and the confirmation delay. The
  window is then marked partial.
- One instance serves one detector run. A restarted detector counts its event IDs
  from one again, and a window manager that kept running would reject them as
  stale. The ROS node needs a rule for this.
- The ROS node also needs the end-of-replay signal described in section 3.

### Reproduction

```bash
cd sts_ws
pixi run --locked colcon build --packages-select sts_interfaces sts_ego_state_cpp sts_event_detector_cpp sts_window_manager_cpp
pixi run --locked bash -c 'source install/setup.bash; AMENT_CPPCHECK_ALLOW_SLOW_VERSIONS=1 colcon test --packages-select sts_window_manager_cpp --return-code-on-test-failure'
cd ..
python3 -B tools/m2_4a_verify.py
```
