# M2.4A — Rolling ego history and causal scenario capture

**Status:** Proposed local core contract for product owner review.

The [M2.3D verification report](M2_3D_ROS_ACCEPTANCE.md) established the
braking detector's source confirmation behavior and observed delivery
limits. [Architecture V2, section 14](../DESIGN_SESSION_0_V2.md) requires
configurable pre-event, event and post-event history. The
[V3 amendment](../DESIGN_SESSION_1_V3.md) prioritizes an online MVP with
deterministic evidence and physical ranking. The first core will capture
ego observations. Actor, risk and ranking streams enter in later milestones.

## 1. Why continuously retain history?

The detector confirms a short braking candidate at source time 2.65 s.
Its recorded start is 2.05 s and end is 2.40 s. A consumer that begins
recording only when it receives the event has already missed the event.
Keep a bounded history before any candidate arrives.

With proposed development context lengths of 2 s on both sides, the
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
times. A long pause leaves unfinished windows pending. The proposed explicit
`finish()` operation declares the end of both input streams.

The core must produce the same selected stamped observations given
equivalent deliveries and sufficient retained history. Delays that cause
retention or capacity loss can instead produce explicit partial windows.

## 3. Proposed local C++ core

Create the approved `sts_window_manager_cpp` package when M2.4A is approved.
Its first deliverable is an independent C++17 library and tests. The
core accepts a validated ego observation with integer source nanoseconds,
signed longitudinal m/s, and optional acceleration and jerk in SI units.
Preserve derivative validity and values. The pure temporal trigger is
the detector's local event ID, start, end and confirmation times. Weak
and unavailable evidence candidates have the same capture rights as
above-threshold candidates.

Proposed explicit development configuration:

| Parameter | Value | Purpose |
| --- | ---: | --- |
| Pre-context | 2 s | Retain approach context |
| Post-context | 2 s | Retain reaction and recovery context |
| Rolling retention | 15 s | Retain history before event confirmation and delivery |
| Maximum continuity gap | 250 ms | Match the current ego and detector development gap |
| Maximum rolling observations | 2048 | Bound memory even under high source rate |
| Maximum samples per capture | 2048 | Bound long and dense event windows |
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
