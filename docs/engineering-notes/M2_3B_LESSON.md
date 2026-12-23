# M2.3B lab — Follow one brake through C++ and ROS 2

Start with the clean, regular short drive from the
[velocity experiment](M2_3A_VELOCITY_REDUCTION.md). The car travels at
15 m/s, decelerates at 3 m/s² from 2.00 to 2.30 s, then holds 14.1 m/s.
Only the evaluator knows those labels. The detector receives one measurement
at a time. All times below are source times. The numbers describe the
baseline, before any experimental changes to estimated boundaries.

## 1. Circular buffers and std::deque

A queue stores observations in arrival order. Imagine a four-slot circular
buffer with its next write at slot 0. Each write advances the index modulo
four. A slot number identifies a location. Its timestamp identifies the
observation currently there.

| Just written | Slot 0 | Slot 1 | Slot 2 | Slot 3 | Oldest remaining |
| --- | --- | --- | --- | --- | --- |
| 2.00 s | 2.00 | — | — | — | 2.00 |
| 2.15 s | 2.00 | 2.05 | 2.10 | 2.15 | 2.00 |
| 2.20 s | **2.20** | 2.05 | 2.10 | 2.15 | 2.05 |

The order in memory now differs from chronological order. With capacity
`N`, a full buffer and `next` pointing to the next write, the oldest
item is at `next`. The item after it is at `(next + 1) % N`.
Before the buffer fills, track the number of valid slots too.

A C++ double-ended queue offers the same basic operations with less index
bookkeeping. This small alternative keeps the four most recent measurements.

```cpp
std::deque<double> recent;
for (double speed : {15.0, 14.85, 14.70, 14.55, 14.40}) {
  if (recent.size() == 4) {
    recent.pop_front();
  }
  recent.push_back(speed);
}
// recent.front() is 14.85. recent.back() is 14.40.
```

The deque manages its own storage and may allocate as it changes. A fixed
array ring lets us bound storage up front. Neither four-slot example is an
adequate specification for a 200 ms time window at variable sampling rates.

The local implementation uses a `std::deque<Reading>` capped at 256 entries
and a fixed temporary array for sorting the median. See `remember()` and
`median()` in the implementation. The ring above is a teaching comparison.
The deque limits stored observations but may allocate memory, so this design
does not establish a hard real-time bound.

## 2. Memory management for continuous streams

At 20 Hz, eight hours means 576,000 measurements. Even just one timestamp
and one double per measurement would occupy 9,216,000 bytes at 16 bytes
per pair, before container overhead. Running twice as long doubles that
cost if you append forever.

Separate the data by the question each piece answers.

- **What changed since the last sample?** Save the previous filtered
  velocity, acceleration and source time.
- **How fast was the car before the event?** Save the median from
  [start − 200 ms, start) before those samples expire.
- **How severe did braking get?** Update the minima as the run progresses.
- **Did the car slow down overall?** Collect post-event observations in
  (end, end + 200 ms]. If braking resumes during the merge wait, that
  provisional end no longer describes the event.

A time limit alone cannot bound the number of observations if an input
bursts. A count limit alone cannot guarantee a time span. A robust detector
specifies both, records overflow and makes incomplete evidence visible.
Memory for reconstructing an entire driving scene belongs to M2.4.

## 3. C++ classes and object lifetime

Think of a detector as a class with a public operation for one measurement
and private members representing its memory. An object is one instance of
that class. Two cars or independent replays need separate state.

The [existing ego node](../../sts_ws/src/sts_ego_state_cpp/src/ego_state_node.cpp)
demonstrates the ownership pattern. Find where the estimator is constructed
and where the callback invokes it. If the callback constructed a fresh
estimator each time, every measurement would be a warm-up sample.

Automatic members live as long as their owning object. A local variable
in a callback usually lives until the callback returns. C++ destructors
release owned resources at the end of their lifetime. This pattern is
called RAII, resource acquisition is initialization. A reference to a
slot does not preserve the old value after that slot is reused. Copy the
small piece of evidence that must survive.

One detector needs one ordered stream of calls. A future executor must
serialize updates to each instance or otherwise synchronize them. Owning
an object does not by itself make concurrent writes safe.

## 4. A finite-state machine you can trace by hand

The filter is a time-aware exponential moving average. It gives the new
sample weight `1 − exp(−dt / 0.15)` for dt in seconds. At 50 ms the weight
is about 0.2835. When velocity first falls from 15 to 14.85, the filtered
velocity becomes 14.9575. Subtract the previous filtered value and divide
by 0.05 s to obtain approximately −0.8504 m/s². Its change from zero gives
about −17.008 m/s³ of jerk. This is enough for a hint.

| Time (s) | Filtered acceleration (m/s²) | What the baseline can infer |
| ---: | ---: | --- |
| 2.05 | −0.8504 | Jerk hints at onset. It cannot sustain a run. |
| 2.10 | −1.4597 | Acceleration crosses the threshold. Start a tentative run. |
| 2.15 | −1.8964 | Only 50 ms have elapsed since the first qualifying acceleration. |
| 2.20 | −2.2092 | The 100 ms requirement is met. Record 2.05 as the start. |
| 2.40 | −1.3318 | First unflagged sample. Save a provisional end. |
| 2.60 | −0.3511 | Exactly 200 ms after the end. Braking may still resume. |
| 2.65 | −0.2515 | Close the run and evaluate the current sample again for a new run. |

The pre-event median is 15.0 m/s and the post-event median is 14.1 m/s.
Their difference is 0.90 m/s. The filtered values at the boundaries
give only 0.689 m/s. That distinction explains why we keep the medians.

Try changing one assumption. If the sample at 2.60 s showed qualifying
deceleration, the state would return to RUN and keep the original start.
If the stream simply stopped at 2.60 s, the candidate would remain pending.
Advancing a wall clock supplies no new measurement.

## 5. The algorithm and the ROS middleware

The ROS node will handle message types, frame checks, subscriptions, QoS,
logging and publication. The C++ core handles physical units, filter state,
timing and evidence. You can run the same algorithm inside a GoogleTest
executable or eventually from a ROS callback.

The [EgoState contract](../ROS_INTERFACE_SPEC.md#egostate-v1-approved-contract)
sets the meaning of signed velocity along the vehicle's X axis in
`base_link`. Its raw derivatives remain available to other consumers.
The detector derives its own signals after smoothing velocity. Invalid
transport placeholders must never silently become real observations.

## 6. Source timestamps and event identity

Start at 2.05 s, end at 2.40 s, confirm at 2.65 s. The reported duration is
350 ms. The wait after the detected end is 250 ms. The delay after the
physical end is 350 ms. CPU time spent processing the closing sample is
another measurement entirely. Playing a recording at twice the speed
should preserve the source-time results for the same delivered inputs.

Integer nanoseconds let a test distinguish 200,000,000 ns from 200,000,001 ns.
Use ordered differences to avoid losing tiny intervals at large epochs.
An event number identifies one candidate within a run. When storing
multiple replays later, keep a run or recording identifier with that number.
An event is a hypothesis about the vehicle's motion. Its ID says nothing
about which actor, if any, caused it.

## 7. A GoogleTest you can reason about

The [public header](../../sts_ws/src/sts_event_detector_cpp/include/sts_event_detector_cpp/braking_detector.hpp)
gives each call an optional result. A test can prove absence before
confirmation as well as presence at confirmation. This example uses the
[test configuration](../../sts_ws/src/sts_event_detector_cpp/test/development_config.hpp)
and shows a standalone GoogleTest body for the clean short drive.

```cpp
#include <algorithm>
#include "gtest/gtest.h"
#include "development_config.hpp"

TEST(BrakeLesson, WaitsThroughTheInclusiveMergeBoundary)
{
  using namespace sts_event_detector_cpp;
  BrakingDetector detector(kDevelopment);
  for (int i = 0; i <= 52; ++i) {
    const double velocity = 15.0 - 0.15 * std::clamp(i - 40, 0, 6);
    EXPECT_FALSE(detector.update(i * 50000000LL, velocity)) << i;
  }
  ASSERT_EQ(detector.phase(), Phase::Pending);
  const auto event = detector.update(2650000000LL, 14.10);
  ASSERT_TRUE(event.has_value());
  EXPECT_EQ(event->id, 1u);
  EXPECT_EQ(event->start.stamp_ns, 2050000000LL);
  EXPECT_EQ(event->end.stamp_ns, 2400000000LL);
  EXPECT_EQ(event->confirmed_ns, 2650000000LL);
  ASSERT_TRUE(event->drop_mps.has_value());
  EXPECT_NEAR(*event->drop_mps, 0.90, 1e-9);
}
```

An `ASSERT_*` failure stops this test body. Check presence before dereferencing
an optional. An `EXPECT_*` failure lets the test continue to expose other
failures. Compare timestamps exactly and allow a small absolute tolerance
on floating-point calculations. The `LL` suffix keeps the multiplication
in a type wide enough for these nanosecond timestamps.

Change the final timestamp to 2,600,000,000 ns in your head. The last call
would repeat a timestamp. The detector should ignore the sample. This is a
different test from sending a new sample just 1 ns past the merge boundary.

## 8. Read a ROS 2 C++ package in dependency order

Start at [sts_event_detector_cpp](../../sts_ws/src/sts_event_detector_cpp).

| File | Question to ask |
| --- | --- |
| [package.xml](../../sts_ws/src/sts_event_detector_cpp/package.xml) | What does the package require to build and test? |
| [CMakeLists.txt](../../sts_ws/src/sts_event_detector_cpp/CMakeLists.txt) | Which library gets installed? Which targets exist only while testing? |
| [braking_detector.hpp](../../sts_ws/src/sts_event_detector_cpp/include/sts_event_detector_cpp/braking_detector.hpp) | What must a caller supply? What state survives the call? |
| [braking_detector.cpp](../../sts_ws/src/sts_event_detector_cpp/src/braking_detector.cpp) | Where are observations rejected, history trimmed and decisions made? |
| [test_braking_detector.cpp](../../sts_ws/src/sts_event_detector_cpp/test/test_braking_detector.cpp) | What happens one nanosecond either side of each threshold? |

The manifest lets ROS tooling discover the package and its dependencies.
Colcon coordinates package builds. CMake compiles and links the library.
The ament macros register tests and export the installed target. A future
node can link that target instead of copying detector logic.

Run these commands from the repository root.

```bash
cd sts_ws
pixi run --locked colcon build --packages-select sts_event_detector_cpp --cmake-args -DCMAKE_BUILD_TYPE=Release
env AMENT_CPPCHECK_ALLOW_SLOW_VERSIONS=1 pixi run --locked colcon test --packages-select sts_event_detector_cpp --return-code-on-test-failure
pixi run --locked colcon test-result --test-result-base build/sts_event_detector_cpp --verbose
```

The test program is a local executable. It can exercise the algorithm
without spinning a node. Checking delivery, QoS, frame handling and
serialization across processes will require separate ROS integration tests.

## Self-check

1. At 2.20 s the four-slot example has already lost 2.00 s. How could a
   long event still report its pre-event velocity?
2. A new measurement arrives 251 ms after the preceding one during an
   active brake. Can we treat the missing interval as continuous braking?
3. If all positive drives overlap a candidate, why might recall be below
   100%?

**Answers.** Save the pre-event median when the onset is proposed. A gap
above 250 ms interrupts continuity, so the active run is discarded and
counted. A candidate may touch the physical interval yet cover it poorly.
Event scoring requires a one-to-one match with intersection over union of
at least 0.5. One overlong candidate spanning two brakes can match at most
one of them.

## Independent review protocol

The [development evaluation](M2_3B_BRAKING_CANDIDATES.md) fixes the main
experiment. For a separate sampling-rate check, hold all C++ parameters
fixed and compare the reported interval with moving both estimates 100 ms
earlier. Never change confirmation or the candidate selection. Score a
match at temporal IoU ≥ 0.5. Report coverage, matches and unwanted detections.

For each fixed source rate of 10, 20 and 50 Hz, start at 15 m/s and integrate
one constant acceleration episode beginning at 1.777 s, holding speed
elsewhere. Use a short brake (−3 m/s² for 300 ms), sustained brake (−3 m/s²
for 1 s), mild control (−0.65 m/s² for 2 s) and cruise. Use samples from
0 through 6 s inclusive. For each rate and profile, run one clean drive
and 20 with independent per-sample uniform ±0.08 m/s velocity errors. Use
Python Random seeds `91000 + 1000 * rate_index + 100 * profile_index + n`
with zero-based indices in the order above and n = 1 through 20. This adds
252 synthetic trials. Do not select settings on these results.

### Results of the separate sampling-rate check

| Rate | Short matches, original | Short matches, 100 ms earlier | Sustained matches, either | Cruise and mild detections |
| --- | ---: | ---: | ---: | ---: |
| 10 Hz | 3/21 | 21/21 | 21/21 | 0/42 |
| 20 Hz | 16/21 | 21/21 | 21/21 | 0/42 |
| 50 Hz | 13/21 | 21/21 | 21/21 | 0/42 |

Every positive drive overlapped a candidate, even before shifting. The
shift recovered all 31 poorly timed matches in this narrow exercise. It
cannot recover a run that ended before qualifying. A fixed time shift can
also place an estimate between samples. Preserve the observed boundaries
and the samples used for medians when evaluating such corrections.

### Independent C++ review

I compiled a temporary consumer of the public detector API. I compared
the 144 original and 180 fresh synthetic drives plus 100 multi-event
stress streams with the M2.3A Python detector and independently computed
extrema and medians. The stress streams used large epoch timestamps,
irregular steps, gaps at 250 ms and at 250 ms + 1 ns, and noisy velocity.
All 958 candidates across 93,985 observations agreed. I checked IDs and
timestamps exactly, missing values explicitly and finite values within
1e−9. The 252 sampling-rate trials added 40,572 samples and 126 candidates
with no discrepancies.

The Pixi combined sanitizer executable stalled during startup, including
on a single measurement. The Pixi undefined-behavior check passed. A
separate Apple Clang build with AddressSanitizer and UndefinedBehaviorSanitizer
completed all 676 streams without a diagnostic. These instrumented
runs check the executed paths only. The GoogleTest example above was
compiled and run directly against the local C++ core.

The four earlier packages also passed a local regression run, including
the 32 estimator cases, 24 ego node integration cases and the cross-language
exchange. The initial runs needed a writable ROS log directory and local
DDS communication outside the restricted sandbox. Neither required
changing those packages. Five existing cppcheck entries were skipped by
their normal tool configuration. The Python launch fixture emitted a
non-failing event-loop warning.
