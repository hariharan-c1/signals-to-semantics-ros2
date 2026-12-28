# M2.4C — Order, loss and delay through all three nodes

**Status:** Approved for local implementation. See the [acceptance report](M2_4C_ACCEPTANCE.md) for the measured results and outstanding Ubuntu checks.

M2.2 to M2.4B tested each node, mostly with one sample at a time. M2.4C tests the whole
chain at real speed. It is the last step before v0.2 can be accepted.

All measurements below come from a throwaway script outside the repository. It drove the
installed nodes on macOS arm64 on 2026-12-27 with synthetic input and UDP only. They
helped to choose the proposal. They are not acceptance evidence.

## Decisions at a glance

| Question | Proposal | Main alternative |
| --- | --- | --- |
| How fast must a window arrive? | At 20 Hz: 95 % within 100 ms and all within 250 ms after its closing sample is sent, as in M2.3D | A tighter limit based on the trial |
| What about lost samples? | The ego and detector nodes also warn with the number lost. Log only. | Measure loss in tests, but leave it silent in use |
| Do the queues change? | No. Review the odometry queue at M4 with the real source. | A longer odometry queue now |
| When is v0.2 accepted? | When the checks in section 6 pass on macOS and the automatic tests pass on Ubuntu | Accept now and measure later |

## 1. The chain and its weak link

```text
/vehicle/odometry --(1)--> ego_state --(2)--> event_detector --(3)--> window_manager
                               |                                          ^
                               +-------------------(4)--------------------+
```

| Link | Delivery | Queue | Who reports a loss today? |
| --- | --- | ---: | --- |
| 1 Odometry to ego | Best Effort | 5 | **Nobody** |
| 2 Ego to detector | Reliable | 10 | **Nobody** |
| 3 Events to window | Reliable | 10 | Window node, from skipped event IDs |
| 4 Ego to window | Reliable | 100 | Window node, from sequence numbers |

Reliable does not mean lossless. When a reader's queue is full, older messages are
replaced.

## 2. Order

A braking event and the ego sample that confirms it travel on different links, so either
can reach the window node first. M2.4A already gives the same finished window in both
cases. In the 14 trial runs all windows arrived in order and without a missing number.
M2.4C checks this for the whole chain by comparing every window with the pure cores.

## 3. Delay

Two different times must stay apart:

- **Waiting that we chose.** A window needs 2 s of data after the brake. No faster
  computer shortens this.
- **Delay of the system.** The time from sending the closing odometry sample until a
  consumer has the window. This is what the limit covers.

Three trial runs at 20 Hz, each with three brakes, lost nothing:

| Delay after the closing sample | Median | Maximum |
| --- | ---: | ---: |
| Braking event | 13.4 ms | 34.1 ms |
| Scenario window | 17.2 ms | 23.0 ms |

The proposed limits are far above these values on purpose. They must hold on a normal
laptop and still catch a real fault. They are development limits, not a real-time promise.

With nine windows the 95 % value is simply the slowest one. The acceptance therefore uses
seven runs with 21 windows.

## 4. Loss

| Trial | Samples sent | Reached ego | Reached detector | Reached window node | Windows |
| --- | ---: | ---: | ---: | ---: | --- |
| 20 Hz, three runs | 783 | 783 | 783 | 783 | 9 of 9 complete, no sample missing |
| 50 Hz, first run | 651 | **624** | 624 | 624 | One marked complete with 238 of 243 samples |
| 50 Hz, two more runs | 1,302 | 1,302 | 1,302 | 1,302 | No sample missing |
| 100 Hz | 1,301 | 1,301 | 1,301 | 1,301 | No sample missing |
| 500 Hz in bursts | 6,501 | **3,073** | 2,751 | 3,073 | All three marked complete with about half of their samples |

"Reached ego" counts samples that at least one later receiver saw. The first
50 Hz run lost its 27 samples in six short groups within 1.4 s. The cause was not found.

Pausing one node for a moment during the first brake showed where samples disappear.
These runs and the two later 50 Hz runs were done two at a time:

| Paused node | Lost | Effect |
| --- | --- | --- |
| Ego, 0.4 s at 20 Hz | 4 at link 1 | Window marked complete with 90 of 94 samples |
| Ego, 0.1 s at 100 Hz | 5 at link 1 | Window marked complete with 460 of 465 samples |
| Ego, 1 s at 20 Hz | 7 at link 1 | Two windows marked complete with 3 and 7 samples missing |
| Detector, 1 s at 20 Hz | 3 at link 2 | Window has all samples, but the detector judged the brake without 3 of them |
| Detector, 1 s at 100 Hz | 63 at link 2 | The same, with 63 |
| Window node, 1 s at 20 Hz | None | None |

**No node logged any of these losses.** The window node counts correctly, but it can only
see link 4. `complete` also keeps its approved meaning: no pause above 250 ms.

### Proposed change: say it when a sample is lost

`ego_state` and `event_detector` get the check that the window node already has. DDS
numbers the messages of each publisher, so a jump gives the number lost:

```text
Lost 4 odometry samples in transport
Lost 3 ego states in transport
```

- It only writes a warning. Results, messages, topics and QoS stay the same.
- It also works for Best Effort. A trial receiver missed 780 of 1,000 samples and the
  numbers gave exactly 780.
- It cannot see a loss before the first or after the last message that arrives. With a
  middleware without such numbers the check is skipped.

About ten lines per node. This touches two finished nodes, so it needs your approval.

**Not proposed now.** A lost-sample count inside `ScenarioWindow` would let a consumer see
the loss without reading logs. That changes the message and fits version 2 in M5.

### Why the queues stay

At 20 Hz five odometry messages cover 250 ms, the same as the gap rule. A longer queue
would help a paused ego node, but the right size depends on the real source and its rate.
M4 adds launch files and recordings, so it is the better place to decide.

## 5. What will be built

| Place | Change |
| --- | --- |
| `sts_ego_state_cpp`, `sts_event_detector_cpp` | The loss warning, with a test that forces a loss and compares the number |
| `sts_window_manager_cpp/test` | Automatic tests of the whole chain, and a measuring script for the limits |
| Documents | Results, the v0.2 acceptance record and the handoff table |

No new package, message, topic or parameter. Ubuntu CI runs the automatic tests but not
the time limits, because shared CI computers have unpredictable speed.

## 6. Tests and acceptance

The limits are fixed before the measurement. A missed limit is reported and explained,
not changed or repeated until it passes.

**Automatic, on macOS and Ubuntu**

1. A drive with three brakes gives the same events and windows as the pure cores, in every
   field.
2. The same drive with uneven arrival, including pauses above 250 ms, gives the same
   result, because only source time counts.
3. A replay that stops early uses `finish` as agreed in M2.4B: wait until no new event has
   arrived for 1 s, then ask until both sides agree. The last window is delivered.
4. A forced loss at links 1, 2 and 4 is reported with the exact number, and the windows
   match the cores fed with the samples that arrived.
5. All earlier tests pass without new skips.

**Measured on this Mac**

| Measurement | Must hold |
| --- | --- |
| Seven fresh runs at 20 Hz, 21 windows | Every sample reaches all three nodes. Every window matches the cores. 95 % within 100 ms, all within 250 ms. No unexpected warning. |
| One run of 10 minutes at 20 Hz | Every window matches the cores fed with the samples that arrived. Every loss is reported exactly. Memory use at start and end is recorded. |
| One run each at 50, 100 and 500 Hz | Every loss between two received messages is reported exactly. Everything else is recorded without a limit. |

## 7. Accepting v0.2

v0.2 covers ego state, acceleration and jerk, event detection and rolling history. When
section 6 passes, M2.4C adds an acceptance record to the
[M2 task](../tasks/M2_STREAMING_VEHICLE_CORE.md) for you to confirm.

It will name what v0.2 does **not** show: real vehicle data, calibrated thresholds, other
vehicles, recordings, the default transport and real-time guarantees.

Merging the branch into `main` is a separate step with its own approval. v0.1 was merged
through a pull request, and I recommend the same. An independent review of M2.4A to M2.4C
should come first. It suits Codex, because Claude Code wrote them.

## Self-check

1. A window is marked complete, but four samples are missing. How is that possible?
2. Why does Reliable delivery not prevent every loss?
3. The brake ends at 2.40 s and the window arrives 2.02 s later. How much of that is a
   delay of the system?

**Answers.** The samples were lost close together, so no pause was longer than 250 ms. A
full reader queue replaces older messages. About 20 ms, because the other 2 s are the
data we chose to wait for.
