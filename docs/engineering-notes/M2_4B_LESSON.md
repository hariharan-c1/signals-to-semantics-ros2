# M2.4B — Scenario window message and ROS node

**Status:** Proposed on 2026-12-25 and approved completely by the product owner on
2026-12-27. Implemented and verified on macOS and Ubuntu 24.04 CI on the same day.
Section 10 holds the results.

The [M2.4A core](M2_4A_LESSON.md) freezes braking windows but has no ROS node. This
lesson proposes the message, topics, QoS and node that connect it to ROS 2. It settles
the three points that M2.4A left open: what the message contains, what happens when the
detector restarts, and how a replay announces its end.

All measurements below come from a throwaway prototype outside the repository. It ran on
macOS arm64 on 2026-12-25 with synthetic inputs, the M2.4A core and, unless stated
otherwise, UDP only.

## Decisions at a glance

| Question | Proposal | Main alternative |
| --- | --- | --- |
| What is in the message? | The event, the ego samples and the completeness result. Other vehicles, risk and ranking follow as v2 in M5. | Reserve empty fields now |
| What if the detector restarts? | A later confirmation time makes an event new, even when its ID starts at 1 again. | Restart the window node too |
| How does a replay end? | A service request that names the last sample and the last event. | A plain "finish now" request |
| Which queues? | 100 for ego samples and 16 for windows. The last 16 windows stay available to late consumers. | The usual 10, without late delivery |

## 1. What this step adds

```text
/sts/ego/state ----+----> event_detector ----> /sts/events/braking ----+
                   |                                                   |
                   |                                                   v
                   +----------------------------------------> window_manager ----> /sts/scenario/window
                                                                       ^
                                                      /window_manager/finish (service)
```

The node is thin, like the detector node. It checks each input, calls the core once and
publishes what the core returns. All timing stays in source time.

For the M2.4A worked example a consumer receives one message: window 1 for event 1,
requested 0.05 to 4.40 s, closed at source time 4.40 s, `CLOSURE_READY`, complete, with
88 ego samples. The prototype produced exactly this.

## 2. Proposed message: `ScenarioWindow v1`

Topic: `/sts/scenario/window`. Type: `sts_interfaces/msg/ScenarioWindow`.

```text
uint8 CLOSURE_READY=0
uint8 CLOSURE_CAPACITY_LIMIT=1
uint8 CLOSURE_END_OF_INPUT=2

std_msgs/Header header
uint64 window_id
BrakeEvent event
builtin_interfaces/Time requested_start_time
builtin_interfaces/Time requested_end_time
uint8 closure
bool complete
bool start_covered
bool end_covered
bool gap_observed
bool truncated
int64 max_input_gap_ns
EgoState[] ego_states
```

| Field | Meaning |
| --- | --- |
| `header.stamp` | Source time at which the window could be closed. It is not the time of publication. |
| `header.frame_id` | `base_link`. All speeds are along ego X in SI units. |
| `window_id` | Starts at one per node run and advances by one for each published window. |
| `event` | The received `BrakeEvent`, unchanged, with its evidence and validity flags. |
| `requested_start_time`, `requested_end_time` | Event start minus pre-context, and event end plus post-context. Both limits belong to the interval. |
| `closure` | Why the window closed. It says nothing about missing data. |
| `complete` | True when start and end are covered, at least one sample exists, no gap was observed and nothing was truncated. |
| `start_covered`, `end_covered`, `gap_observed`, `truncated` | The separate reasons, as defined in [M2.4A](M2_4A_LESSON.md#when-a-window-counts-as-complete). |
| `max_input_gap_ns` | The longest pause between samples that still counts as continuous. |
| `ego_states` | The accepted samples of the interval in time order with their original stamps. Nothing is interpolated. |

`window_id` repeats when this node restarts. As agreed for `BrakeEvent`, storage adds
the identity of the recording later (M7).

### Why the samples are `EgoState` messages

| Samples | `EgoState[]` size | Decoding in Python | Separate number arrays | Decoding in Python |
| ---: | ---: | ---: | ---: | ---: |
| 88 (worked example) | 5.2 kB | 1 ms | 3.3 kB | 0.03 ms |
| 2,777 (largest in the M2.4A study) | 156 kB | 14 ms | 95 kB | 0.07 ms |
| 4,096 (limit) | 230 kB | 20 ms | 140 kB | 0.08 ms |

`EgoState` already has approved units and validity flags, so a consumer reads a window
sample exactly like a live one. Separate arrays are smaller and faster but would define
the same data a second time. A window appears once per brake and is decoded outside the
physical path, so the simpler contract is worth 1 ms, or 20 ms at the limit.

Size is not a delivery problem. All 540 test messages arrived, over UDP only and over the
default transport, typically within 5 ms.

### Other vehicles, risk and ranking come as v2

V3 places the ranking inside the frozen window, so M5 will extend this message. The actor
type is designed in M3, and risk and ranking in M5. Fields added today would be guesses.
M5 can then also decide whether something other than a brake may start a window.

Changing a message has a trap. The prototype exchanged two versions that differ by one
field at the end:

| Sender | Receiver | Messages received |
| --- | --- | --- |
| Same version | Same version | 5 of 5 |
| New | Old | 5 of 5, new field ignored |
| Old | New | **0 of 5, without any error** |

Therefore rebuild the whole workspace after a message change and never mix old and new
nodes. Record the source topics rather than the windows, because windows can be computed
again.

## 3. A restarted detector

A restarted detector numbers its events from one again, and the core rejects such an ID
as old. The prototype ran the real ego and detector nodes through three brakes. The
detector was killed after the second one and started again.

| | Brake 1 | Brake 2 | Brake 3, after the restart |
| --- | --- | --- | --- |
| Core as it is | Complete | Complete | **Rejected, no window** |
| Proposed rule | Complete | Complete | Complete |

**Proposed rule, an amendment to M2.4A.** The confirmation time alone decides whether an
event is new.

- If it does not advance, the event is a duplicate or old and is rejected, as today.
- If it advances but the ID does not, the detector has restarted. Accept the event, count
  a detector restart and log a warning.

History and open windows stay, because the ego stream did not restart. Window 2 was still
open when the detector was killed, and it completed normally.

The change is about four lines in the core. On a scratch copy the changed core agreed
exactly with a changed Python definition on the 5,000 random sequences, which contain
3,933 such restarts. Of the 34 unit tests, 33 pass unchanged. `EventIdentityRules` checks
the old rule and must be updated.

Event IDs can now repeat within one run of this node. That is why each window has its own
`window_id`. It counts without gaps, so a consumer can also notice a missing window.

A replay that starts again from the beginning is a different case. The ego node already
rejects older stamps, so no sample reaches the later nodes. Restart all nodes for each
replay. The M4 launch file can do this.

Alternatives considered: restarting the window node as well would lose its history and
open windows. A run ID inside `BrakeEvent` would change an approved message.

## 4. The end of a replay

A live stream needs no end signal, because each window closes when the ego stream passes
its end. A scenario should therefore keep running for more than 2 s after its last brake
ends. 3 s leaves a margin. The signal is for recordings that stop earlier, and for tests
that must know when everything has arrived.

A service request can overtake messages that still wait in a queue. The prototype sent the
worked example as fast as possible and then asked the node to finish at once, 100 times
for each kind of request.

| Request | Complete windows |
| --- | --- |
| Plain "finish now" | 6 of 100 |
| Names the last sample and the last event | 100 of 100, after one or two requests |

**Proposed service:** `/window_manager/finish`, type `sts_interfaces/srv/FinishInput`.

```text
builtin_interfaces/Time last_ego_stamp
uint64 last_event_id
---
bool finished
builtin_interfaces/Time last_ego_stamp
uint64 last_event_id
uint64 last_window_id
```

- The node finishes only when both request values equal the last ego stamp and the last
  event ID that it accepted. Zero stands for "no event". It then publishes every open
  window with `CLOSURE_END_OF_INPUT`.
- Otherwise it changes nothing and reports its own values. The caller asks again until
  both sides agree. If they never agree, a message was lost. The caller can accept that
  by sending the reported values back.
- It never finishes before the first ego sample, so an early request cannot close a new
  node. On a running stream a request with old values has no effect.
- `last_window_id` tells the caller how many windows to expect.
- After finishing, later input is rejected with a warning and a repeated request gets the
  same answer. A new run needs a new node.

**What this cannot prove.** The detector may still be working on the last samples. The
caller must wait until no new braking event has arrived for 1 s after the last sample.
The delays measured so far stayed below 40 ms at 20 Hz and reached 297 ms in a 500 Hz
burst. An event that still comes too late is rejected with a warning, so the replay can
be repeated.

Alternatives considered: a wall-clock timeout would close windows during a paused replay,
which M2.4A rules out. Publishing at shutdown is unreliable, because consumers often stop
at the same moment. Stopping the node without this request discards its open windows and
logs their number.

## 5. Proposed QoS

| Endpoint | Reliability | History | Depth | Durability |
| --- | --- | --- | ---: | --- |
| `/sts/ego/state` subscription | Reliable | Keep Last | 100 | Volatile |
| `/sts/events/braking` subscription | Reliable | Keep Last | 10 | Volatile |
| `/sts/scenario/window` publication | Reliable | Keep Last | 16 | Transient Local |

The existing publishers do not change.

**100 ego samples.** This node must keep every sample, and a short pause of the computer
overfills a queue of 10. The prototype node was paused during the post-context.

| Ego rate and pause | Windows that lost samples, queue 10 | Queue 100 |
| --- | --- | --- |
| 20 Hz, 0.65 s | 5 of 10 | 0 of 5 |
| 100 Hz, 1.0 s | 10 of 10 | 0 of 10 |

Ten of these 15 damaged windows were still marked complete, because each loss was shorter
than the 250 ms gap rule. The longer queue removes the cause for pauses of up to 5 s at
20 Hz or 1 s at 100 Hz.

The node also compares the sequence numbers that Fast DDS gives to the messages of one
publisher, and logs a warning with the number of lost samples. In the prototype this
matched the missing samples exactly, 359 of 359. With a middleware that has no such
numbers the check is skipped. `complete` keeps its M2.4A meaning: no pause above the
limit. It does not promise that no sample was lost. The stamps show the real spacing.

**16 windows.** `finish` can publish all 16 pending windows at once. A busy consumer with
a queue of 10 received only the last 10. With 16 it received all. Consumers of this topic
must use 16 as well, and the node refuses a `max_pending_windows` above 16.

**Transient Local.** The publisher keeps its last 16 windows for consumers that start
later, at most about 3.7 MB. A late Transient Local consumer received all 16, and a late
Volatile consumer received none, so each consumer can choose. One that starts paid work,
such as the later cloud reasoning, must not repeat it for old windows. It can use
Volatile or remember which windows it has handled.

## 6. Node behavior

- **Names:** executable `window_manager_node`, node `window_manager`, in the existing
  package `sts_window_manager_cpp`.
- **Ego input:** requires `base_link`, a well-formed stamp, a valid finite velocity and
  finite valid derivatives.
- **Event input:** requires `base_link`, well-formed stamps and a requested interval that
  fits into ROS time, whose seconds are 32-bit. Every `drop_evidence` class is captured
  in the same way (ADR-010).
- **Rejected input** changes nothing and is logged as a warning with its reason.
- **Each published window** is logged as one line with its ID, event, closure,
  completeness and sample count.
- **One thread** runs all callbacks one after another, so the core needs no locks.
- **Parameters** are required, read-only and have no defaults, as in the detector. The
  node exits with an error when one is missing or invalid.

| Parameter | Type | Development value |
| --- | --- | ---: |
| `pre_context_s` | double | 2.0 |
| `post_context_s` | double | 2.0 |
| `retention_s` | double | 30.0 |
| `max_input_gap_s` | double | 0.25 |
| `max_history_samples` | integer | 4096 |
| `max_window_samples` | integer | 4096 |
| `max_pending_windows` | integer | 16 |

## 7. Scope of the change

| Place | Change |
| --- | --- |
| `docs/ROS_INTERFACE_SPEC.md`, `docs/QOS.md` | Record the approved contract before coding |
| `sts_interfaces` | Add `ScenarioWindow.msg` and `FinishInput.srv` |
| `sts_window_manager_cpp` | Node, `config/development.yaml`, restart rule in the core, tests |
| `tools/m2_4a_verify.py` | Restart rule in the Python definition |
| CI workflow | Run the detector and window packages one after the other, because both will have ROS tests |

`EgoState`, `BrakeEvent`, the ego node and the detector node stay as they are. Actors, risk,
launch files, recording and visualization are not part of this step. Committing and pushing
need a separate approval.

## 8. Tests and acceptance

All tests use the installed node over DDS, with UDP only as described in
[TESTING.md](../TESTING.md#ros-test-start-up-and-isolation). The existing `window_probe`
runs the pure core as the reference.

1. The worked example matches in every field, and a Python consumer reads the C++ message.
2. All three `drop_evidence` classes arrive unchanged inside their windows.
3. Random input sequences give the same windows as the pure core.
4. Each reason for a partial window appears on its own: start, end, gap and truncation.
5. The real detector is killed and restarted. The next brake gets its window. Duplicate and
   older events are still rejected.
6. `finish` before input, with values that do not match, with matching values, repeated,
   with 16 open windows, and followed by late input.
7. A 1 s pause at 100 Hz loses nothing. A forced loss is reported with the right number.
8. A late Transient Local consumer receives old windows and a late Volatile one does not.
9. QoS is as declared. Missing, invalid and changed parameters are refused.
10. Rejected inputs change nothing and warn. Stopping with open windows logs their number.
11. All existing tests pass without new skips, and `m2_4a_verify.py` still agrees exactly.

A killed node stayed visible in the ROS graph for more than 10 s, so the restart test must
not count endpoints. M2.4C then measures order, loss and latency through all three nodes
and prepares the v0.2 acceptance.

## 9. Try it yourself

Run these from a sourced workspace while the ego, detector and window nodes run.

```bash
ros2 interface show sts_interfaces/msg/ScenarioWindow
ros2 node info /window_manager
ros2 topic info /sts/scenario/window --verbose
ros2 topic echo /sts/scenario/window --once --no-arr
ros2 service call /window_manager/finish sts_interfaces/srv/FinishInput
```

`echo` prints a window even when it was published earlier, because of Transient Local.
`--no-arr` hides the long sample list. The service call without values normally changes
nothing and shows what the node has received so far.

If you set QoS for `echo` by hand, set durability and reliability together. With
`--qos-durability transient_local` alone the stored window did not arrive.

## 10. Implementation and local results

The contract was built as approved, without a deviation. The node is
[`window_manager_node.cpp`](../../sts_ws/src/sts_window_manager_cpp/src/window_manager_node.cpp).
Except for the Ubuntu CI row, all results are from macOS arm64 on 2026-12-27 with
synthetic inputs.

| Check | Result |
| --- | --- |
| Window package | 115 test records with no failure, error or skip: 35 GoogleTests, 39 node test cases, the Python comparison and the linters. |
| Workspace | Six packages built. 340 test records, no failure or error, five known cppcheck skips. |
| Ubuntu CI | [Run 52103128973](https://github.com/hariharan-c1/signals-to-semantics-ros2/actions/runs/52103128973) on Ubuntu 24.04 for `f0c3f96`: six packages, 340 test records, no failure or error, 5 known skips. All 39 node test cases passed. |
| Python definition | Exact agreement on 5,000 random sequences and 28,940 windows with 3,933 detector restarts. The 324 earlier drives still give 239 windows, 181 of them complete. |
| Node against core | Six random sequences with rejected input, restarts, skipped events and all three closures gave the same windows in every field. |
| Real detector restart | The detector was killed while a window was open. That window and the two after the restart were complete. |
| Pause and loss | A 1 s pause at 100 Hz lost nothing. After a forced loss the reported number was exact. |
| Deliberate errors | Eight faults were placed in copies of the package, one at a time: a queue of 10, no late delivery, two weaker `finish` rules, the old restart rule, no loss warning and two overflows. The tests caught all eight. |
| Memory checks | Apple Clang address and undefined-behavior checks were clean for the core on the 35 unit tests and 3,000 random sequences. The ROS node was not checked this way. |
| Busy computer | The 17 node tests, without the parameter cases, passed with four of eight cores kept busy. |

### Problems found and solved

- **Overflow.** The first version of the ROS time check could overflow with a very large
  context. The contexts are now moved to the constant side, with a test for each side.
- **Forced loss.** The node caught up with 400 waiting samples and lost none. The test now
  sends 20,000 during a pause, which overflows the network buffer.
- **Overloaded computer.** With all eight cores kept busy, both test processes stood still
  for minutes and two tests failed. They continued as soon as the load ended, so this was
  starvation and not a deadlock. Leave some cores free when running the ROS tests.

### Limits

- Order, loss and latency through all three nodes are measured in M2.4C.
- `finish` cannot see whether the detector is still working (section 4).
- Long runs, real recordings and the default transport were not tested.

### Reproduction

```bash
cd sts_ws
pixi run --locked colcon build --packages-select sts_interfaces sts_contract_publisher_cpp sts_contract_subscriber_py sts_ego_state_cpp sts_event_detector_cpp sts_window_manager_cpp
pixi run --locked bash -c 'source install/setup.bash; AMENT_CPPCHECK_ALLOW_SLOW_VERSIONS=1 colcon test --packages-select sts_window_manager_cpp --return-code-on-test-failure'
```

## Self-check

1. A window has `CLOSURE_READY` and `complete` is false. How can that happen?
2. Event 1 arrives a second time. When is it a duplicate, and when has the detector
   restarted?
3. Why is it not enough to call a plain "finish" right after the last sample?
4. An evidence node starts 10 s after the last brake. What does its subscription need to
   still receive that window?

**Answers.** The stream passed the end of the window, but something is missing, for
example because the drive began less than 2 s before the brake. The confirmation time
decides: the same or an earlier time is a duplicate, a later time is a restart. The
request can overtake samples that still wait in a queue. It needs Transient Local.
