# M4 — Launch, recording, replay and pictures

**Status:** Proposed on 2027-01-01 and revised the same day after a review by Codex. The
product owner approved **M4.1** the same day, for local work only. Committing and pushing need
a separate approval. The [M4.1 results](M4_1_ACCEPTANCE.md) list the small differences. This lesson divides M4 into three steps
and specifies the first one, M4.1. Steps M4.2 and M4.3 get their own short lessons.

All measurements below come from throwaway scripts and trial copies of two nodes outside the
repository. They ran on macOS arm64 on 2027-01-01. They helped to choose the proposal. They
are not acceptance evidence.

## The three steps

| Step | Result | Why in this order |
| --- | --- | --- |
| **M4.1 No silent loss** | Every sample arrives, also when a node pauses, and a scene starts only when everyone listens | A recording or a picture of incomplete data would mislead us |
| M4.2 One command | Launch starts everything, records both input topics and replays them into fresh nodes | Needs the start rule of M4.1 |
| M4.3 See it | TF2 and RViz2 show both cars. The two braking scenes look different to us but equal to the detector. | Needs launch and recordings |

## M4.1 — Decisions at a glance

| Question | Proposal | Main alternative |
| --- | --- | --- |
| How long is the odometry queue of the ego node? | 100 instead of 5 | Keep 5 and accept losses |
| Does another queue change? | Yes. The ego-state queue of the detector: 100 instead of 10. | Change only the odometry queue |
| Best Effort or Reliable for odometry? | Stay with Best Effort | Reliable |
| Which transport? | UDP only, set once in `pixi.toml` | The default with shared memory |
| When does the source start? | When all named receivers are there and still there 1 s later. After 30 s without them it stops with an error. | 1 s after any receiver, as today |
| How old may data become after a pause? | Up to date again within 250 ms after the pause ends | No limit |

## 1. Why samples get lost

A node sometimes stands still for a moment. In M3 this lasted 0.27 to 0.8 s. New samples wait
in its queue. When the queue is full, the oldest sample is dropped. The queue is therefore a
time budget:

| Queue | At 20 Hz | At 100 Hz |
| ---: | ---: | ---: |
| 5 (ego node today) | 0.25 s | 0.05 s |
| 10 (detector today) | 0.5 s | 0.1 s |
| 100 (window node today, proposed for all) | 5 s | 1 s |

Why the nodes pause is still unknown. The proposal makes the pauses harmless. It does not
remove them.

## 2. Queue and transport belong together

Trial nodes with different queues listened to one sender and were all paused at the same
moment, for 0.3, 0.8, 2 and 4 s. The table shows lost samples at 20 Hz:

| Queue | UDP only | Default transport |
| ---: | --- | --- |
| 5 | 0, 5, 4, 18 | 3, 12, 31, 80 |
| 20 | 0, 0, 0, 0 | 0, 0, 16, 80 |
| 50 | 0, 0, 0, 0 | 0, 0, 1, 80 |
| 100 | **0, 0, 0, 0** | 0, 0, 1, **80** |
| 200 | 0, 0, 0, 0 | 0, 0, 1, 80 |

- **With UDP a queue of 50 or more lost nothing**, at 20 Hz and also at 100 Hz.
- **With the default transport no queue helped against the 4 s pause.** All 80 samples of the
  pause were lost. A second run gave the same. At 100 Hz even the 2 s pause lost nearly
  everything.
- Reliable with a queue of 100 behaved like Best Effort with 100. Reliable with a queue of 5
  still lost samples.

The default transport uses shared memory between nodes on one computer.
[TESTING.md](../TESTING.md#ros-test-start-up-and-isolation) already describes a second fault
of it that can disconnect two nodes silently. This is why all our ROS tests use UDP. The nodes
you start by hand still use the default.

### Proposal

1. `ego_state` reads `/vehicle/odometry` with Keep Last 100, still Best Effort and Volatile.
   Best Effort also accepts later sources that offer nothing better.
2. `pixi.toml` sets `FASTDDS_BUILTIN_TRANSPORTS = "UDPv4"` for everything that runs through
   Pixi: nodes, `ros2` commands, recorder and tests. A trial copy showed that the lockfile
   stays unchanged.

The price is small. 100 odometry messages need well under 1 MB. UDP copies each message, which
does not matter at our sizes. Camera images in M11 are much larger, so the transport needs a
new look there.

## 3. The odometry queue alone is not enough

During a recorded cut-in each M2 node was paused for 2 s, one after the other, over UDP:

| Ego queue | Detector queue | Ego got | Detector got | Window node got | Result |
| ---: | ---: | ---: | ---: | ---: | --- |
| 5 | 10 | 216 | 191 | 216 | Window with 87 samples |
| 100 | 10 | 241 | 223 | 241 | Window with 104 samples |
| 100 | 10 | 241 | 211 | 241 | **Brake missed, no window** |
| 100 | 100 | **241** | **241** | **241** | **Correct event, window with 113 samples** |

The second and third row are two runs of the same setup. The approved answer is 113 samples.
Both wrong windows were marked `complete`. The recording held all 241 samples of both topics
in every run.

So the detector needs the longer queue too. Without it, the system can overlook a brake.

### Proposal

`event_detector` reads `/sts/ego/state` with Keep Last 100, still Reliable and Volatile. The
window node already uses 100.

**The queue for braking events stays at 10.** Today the detector uses one setting for its
input and its output, so the change has to separate the two. A test that expects 10 for both
changes with it. Braking events are rare, and so are windows, which keep their 16.

This changes two approved M2 contracts. Messages, calculations and parameters stay the same.

### Does a long queue make the data old?

A long queue keeps every sample, but the samples wait. In a control system old data can be
worse than lost data. So I paused each node from 4.5 to 6.5 s, across the end of the brake,
with both queues at 100 and the recorder running:

| Paused node | Oldest data used | Up to date after the pause ended | Event after its confirming sample | Window after its closing sample |
| --- | ---: | ---: | ---: | ---: |
| None | 73 ms | | 12 ms | 13 ms |
| Ego | 2,005 ms | 12 ms | **564 ms** | 14 ms |
| Detector | 2,004 ms | 10 ms | **558 ms** | 10 ms |
| Window node | 2,021 ms | 24 ms | 10 ms | 13 ms |

- **The nodes catch up almost at once.** The 40 waiting samples were processed within about
  25 ms.
- **The event is as late as the pause makes it.** It was confirmed at 5.95 s, while the node
  stood still until 6.5 s. A short queue would not make it faster. It could only lose it.
- All four runs had exactly the 241 expected stamps in all three nodes and in both recorded
  topics, and the approved window with 113 samples.

Nothing in this project steers a car. For a later consumer that needs fresh data, the age of
each sample can be seen from its stamp.

## 4. A clear start

Today the source starts 1 s after *anything* listens to the odometry, even a recorder alone.
On Ubuntu this probably cost the ego node 19 samples **without a warning**. Holding the ego
node back on purpose cost 41. See the [M3 results](M3_ACCEPTANCE.md#ubuntu). A node cannot
report what was sent before its first message.

### Proposal

The source gets two optional settings. The first lists the receivers it must wait for:

```yaml
wait_for_subscribers:
  - /vehicle/odometry ego_state
  - /sts/ego/state event_detector
  - /sts/ego/state window_manager
  - /sts/events/braking window_manager
  - /vehicle/odometry rosbag2_recorder
  - /sts/actors/tracked rosbag2_recorder
wait_timeout_s: 30.0
```

- When all of them are visible, the source waits 1 s and **checks again**. If one has
  disappeared, it goes back to waiting. Only then does it send the first sample.
- While it waits, it logs once which receivers are missing, and again when that changes.
- After `wait_timeout_s` it stops with exit code 1 and names the missing receivers. A
  misspelled name therefore cannot block a run forever. The default is 30 s.
- Without the list it behaves as today and waits without a limit, so the M3 commands keep
  working.
- An entry without a topic and a node name stops the node with a clear error.

A trial showed that ROS lists all these node names, including the recorder. The list shows
that a receiver exists. It does not prove that both sides are connected, which is why the 1 s
wait stays. The final proof is the count of received samples.

The launch file of M4.2 will fill this list. M4.1 tests it directly.

## 5. What will be built in M4.1

| Place | Change |
| --- | --- |
| `sts_ego_state_cpp`, `sts_event_detector_cpp` | One input queue each. In the detector, input and output get separate settings. |
| `sts_synthetic_source` | The optional start list and its time limit, with tests |
| `pixi.toml` | The transport setting |
| Tests | Pauses, start order, and the measuring script with a recorder |
| Documents | `QOS.md` and the interface text before the code; results and handoff after it |

Not included: launch files, replay, TF2 and RViz2. No message changes.

## 6. Tests and acceptance of M4.1

The limits are fixed before the measurement. A missed limit is reported and explained, not
changed or repeated until it passes.

**Automatic, on macOS and Ubuntu**

1. Each of the three M2 nodes is paused for 2 s across the end of the brake. Each node gets
   **exactly the 241 expected stamps, including the first and the last**. The event is the
   approved one and the window has all 113 expected samples. `complete` alone is not enough,
   because it was also true for the windows with 87 and 104 samples.
2. With the old queue sizes the same test fails. I check this once with a copy.
3. The source waits in these cases, names the missing receiver, and then starts correctly:
   the recorder comes first, a node comes late, and a node disappears during the 1 s wait.
4. A misspelled receiver stops the source after the time limit with its name in the error. An
   entry in a wrong format stops it at once.
5. The detector input has a queue of 100 and its output still 10. ROS does not report queue
   sizes here, so the input is proven by test 1 and the output by reading the code.
6. A real overload still produces exact loss warnings, as in M2.4C.
7. All earlier tests pass without new skips.

**Measured on this Mac, with rosbag2 recording both input topics**

| Measurement | Must hold |
| --- | --- |
| Each scene three times at 20 Hz: nine drives | **Exactly the 241 expected stamps in all three M2 nodes and in both recorded topics.** Events and windows as approved. Every event within 250 ms of its confirming sample and every window within 250 ms of its closing sample. |
| One cut-in for each M2 node, with a 2 s pause across the end of the brake | The same stamps, event and window. Every node is up to date again within 250 ms after the pause, which means it uses data younger than 50 ms. An event held up by the pause arrives within 250 ms after it. |
| Oldest data used and longest pause of each node | Recorded without a limit |

**Nine clean drives alone would prove little.** In M3 two of 37 drives lost samples. At that
rate nine drives would be clean in about 6 of 10 attempts, even with the old queue. The pause
test is the real proof, because it causes the problem on purpose.

If both measurements pass, the claim is narrow: **no loss was observed in the agreed 20 Hz
drives and in the 2 s pause tests.** That closes the open target from M3. It is not a promise
for every load: after 5 s at 20 Hz or 1 s at 100 Hz the queue is full again, and the warnings
report the loss. Why the nodes pause stays an open question. The measurement records every
pause above 250 ms so that we can look for a pattern.

## 7. Outlook

### M4.2 — One command

One launch file starts the M2 nodes, the source and, if wanted, the recorder. A second one
replays a recording into fresh nodes. A first trial worked:

- The recording of a 12 s cut-in held 241 and 241 samples and needed 0.25 MB.
- Two replays gave exactly the same event and window as the live run.

The launch test must fail when any required receiver misses the first sample, because a list of
receivers is no proof that data arrives.

To decide there: how the replay waits for the nodes, where recordings are stored, and how
events and windows of a replay are compared automatically with the live run. Each replay needs fresh nodes, because they reject samples
that are not newer than the last one. Recordings are never committed.

### M4.3 — See it

A node publishes the transform from `odom` to `base_link` and simple shapes for both cars.
RViz2 then shows the scenes live and from a recording. The goal is to see the cut-in and the
braking without a cut-in side by side: the same motion of our car, a different path of the other. To decide there: who owns the
transform, which clock RViz2 follows during a replay, and how the picture marks the event.

## 8. Your part

The start rule needs a small function: compare the wanted receivers with the visible ones and
return the missing ones. It is about five lines of Python without ROS. I would prepare the
function and its tests, and you write the body. This is optional.

## Self-check

1. A node pauses for 0.6 s at 20 Hz. Is a queue of 10 long enough?
2. The window node received every sample, but the window was too short. How is that possible?
3. Why are nine clean drives not enough as proof?

**Answers.** No, 12 samples arrive and 2 are lost. The detector missed samples and reported a
different brake, and the window follows the brake. The problem is rare, so nine drives are
often clean by luck.
