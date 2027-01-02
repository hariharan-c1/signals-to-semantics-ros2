# M4.2 — One command, recording and replay

**Status:** Proposed and approved by the product owner on 2027-01-01, for local work only.
Committing and pushing need a separate approval. The [results](M4_2_ACCEPTANCE.md) list the
small differences.

Today a demo needs four terminals, and its result is gone afterwards. M4.2 adds one command
that plays and records a scene, one that replays it into fresh nodes, and one that compares
the two.

All measurements below come from throwaway launch files outside the repository. They ran on
macOS arm64 on 2027-01-01, each case once. They helped to choose the proposal. They are not
acceptance evidence.

## Decisions at a glance

| Question | Proposal | Main alternative |
| --- | --- | --- |
| Where do the launch files live? | One new package `sts_bringup`, also for replay | A second package `sts_replay`, as V2 lists |
| What is recorded? | Both inputs and the three outputs: five topics | Only the inputs |
| What is replayed? | Only the two inputs | Everything |
| How does a replay start? | The player starts paused. A small node checks the receivers and then resumes it. | Wait a fixed time |
| Where are recordings stored? | In `recordings/`, which Git already ignores, with scene and time in the name | A path that you always type |
| How are runs compared? | Every message of all five topics must be equal | Only event and window times |
| What if something fails? | The command ends with an error and names the first cause | The normal behaviour of `ros2 launch` |

## 1. Play and record a scene

```bash
ros2 launch sts_bringup scene.launch.py scene:=cut_in
```

```text
synthetic_source --> ego_state --> event_detector --> window_manager
        |                |               |                  |
        +----------------+-------+-------+------------------+
                                 v
                             recorder --> recordings/cut_in-20270101-180000/
```

| Argument | Default | Meaning |
| --- | --- | --- |
| `scene` | none, required | `cut_in`, `quiet_road` or `braking_without_cut_in` |
| `record` | `true` | `false` plays without a recorder |
| `output` | `recordings/<scene>-<date>-<time>` | Another folder for the recording |
| `log_level` | `info` | `debug` shows every sample in the node logs |

The launch file fills the start list of M4.1 with all receivers, including the recorder on all
five topics. When the source has finished, it waits 1 s, stops everything and ends. The trial
took 15 s for a 12 s scene and wrote 0.3 MB.

An existing recording is never overwritten. The recorder refuses the folder, and the command
fails.

## 2. Replay it into fresh nodes

```bash
ros2 launch sts_bringup replay.launch.py recording:=recordings/cut_in-20270101-180000
```

The launch starts new M2 nodes, a player and a second recorder. The source does not run.

**Why only the inputs?** If the old events and windows were played too, we would compare the
recording with itself. The nodes have to work them out again.

**Why fresh nodes?** They accept only samples that are newer than the last one, and their IDs
start at 1. A second replay into the same nodes would be rejected.

| Argument | Default | Meaning |
| --- | --- | --- |
| `recording` | none, required | The folder to replay |
| `rate` | `1.0` | Speed of the replay |
| `output` | `<recording>-replay-<date>-<time>` | Folder for the new recording |
| `log_level` | `info` | As above |

### The start of a replay

`ros2 bag play` starts when it is ready, not when the nodes are. In one trial without any
check nothing was lost, because the nodes happened to be faster. M3 showed on Ubuntu that this
can go wrong without a warning.

So the player starts paused. A small node, `replay_gate`, uses the same check as the source:
each receiver must be there and fit in message type, version and QoS, for 1 s. Then it calls
the resume service of the player and ends. After 30 s without success it fails and names what
is missing. It calls the existing function of `sts_synthetic_source`, so the rule exists only
once.

### The speed does not matter

| Replay | Duration of the command | Equal to the live run |
| --- | ---: | --- |
| Normal speed | 15 s | All five topics |
| 5 times faster | 5.5 s | All five topics |
| 20 times faster | 3.6 s | All five topics |

The nodes work in source time only, so a faster replay gives the same answer. This is useful
for tests. A fast replay also shortens the time that a queue covers: at 20 times the speed,
100 samples last 0.25 s. The tests therefore use 5 times.

## 3. Compare two runs

```bash
ros2 run sts_bringup compare_recordings recordings/cut_in-20270101-180000 recordings/cut_in-20270101-180000-replay-20270101-180100
```

It reads both recordings and compares, for each topic, the number of messages and every field
of every message, in order. It prints one line per topic. At the first difference it shows the
topic, the source time and the field, and ends with exit code 1.

In the trial **all messages were equal, even byte for byte**:

| Topic | Live | Replay |
| --- | ---: | ---: |
| `/vehicle/odometry` | 241 | 241 |
| `/sts/actors/tracked` | 241 | 241 |
| `/sts/ego/state` | 241 | 241 |
| `/sts/events/braking` | 1 | 1 |
| `/sts/scenario/window` | 1 | 1 |

That is possible because every stamp is source time. Nothing in our messages depends on when a
node did its work.

V3 allows tolerances for this comparison. I propose **none** on the same computer and build,
because none are needed. A recording from a Mac replayed on Ubuntu could differ in the last
digit. That case is not part of M4.2.

An empty topic needs care. In `quiet_road` both runs have no event and no window, which is
correct. But two recordings without any odometry must not count as equal. The comparison
therefore fails when an input topic is empty.

## 4. Failures must be visible

With a misspelled receiver the source failed correctly, **but `ros2 launch` still ended with
exit code 0**, which means success. A script or CI would not notice.

Proposed rule for both launch files:

- The source or the player ends normally: wait 1 s, stop everything, exit code 0.
- It fails, or any other required process ends before it: stop everything, exit code 1.
- The error names the **first** process that failed. In a trial the detector was killed, and
  the message blamed the ego node, which had only been stopped as a result.

| Trial with this rule | Exit code |
| --- | ---: |
| Misspelled receiver | 1 |
| Detector killed during the scene | 1 |
| Recording folder already exists | 1 |

## 5. Does the data really arrive?

The start check proves that a connection is possible. Only samples prove that it works. The
launch test therefore reads the debug logs of the nodes and the recording and requires:

- exactly the 241 expected stamps, **including the first one**, in the ego node, the detector
  and the window node
- the same 241 stamps in the recorded odometry, actor lists and ego states

If any required receiver misses the first sample, the test fails.

## 6. What will be built

| Place | Change |
| --- | --- |
| `sts_bringup` (new, Python) | Two launch files, `replay_gate`, `compare_recordings`, tests |
| CI workflow | The new package joins the build and the tests |
| Documents | Package map and graph, results, a short "how to" and the handoff |

No node, message, topic or queue changes. `sts_replay` from the V2 package list is not created,
because two launch files and two small programs do not need a second package.

Not included: TF2 and RViz2 (M4.3), the simulated clock `/clock`, recordings from other
computers, several scenes in one recording, and recording metadata for the database (M7).

## 7. Tests and acceptance

The limits are fixed before the measurement. A missed limit is reported and explained, not
changed or repeated until it passes.

**Automatic, on macOS and Ubuntu**

1. Each of the three scenes is played and recorded with the launch file. Section 5 holds, and
   event and window are the approved ones.
2. Each recording is replayed at 5 times the speed into fresh nodes. All five topics are equal
   to the live run.
3. The comparison finds a changed field, a missing message, an extra message and a changed
   order, and fails for an empty input topic.
4. The replay waits for a late node and fails with its name after the time limit.
5. A misspelled receiver, a node that is killed and an existing folder each give exit code 1
   and name the first cause.
6. After every run, also a failed one, no process is left and the recording can be read.
7. All earlier tests pass without new skips.

**Measured on this Mac**

| Measurement | Must hold |
| --- | --- |
| Each scene live once, then replayed three times at normal speed: nine replays | All five topics equal to the live run |
| One recording replayed at 1, 5 and 20 times the speed | Equal at 1 and 5. The result at 20 is recorded without a limit. |
| Size of the recordings and duration of the commands | Recorded without a limit |

As a last check I will break the launch files and the comparison on purpose and confirm that a
test fails each time.

## 8. What M4.2 will not show

- **The same answer is not the right answer.** A replay repeats a mistake of the nodes exactly.
  Only the approved reference values prove that a result is right.
- **Timing.** A replay is equal in source time. It says nothing about real delays.
- **Real data.** All recordings hold synthetic scenes.

## 9. Your part

The heart of `compare_recordings` is a small function: take two lists of messages and return
the first difference, or nothing. It is about eight lines without ROS. I would prepare the
function and its tests, and you write the body. This is optional.

## Self-check

1. Why are the recorded events not played during a replay?
2. A replay equals the live run on all topics. Is the detected brake therefore correct?
3. The source fails, but the command returns 0. Who would not notice?

**Answers.** The nodes must work them out again, otherwise we compare the recording with
itself. Not necessarily: both runs could make the same mistake. Every script, and CI, because
they look only at the exit code.
