# M3 — Results of the synthetic scenes

**Status:** Built and tested on macOS arm64 on 2026-12-31 by Claude Code, under the approved
[M3 lesson](M3_LESSON.md), and reviewed by Codex the same day. Corrected and measured again
on 2027-01-01. Published that day, [verified on Ubuntu](#ubuntu),
merged into `main` as `4b491fe` and accepted by the product owner as v0.3.0.
**Both of our own measurements missed the zero-loss limit in one of nine runs**, see
[below](#the-missed-limit) and [the repeat](#review-and-repeat).

## What was built

| Part | Content |
| --- | --- |
| `sts_interfaces` | `ActorState v1` and `ActorStateArray v1`. The existing messages are unchanged. |
| `sts_synthetic_source` | `scene.py` with the motion, without ROS. `synthetic_source_node` with the two streams. One settings file per scene. |
| CI workflow | The new package joins the build and the second test step. |

The three M2 nodes are unchanged.

## Answers of the three scenes

All three scenes ran through the installed M2 nodes and gave the approved answers exactly,
with times relative to the start of the scene:

| | `cut_in` | `quiet_road` | `braking_without_cut_in` |
| --- | --- | --- | --- |
| Braking event | 4.10 to 5.70 s, confirmed 5.95 s | None | 4.10 to 5.70 s, confirmed 5.95 s |
| Speed drop | 4.0 m/s | None | 4.0 m/s |
| Window | 2.10 to 7.70 s, complete, 113 samples | None | 2.10 to 7.70 s, complete, 113 samples |
| Other car, sideways at the end | 0.0 m | 3.5 m | 3.5 m |

Every event and window field also matched the pure C++ cores. The two braking scenes agree
within `1e-9` in every ego value. Only the actor stream tells them apart.

## Tests

Release build, seven packages, locked Pixi environment, DDS over UDP only.

| Package | Records | Failures or errors | Skips |
| --- | ---: | ---: | ---: |
| Six earlier packages | 352 | 0 | 5, the known cppcheck ones |
| `sts_synthetic_source` | 98 | 0 | 0 |
| **Total** | **450** | **0** | **5** |

The new package was run on 2027-01-01 after the [correction](#review-and-repeat), the others
on 2026-12-31. The earlier packages have the same counts as in M2.4C. The first full run had one failure in a
new test. The test read the list of warnings wrongly. After the correction the new package
was run again completely.

Ten deliberate faults were put into copies of the source, for example a mirrored sideways
direction, relative instead of ground speed, a skipped sample and stamps from the clock. The
tests caught ten of ten, and the unchanged copy passed.

## Measured at 20 Hz on this Mac

Nine direct runs, each scene three times on fresh nodes, on battery power:

| Limit from the lesson | Result |
| --- | --- |
| Every odometry sample reaches all three M2 nodes | **Missed.** 2,166 of 2,169. Eight runs complete, one lost 3. |
| Every actor list reaches a receiver | Met. 2,169 of 2,169. |
| Six events, six complete windows, none in `quiet_road` | Met |
| Every window within 250 ms | Met. Longest 7.6 ms. |

Time between sent samples: mean 50.02 ms, shortest 12.1 ms, longest 79.6 ms.

### The missed limit

In the second `cut_in` run the ego node received 238 of 241 samples.

- **What happened.** The ego node stood still twice, for about 0.7 and 0.8 s. The source kept
  sending, with no step longer than 80 ms. The ego node reads with Best Effort and a queue of
  five samples, which covers 0.25 s. Samples 18, 163 and 173 were lost.
- **Effect.** The ego node reported all three losses. They were at 0.90, 8.15 and 8.65 s,
  outside the window from 2.10 to 7.70 s. One event and one complete window still came out,
  and they matched the cores.
- **Why it stood still is unknown.** Ten later source runs and seventeen control runs with the
  M2.4C test driver, which does not use the new source, had no such pause. This does not
  prove that the source plays no part. M2.4C saw a similar pause of 355 ms in the detector.
- **What it means.** The small odometry queue is the weak link, as
  [M2.4C](M2_4C_LESSON.md#4-loss) already found. The size is a decision for M4.

The ten later runs are diagnosis. They do not replace the missed measurement.

## Review and repeat

Codex reviewed M3 independently. It reran the 45 test cases and nine drives of its own: all
2,169 odometry samples and 2,169 actor lists arrived, with the approved events and windows
and a longest window delay of 5.92 ms.

It also found **a gap in the measuring script**: with one actor list removed from the
recording, a run still counted as passed. The gap came from a change that lets the tests
tolerate losses on the way. The first measurement above printed 241 actor lists for every
run, so its result stands.

Corrected on 2027-01-01:

- A run passes only when both recorded streams are complete.
- A loss in our own recorder is now reported. Before, it would have stopped the script.
- Twelve new test cases cover both. Seven of them fail with the old condition.

The nine drives were then repeated once:

| Limit | Result |
| --- | --- |
| Every odometry sample reaches all three M2 nodes | **Missed again.** 2,168 of 2,169. The first `cut_in` run lost 1. |
| Every actor list reaches a receiver | Met. 2,169 of 2,169. |
| Six events, six complete windows, none in `quiet_road` | Met |
| Every window within 250 ms | Met. Longest 9.6 ms. |

The ego node paused for about 0.27 s. Six samples arrived in that time, the queue holds
five, and the oldest was dropped: sample 198 at 9.90 s, outside the window. The node
reported it.

Over all 37 direct 20 Hz drives, including Codex's and the ten for diagnosis, two lost
samples. So **zero loss cannot be promised with the present queue of five on this Mac**. Why
the node pauses is still unknown.

**Decision of the product owner on 2027-01-01:** the documented odometry loss is accepted as
a temporary limitation for the M3 synthetic demo. The zero-loss target stays open and counts
as missed. It is the first item of M4, to be tested under recording load.

## Ubuntu

[Run 53135173050](https://github.com/hariharan-c1/signals-to-semantics-ros2/actions/runs/53135173050)
passed on Ubuntu 24.04 on 2027-01-01 for `9c9c73f`: seven packages built, 450 test records,
zero errors or failures, 5 earlier tooling skips. All three scenes gave the approved answers.

The next commit, `b0c855d`, changed documents only. One of its two Ubuntu runs
[failed](https://github.com/hariharan-c1/signals-to-semantics-ros2/actions/runs/53138746515):
the direct-connection test found 19 odometry samples in a row that the ego node had missed
**without a warning**. They were lost at the start or end of a scene. A node cannot report a
loss before the first or after the last message of a sender, as
[M2.4C](M2_4C_LESSON.md#4-loss) states.

The likely cause is the start order. The recorder of the test also subscribed to the odometry,
so the source could start for the recorder before the ego node was connected. Holding the ego
node back on macOS reproduced this: 41 of 81 samples were lost silently. Without the recorder
the source waited and all 81 arrived. The nodes were not changed. In the tests:

- The direct-connection test no longer records the odometry, so the source waits for the ego
  node. A new test holds the ego node back and checks that.
- Losses are counted for each scene. Every loss inside a scene must be reported exactly. An
  unreported loss at the start may last 2 s at most, which is before the window.

This adds seven test cases. All tests of the package passed on macOS on 2027-01-01.

CI does not run the nine measured drives. Its direct-connection test allows reported losses,
and the log does not show whether any occurred. The zero-loss target therefore stays open.

## Points for M4

1. **Odometry queue and the missed zero-loss target. This comes first.** Choose the size while
   recordings run at the same time.
   It is part of the approved M2 contract, so a change needs its own approval.
2. **Start order.** The source starts 1 s after *any* odometry subscriber appears. A recorder
   alone would start it before the ego node is ready, and the lost samples cause no warning.
   This has [happened on Ubuntu](#ubuntu). The launch file must check all needed
   connections first.

## Differences from the lesson

1. **The source waits 1 s after it finds a receiver** and then starts. Seeing a receiver does
   not mean that the receiver already sees the source.
2. **The exact answers are tested step by step.** The first version of the tests required zero
   loss in real time. On a computer with a load of about 20 on 8 cores the nodes paused,
   and one run of all three scenes lost 60 of 723 samples. The tests now record the installed source and hand
   on each sample after all three nodes confirmed the last one. One more test connects
   everything directly. It requires that every loss is reported and that the results match
   the cores for the samples that arrived. It checks the approved answers when nothing was lost.
3. **The package uses `ament_cmake`**, because it also builds the C++ test reader. The node is
   still Python.
4. **The wait for receivers at the end** is up to 2 s for each of the two streams, so up to
   4 s in total.

## Limits

- One recording under heavy load missed odometry samples although the link was Reliable. The
  cause was not found. Neither pausing the listener for up to 3 s nor pausing it during
  start-up repeated it. The recorder in the tests repeats a recording only when the DDS
  message numbers prove a loss on the way.
- The motion is ideal. There is no noise, no curve and only one other car.
- The brake is scripted, so nothing here shows that the cut-in caused it.
- The zero-loss and delay limits are measured on macOS only.

## Try it

Build as in [CLAUDE.md](../../CLAUDE.md#commands). Then use four terminals in `sts_ws`, each
started with `pixi run --locked bash` and `source install/setup.bash`:

```bash
ros2 run sts_ego_state_cpp ego_state_node
```

```bash
ros2 run sts_event_detector_cpp event_detector_node --ros-args --params-file install/sts_event_detector_cpp/share/sts_event_detector_cpp/config/development.yaml
```

```bash
ros2 run sts_window_manager_cpp window_manager_node --ros-args --params-file install/sts_window_manager_cpp/share/sts_window_manager_cpp/config/development.yaml
```

```bash
ros2 run sts_synthetic_source synthetic_source_node --ros-args --params-file install/sts_synthetic_source/share/sts_synthetic_source/config/cut_in.yaml
```

Replace `cut_in` with `quiet_road` or `braking_without_cut_in` for the other scenes.

## Repeat the measurement

From `sts_ws`, with `capture` as an unused directory outside the repository:

```bash
pixi run --locked bash
source install/setup.bash
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
export PYTHONPATH="$PWD/../tools:$PWD/src/sts_window_manager_cpp/test:$PWD/src/sts_synthetic_source/test:$PYTHONPATH"
export DYLD_LIBRARY_PATH="$PWD/install/sts_interfaces/lib:$DYLD_LIBRARY_PATH"
export WINDOW_PROBE="$PWD/build/sts_window_manager_cpp/window_probe"
capture="$(mktemp -d)"
python -B src/sts_synthetic_source/test/measure_scenes.py "$capture"
```
