# M4.1 — Results: no silent loss and a clear start

**Status:** Built and tested on macOS arm64 on 2027-01-01 by Claude Code, under the approved
[M4 lesson](M4_LESSON.md). Reviewed by Codex the same day, corrected, and measured again on
the final version. Accepted by the product owner on 2027-01-01, who also approved publishing
it on `feat/launch-replay-visualization`. Published as `01a936a` and [verified on Ubuntu](#ubuntu). **All agreed limits were met in both measurements.**

## What changed

| Part | Change |
| --- | --- |
| `ego_state` | Input queue for odometry: 100 instead of 5 |
| `event_detector` | Input queue for ego states: 100 instead of 10. The output keeps 10. |
| `pixi.toml` | Everything that runs through Pixi uses UDP. The lockfile is unchanged. |
| `synthetic_source` | Two optional settings: `wait_for_subscribers` and `wait_timeout_s` |
| Tests | Pauses, start order, exact stamps, and the measuring script with rosbag2 |

No message, calculation or existing setting changed.

## Measured with rosbag2 recording

Nine drives and three pauses at 20 Hz, on battery power. The tables show the first
measurement. The [repeat on the final version](#review-and-repeat) follows below.

| Limit | Result |
| --- | --- |
| Exactly the 241 expected stamps in all three M2 nodes and both recorded topics | **Met in all 12 runs** |
| Events and windows as approved, each window with 113 samples | Met: 9 events, 9 windows, none in `quiet_road` |
| Event within 250 ms | Met. Longest 10.5 ms. |
| Window within 250 ms | Met. Longest 6.9 ms. |
| Up to date again within 250 ms after a pause | Met. Longest 11.1 ms. |

The three pauses lasted 2 s, from 4.5 to 6.5 s, across the end of the brake:

| Paused node | Oldest data used | Event after its confirming sample | Event after the pause |
| --- | ---: | ---: | ---: |
| Ego | 2,012 ms | 563 ms | 10.5 ms |
| Detector | 2,001 ms | 551 ms | 8.5 ms |
| Window node | 2,002 ms | 3.6 ms | Not held up |

In these nine normal drives the oldest data used was 120 ms and the longest time between two
samples in a node 163 ms. **No unexplained pause above 250 ms happened**, so this measurement
gives no new hint about its cause. It also means that only the deliberate pauses tested the
longer queues.

After the measurement I corrected one calculation in the script. With the window node paused
it counted the event delay from the end of the pause, although the event had not waited for
it, and showed -541 ms. The raw value is 3.6 ms, so the result stands.

## Tests

| Package | Records | Failures or errors | Skips |
| --- | ---: | ---: | ---: |
| Six earlier packages | 352 | 0 | 5, the known cppcheck ones |
| `sts_synthetic_source` | 170 | 0 | 0 |
| **Total** | **522** | **0** | **5** |

All seven packages were run completely. After each later change the synthetic source, the only
package that changed, was run again completely. The numbers are from its last run.

**The old queues fail the new test.** Copies of the final nodes with only the queue size
changed back gave:

| Old queue | Paused node | Samples in that node | Result |
| --- | --- | ---: | --- |
| Ego 5 | Ego | 212 of 241 | No window |
| Detector 10 | Detector | 213 of 241 | No window |

**Eleven deliberate faults in the start rule are caught**, for example no time limit, one
receiver being enough, or ignoring the QoS. At first one was not: nobody checked that the 1 s wait starts again
when a receiver has left and returned. The node did it right, and the test now checks it.

## Review and repeat

Codex repeated the 12 runs. All stamps matched at all five places, with nine correct windows.
Its longest event delay in normal drives was 16.2 ms, its longest window delay 16.9 ms and its
longest recovery 17.4 ms. **One normal drive had an unplanned gap of 354 ms and lost nothing.**
The old odometry queue covered only 250 ms. This is the first time the longer queue met a real
pause.

Codex found two gaps, which are corrected:

1. **A listed receiver did not have to be able to receive.** The source looked only at topic
   and node name. With incompatible QoS or another message type it started, finished and
   reported success, although nothing arrived. I reproduced both cases. Now a receiver counts
   only when its topic has a sender, and when message type, message version and QoS fit every
   sender. Otherwise the source waits and then stops with the reason:

   ```text
   not ready after 30.0 s: /vehicle/odometry ego_state (incompatible QoS)
   ```

   The version check also finds a node that was built with an older form of a message. ROS
   shows no error in that case, as [M2.4B](M2_4B_LESSON.md) found.
2. **The measuring script did not prove that a pause happened.** It now requires a gap of at
   least 1.9 s in the paused node and a recovery time for each of the three nodes.

The measurement was then repeated once on the final version. Again all 12 runs met every limit:

| Longest value | Result |
| --- | ---: |
| Event delay | 6.5 ms |
| Window delay | 9.9 ms |
| Recovery after a pause | 9.1 ms |
| Oldest data used in a normal drive | 57 ms |
| Gap between two samples in a normal drive | 97 ms |

## Ubuntu

[Run 53168001081](https://github.com/hariharan-c1/signals-to-semantics-ros2/actions/runs/53168001081)
passed on Ubuntu 24.04 on 2027-01-01 for `01a936a`: seven packages built, 522 test records,
zero errors or failures, 5 earlier tooling skips. This includes the three pause tests, which
record with rosbag2 and require all 241 stamps everywhere. The time limits and the nine normal
drives are measured on macOS only.

## The start list in use

```bash
ros2 run sts_synthetic_source synthetic_source_node --ros-args --params-file install/sts_synthetic_source/share/sts_synthetic_source/config/cut_in.yaml -p wait_for_subscribers:='["/vehicle/odometry ego_state", "/sts/ego/state event_detector", "/sts/ego/state window_manager", "/sts/events/braking window_manager"]'
```

Without the list the source behaves as in M3.

## Differences from the lesson

1. The source checks the receivers all the time during the 1 s wait, not only at its end. A
   receiver that leaves for a moment is noticed too.
2. The time limit starts again when a complete list becomes incomplete.

## What this does and does not show

- **No loss was observed in the agreed 20 Hz drives and the 2 s pause tests.** This is the
  target that M3 missed. It is not a promise for every load.
- A pause of more than 5 s at 20 Hz, or 1 s at 100 Hz, fills the queue again. The nodes then
  report the loss.
- Why nodes sometimes pause is still unknown.
- The start list shows that a receiver exists and fits. It does not prove that the connection
  works. A receiver that crashes, instead of ending normally, can stay in the list for a while.
  Only the received samples are proof, so the launch test of M4.2 must fail when any required
  receiver misses the first sample.
- Nodes started outside Pixi do not get the transport setting.
- The time limits are measured on macOS only.

## Repeat the measurement

It takes about three and a half minutes. From `sts_ws`:

```bash
pixi run --locked bash
source install/setup.bash
export PYTHONPATH="$PWD/../tools:$PWD/src/sts_window_manager_cpp/test:$PWD/src/sts_synthetic_source/test:$PYTHONPATH"
export DYLD_LIBRARY_PATH="$PWD/install/sts_interfaces/lib:$DYLD_LIBRARY_PATH"
export WINDOW_PROBE="$PWD/build/sts_window_manager_cpp/window_probe"
capture="$(mktemp -d)"
python -B src/sts_synthetic_source/test/measure_scenes.py "$capture/run"
```
