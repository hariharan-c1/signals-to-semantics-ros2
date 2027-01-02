# M4.2 — Results: one command, recording and replay

**Status:** Built and tested on macOS arm64 on 2027-01-01 by Claude Code, under the approved
[M4.2 lesson](M4_2_LESSON.md). Accepted by the product owner on 2027-01-02, who also approved
publishing it on `feat/launch-replay-visualization`. The first Ubuntu run failed, and
the corrected version passed. See [below](#the-first-ubuntu-run). **All agreed limits were met.**

## How to use it

Keep the computer awake and its lid open during a run. Start once in `sts_ws`:

```bash
pixi run --locked bash
```

```bash
source install/setup.bash
```

Play and record a scene. The recording goes to `recordings/` in the current folder:

```bash
ros2 launch sts_bringup scene.launch.py scene:=cut_in
```

Replay it, five times faster if you like. Use the folder name that the first command created:

```bash
ros2 launch sts_bringup replay.launch.py recording:=recordings/cut_in-DATE-TIME rate:=5.0
```

Compare both:

```bash
ros2 run sts_bringup compare_recordings recordings/cut_in-DATE-TIME recordings/cut_in-DATE-TIME-replay-DATE-TIME
```

The other scenes are `quiet_road` and `braking_without_cut_in`. `--show-args` after a launch
file lists all its arguments.

## What was built

| Part | Content |
| --- | --- |
| `sts_bringup` (new) | `scene.launch.py`, `replay.launch.py`, `replay_gate`, `compare_recordings` |
| `sts_synthetic_source` | The start rule moved from the node into shared functions. Its behaviour is the same. |
| CI workflow | The new package joins the build and the tests |

The M2 nodes, messages, topics and queues are unchanged.

## Measured on this Mac

Run once, on battery power, at 21:04 to 21:08:

| Limit | Result |
| --- | --- |
| Nine replays at normal speed equal their live run in all five topics | **Met, 9 of 9** |
| A replay at 1 and 5 times the speed is equal | Met |
| A replay at 20 times the speed (no limit) | Equal too |
| All 241 expected stamps, also the first, in all three nodes and in the recording | Met in all 15 runs |

| | Duration of the command | Size |
| --- | ---: | ---: |
| Live run or replay at normal speed | 15 s | 0.3 MB |
| Replay at 5 times the speed | 5.7 s | 0.3 MB |
| Replay at 20 times the speed | 3.8 s | 0.3 MB |

## Tests

| Package | Records | Failures or errors | Skips |
| --- | ---: | ---: | ---: |
| Six packages of M1 and M2 | 352 | 0 | 5, the known cppcheck ones |
| `sts_synthetic_source` | 172 | 0 | 0 |
| `sts_bringup` | 86 | 0 | 0 |
| **Total** | **610** | **0** | **5** |

All eight packages were run completely. After two more tests and a small correction
`sts_bringup` was run again completely. The numbers are from its last run.

The Mac slept for about two and a half hours during a first full run, because its lid was
closed. I stopped that run and discarded its results. Three older tests had failed in it at
their time limits. In the run that counts, the lid was closed for 2 s. All tests passed.

**25 deliberate faults are caught:** 14 in the new package, for example replaying the old
events, starting the player at once or ignoring a killed node, and 11 in the moved start rule.

## Failures give an error and name the cause

| Case | Exit code | Named cause |
| --- | ---: | --- |
| Misspelled receiver | 1 | The source |
| Detector or recorder killed during a scene | 1 | The killed process |
| Recorder killed while it closes its file | 1 | The recorder |
| Recording folder already exists | 1 | The recorder. The folder is untouched. |
| Nothing to replay | 1 | The player |
| Missing or unknown scene | 1 | The argument, before anything starts |
| Ctrl+C | | No node is blamed and the recording can be read |

After each of these runs no process was left.

## Differences from the lesson

1. **The start rule was moved.** The lesson planned to call the existing function. The waiting
   and the time limit would then have existed twice, so both programs now share them.
2. **A recorder that fails while closing its file also fails the run.** The lesson did not
   mention this case. A node that only does not stop cleanly after a complete run gives a
   warning.
3. **Both launch files have one more argument,** `wait_timeout_s`, with the known 30 s.

## Limits

- **Equal does not mean right.** A replay repeats a mistake exactly. The approved reference
  values are checked separately, in the same tests.
- In one of about 60 starts the replay gate did not see another program for more than 4 s. It
  did not happen again in 50 further starts, half of them under load. The cause is unknown. The
  normal time limit of 30 s leaves room for it. On 2027-01-02 one test start took about 20 s
  longer than usual and then worked. If a start ever fails at 30 s, look here first.
- The comparison is exact on one computer and build. A recording from another computer was not
  tried.
- **Copies from cloud storage.** The generated folders held copies such as `cut_in 2.yaml`, very
  probably made by iCloud, which syncs the `Documents` folder. None was in the source folders or
  in Git. The list of scenes ignores such copies. See [the move](#the-move-out-of-icloud).
- Log files of `ros2 launch` collect in `~/.ros/log`. Recordings are not deleted either.
- All recordings hold synthetic scenes.

## The first Ubuntu run

[Run 53304704702](https://github.com/hariharan-c1/signals-to-semantics-ros2/actions/runs/53304704702)
for `8c21b4d` on 2027-01-02 failed: 609 test records, 5 failed test cases, three causes.

| Cause | Failed cases | Correction |
| --- | ---: | --- |
| The tests look for a process by its command line. Ubuntu very probably cut the long lines. | 3 | Ask `ps` for the full lines |
| A test of M2.4B sent 101 samples into a paused node with a queue of 100, because it counted both ends of the pause. One was lost. | 1 | Send exactly 100 |
| After a complete replay the ego node did not stop within 15 s and was killed. The new rule then failed the whole run. | 1 | Only the recorder has to stop cleanly. For a node the launch prints a warning. |

**Why the ego node did not stop is unknown.** On macOS 306 of 306 stops took less than 0.3 s.
The replay itself was complete. If the warning appears more often, it needs its own
investigation.

The corrections passed on macOS on 2027-01-02: all tests of `sts_bringup` and
`sts_window_manager_cpp`, and four deliberate faults in the corrected rule.

[Run 53307569264](https://github.com/hariharan-c1/signals-to-semantics-ros2/actions/runs/53307569264)
passed on Ubuntu 24.04 on 2027-01-02 for `a353fd3`: eight packages built, 610 test records,
zero errors or failures, 5 earlier tooling skips. No node had to be killed in it.

## The move out of iCloud

On 2027-01-02 the product owner moved the repository from `Documents` to the home folder. The
Pixi environment and the build still contained the old path and did not start. `.pixi`,
`sts_ws/build` and `sts_ws/install` were deleted and created again with the same lockfile. All
eight packages were built, and a scene and its replay were equal. The full tests passed in
the new folder later that day, with M4.3.

**The M4.1 measurement missed its time limits once that day.** It was run while the sync program
of iCloud used about one processor core and the load was between 6 and 18:

| | Result |
| --- | --- |
| All 241 stamps in all nodes and in the recording | Met in all 12 runs |
| Normal drives with a gap above 250 ms in a node | 7 of 9. In the two measurements of 2027-01-01 it was 0 of 18. |
| Longest gap | 9.0 s in one drive, while the source never waited longer than 0.7 s |
| Event and window within 250 ms | **Missed in that drive:** 3.7 s and 2.0 s |

A busy computer makes the nodes pause, and nothing was lost. Whether iCloud caused the earlier
pauses is not proven, because a build had also just finished. The measurement is to be repeated
on a calm computer.

## Repeat the measurement

It takes about four minutes. From `sts_ws`:

```bash
pixi run --locked bash
source install/setup.bash
export PYTHONPATH="$PWD/../tools:$PWD/src/sts_window_manager_cpp/test:$PWD/src/sts_synthetic_source/test:$PWD/src/sts_bringup/test:$PYTHONPATH"
export DYLD_LIBRARY_PATH="$PWD/install/sts_interfaces/lib:$DYLD_LIBRARY_PATH"
capture="$(mktemp -d)"
python -B src/sts_bringup/test/measure_replays.py "$capture/run"
```
