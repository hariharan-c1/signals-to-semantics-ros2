# M4.3 — Results: see the scenes with TF2 and RViz2

**Status:** Built and tested on macOS arm64 on 2027-01-02 by Claude Code, under the approved
[M4.3 lesson](M4_3_LESSON.md). Accepted by the product owner the same day, after [three rounds
with the picture](#the-picture). Publishing on `feat/launch-replay-visualization` is approved. The
**first Ubuntu run failed in one test**. The [correction](#the-first-ubuntu-run) is tested on macOS
and approved for publishing. Its Ubuntu run is pending.

## How to use it

Start once in `sts_ws`, as for [M4.2](M4_2_ACCEPTANCE.md#how-to-use-it). `FOLDER` is the name of
a recording.

Two recordings side by side:

```bash
ros2 launch sts_bringup view.launch.py recording:=recordings/FOLDER_A compare:=recordings/FOLDER_B
```

One recording, here at half speed:

```bash
ros2 launch sts_bringup view.launch.py recording:=recordings/FOLDER rate:=0.5
```

A live scene. Start the view in one terminal and the scene in a second one:

```bash
ros2 launch sts_bringup view.launch.py
```

```bash
ros2 launch sts_bringup scene.launch.py scene:=cut_in view:=true
```

With `view:=true` the scene waits for the view. Without it the view can miss the beginning.

The command ends when you close the window. To see a recording again, start it again. In the
window you can turn the view with the left mouse button and zoom with the wheel.

| In the picture | Meaning |
| --- | --- |
| Blue box and blue line | Our car and its path |
| Orange box, yellow arrow and orange line | The other car, its speed over ground and its path |
| Red line on the road | A brake, drawn when the detector has confirmed it |
| White text beside the road | The brake and the window |
| Text behind our car | The folder name of the recording |
| Grey lines | Lanes, only as a drawing aid |

## What was built

| Part | Content |
| --- | --- |
| `sts_visualization_cpp` (new, C++) | `odometry_tf` owns the transform from `odom` to `base_link`. `scene_markers` draws. |
| `sts_bringup` | `view.launch.py`, `play_recordings` and two window layouts |
| CI workflow | The new package joins the build and the tests |

The M2 and M3 nodes, all messages and their queues are unchanged.

## Tests

| Package | Records | Failures or errors | Skips |
| --- | ---: | ---: | ---: |
| Six packages of M1 and M2 | 352 | 0 | 5, the known cppcheck ones |
| `sts_synthetic_source` | 172 | 0 | 0 |
| `sts_visualization_cpp` | 58 | 0 | 0 |
| `sts_bringup` | 100 | 0 | 0 |
| **Total** | **682** | **0** | **5** |

All nine packages were run completely. This was also the first complete run in the new folder
of the repository. After more tests and the improvements below, `sts_visualization_cpp` and
`sts_bringup` were run again completely, and `sts_bringup` once more after the correction below.

| Checked in the messages | Result |
| --- | --- |
| The transform equals the odometry in all 241 samples of each scene, with the same stamp | Met within `1e-9` |
| Both cars are at the reference place on the road in every sample | Met within `1e-9` |
| The other car ends at 0.0 m sideways in `cut_in` and stays at 3.5 m otherwise | Met |
| The red line never appears before the confirmation and covers 4.10 to 5.70 s | Met |
| Two recordings start together within 50 ms under their own names | Met |
| With a live view every M2 node gets all 241 samples, and the replay is equal | Met |

**Ten deliberate faults are caught.** At first the most important one was not: using the newest
transform instead of the matching one. In all tests the matching transform was also the newest.
A new test sends a late actor list while newer transforms are known.

My first fault check was wrong too. It also failed for an unchanged copy. Now the unchanged
copy has to pass first.

## The first Ubuntu run

[Run 53316797989](https://github.com/hariharan-c1/signals-to-semantics-ros2/actions/runs/53316797989)
for `5f1ce99` failed on 2027-01-02: 681 records, one failed test. The live view had drawn 228 of 241
samples of both cars. All M2 nodes and the recording had all 241, and the replay was equal.

**Most likely cause: the scene started before the view was connected.** It waited for the M2 nodes
and the recorder, but not for the view. On macOS a view that joined late missed the first 23 samples
of our car and the first 24 of the other car. A view that paused for about 0.65 s in the middle
missed none. This is not proven for Ubuntu, because the log does not say which samples were missing.

Corrected:

1. `scene.launch.py` has the option `view:=true`. The scene then also waits for both drawing nodes.
   Without the option nothing changes.
2. The failed test uses the option and still requires all 241 samples.
3. Its error message now lists the missing samples.
4. A new test starts the view last. It fails when the option is left out.

If no view appears within `wait_timeout_s`, the scene ends with exit code 1 and names the view.

## Measured

While two recordings were shown, RViz2 used 17 to 19 % of one processor core at 30 pictures per
second and 24 to 27 % at 60, and about 210 to 230 MB. At 30 pictures per second the two
drawing nodes used about 2 to 3 % each and the two transform nodes below 1 % each.

## The picture

CI has no screen, and I could not take a picture of the window. The product owner sent one of the
last moment of the comparison on 2027-01-02. It showed the right scenes: the path of the other
car bends into our lane in one and stays in its own lane in the other. Three things were then
improved:

1. Each road has a title, the folder name of its recording. The scene name still is in no message.
2. The roads lie 32 m apart instead of 12 m, and the text of the window has two lines. Before,
   the texts ran across the other road.
3. The lanes accompany the whole stored path. Before, they ended 60 m behind our car.

The product owner then sent a second picture and found two more points:

1. **The red line was missing on one road.** It lay only 2 cm above the blue path. At 100 m RViz2
   could separate heights of 6 cm at best and mixed the colours. The line now lies 30 cm above the
   path and is wider, and a setting of the camera separates fractions of a millimetre there. The
   positions had been right, so no test had noticed.
2. **The motion is not perfectly smooth.** RViz2 now draws up to 60 pictures per second instead of
   30. The cars still move in steps of 50 ms, because there are 20 samples per second. At
   `rate:=0.5` there are only 10 new positions per second. Positions in between would be invented,
   so they are not drawn.

The cars drive towards the viewer, so that the whole past stays visible. The first recording is on
the left of the screen.

With a third picture the product owner **accepted the view and M4.3 on 2027-01-02**. It shows both
red lines, readable titles and texts, the bend of the other car into our lane on the left road, and
its straight path on the right one.

## Differences from the lesson

1. **All shapes are sent in the road frame.** The node calculates the places with TF2. RViz2
   then cannot show a car at a wrong place because its own transform arrived late.
2. **An actor without a valid size or heading is drawn as a ball** of 1 m. A box would claim
   more than we know.
3. **The node counts late actor lists itself.** The TF2 filter of this ROS version drops them
   without telling the node.
4. **Two more arguments:** `rate` for the speed and `rviz:=false` for drawing without a window,
   which the tests use.

## Limits

- `view:=true` waits for the drawing nodes, not for the window of RViz2. The paths still show the
  whole past once the window is open.
- A recording plays once. There is no pause, no repeat and no slider.
- The picture shows what happens. It does not yet say which car matters. That is M5.
- Straight, flat road and one other car. Everything is synthetic.
- The time limits of M4.1 were not measured again, because iCloud still kept the computer busy.
