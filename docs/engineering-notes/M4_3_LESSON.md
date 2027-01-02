# M4.3 — See the scenes with TF2 and RViz2

**Status:** Proposed and approved by the product owner on 2027-01-02, for local work only.
Committing and pushing need a separate approval. The [results](M4_3_ACCEPTANCE.md) list the
small differences.

So far we know from numbers that the cut-in works. M4.3 makes it visible. The goal is one
picture: the cut-in and the braking without a cut-in side by side. Our car moves the same in
both, and only the other car takes a different path.

All trial results below come from throwaway scripts outside the repository. They ran on macOS
arm64 on 2027-01-02 and used recordings of M4.2. They are not acceptance evidence. I could not
take a picture of the trial window, so **nobody has judged yet how it looks.**

## Decisions at a glance

| Question | Proposal | Main alternative |
| --- | --- | --- |
| Who publishes the transform from `odom` to `base_link`? | One small new node, and nobody else | The ego-state node |
| Who draws? | A second new node in C++ that publishes markers | A plugin for RViz2 |
| How many new packages? | One, `sts_visualization_cpp`, as planned in V2 | Put it into `sts_bringup` |
| How do you look at a recording? | One command that shows one or two recordings. It calculates nothing new. | Only during a replay |
| What is shown of the brake? | What the detector reported, when it reported it | Red lights as soon as we slow down |
| When does the window close? | When you close it | When the scene ends |

## 1. Why TF2?

The other car is described from our own car, in `base_link`. That is right for distances but
wrong for a picture of the road: a parked car would seem to drive backwards. For a picture we
need the fixed road frame, `odom`.

TF2 is the part of ROS that knows how frames lie to each other **at each moment**:

```text
odom (road)
└── base_link (our rear axle)
```

A node publishes where `base_link` is in `odom`. Everybody else can then ask: where was this
point, given in `base_link` at 4.0 s, on the road at 4.0 s?

**The moment matters.** At 15 m/s our car moves 0.75 m between two samples. With the transform
of the next sample every position would be 0.75 m wrong.

### Proposal

A node `odometry_tf` reads `/vehicle/odometry` and publishes the transform with **the stamp of
the message**. Position and rotation are copied, not calculated.

- It is the only owner of this transform. Two owners would make the picture jump.
- The ego-state node stays as it is. It deliberately ignores the pose.
- `map` and the sensor frames of [TF_TREE.md](../TF_TREE.md) stay planned. Nothing needs them yet.
- Odometry with other frame names or a broken rotation is rejected with a warning.

## 2. What is drawn

A node `scene_markers` publishes `/sts/visualization/markers` (`visualization_msgs/MarkerArray`),
the topic that V2 planned. RViz2 shows such markers without any plugin.

| Shown | Source | Rule |
| --- | --- | --- |
| Our car, blue | Odometry, and its size from a setting | Box from 0.75 m behind to 3.75 m ahead of the rear axle |
| Other cars, orange, with their number | Actor list | Size, heading and speed arrow only when their flag is valid |
| Path of each car | Past positions in `odom` | The last 30 s |
| Our speed | `EgoState` | In km/h, only when valid |
| Brake, red line on the road | `BrakeEvent` | From its start to its end, drawn **when the event arrives** |
| Window, text | `ScenarioWindow` | Number, complete or not, and number of samples |
| Lane lines, grey | A setting | **Only a drawing aid.** No message contains lanes. |

**Why does the brake appear so late?** Our car slows down from 4.0 s, but the detector confirms
the brake at 5.95 s. The red line therefore appears at 5.95 s and then covers 4.10 to 5.70 s.
Drawing it earlier would look better and would be wrong: the picture would show knowledge that
the system did not have.

A car that disappears from the actor list disappears from the picture. An empty list removes
all of them.

## 3. Commands

Look at a recording:

```bash
ros2 launch sts_bringup view.launch.py recording:=recordings/FOLDER
```

Compare two recordings in one window:

```bash
ros2 launch sts_bringup view.launch.py recording:=recordings/FOLDER_A compare:=recordings/FOLDER_B
```

Watch a live scene. Start this first, then the scene in a second terminal:

```bash
ros2 launch sts_bringup view.launch.py
```

The command ends when you close the window. `scene.launch.py` and `replay.launch.py` do not
change, so the picture can never disturb their result or their exit code. (Since the
[first Ubuntu run](M4_3_ACCEPTANCE.md#the-first-ubuntu-run) `scene.launch.py` can wait for the view
with `view:=true`. Then a missing view ends the scene with an error.)

### How two recordings fit into one window

Both scenes start together and keep the same distance in time from their own start. Each gets
its own names, `left/odom` and `right/odom`, and lies 12 m beside the other (32 m since
the [first picture](M4_3_ACCEPTANCE.md#the-picture)):

```text
world (only for the picture)
├── left/odom
│   └── left/base_link
└── right/odom
    └── right/base_link
```

In the trial this worked with the **original, different stamps** of both recordings. TF2 looks
up each car at its own time. At the three moments that I checked in each scene, the position
in TF2 and in the odometry were equal.

The normal rosbag2 player cannot do this. Two players would have the same name and the same
services, and they would not start together. A small Python program, `play_recordings`, reads
the recordings and sends all five topics under `left` and `right`. My trial script did the same
in about 12 s for a 12 s scene.

## 4. Time

**No simulated clock.** RViz2 and TF2 use the stamps in the messages. Old stamps of a recording
worked in the trial without an error message. `/clock` is not needed yet.

**A new window for each view.** I sent the same 12 s of transforms twice to one TF2 memory. In
the second round the first 2 s were ignored, because TF2 keeps 10 s and trusts the newer data.
With a fresh start this cannot happen.

**Live scenes one after the other are fine,** because their stamps move forward. When the time
jumps by more than 1 s, `scene_markers` removes the old paths and starts again.

**The picture waits for the matching transform.** A position and its transform arrive in any
order. `scene_markers` uses the message filter of TF2, which holds a message until its moment
is known, for 1 s at most. Then it drops the message with a warning.

## 5. What will be built

| Place | Change |
| --- | --- |
| `sts_visualization_cpp` (new, C++) | `odometry_tf`, `scene_markers`, settings, tests |
| `sts_bringup` | `view.launch.py`, `play_recordings`, one RViz2 file for one scene and one for two |
| CI workflow | The new package joins the build and the tests |
| Documents | `TF_TREE.md`, `QOS.md` and `ROS_INTERFACE_SPEC.md` before the code; results, a picture and the handoff after it |

| Topic | Reliability | History | Durability |
| --- | --- | --- | --- |
| `/tf` | The standard profile of TF2 | | |
| `/sts/visualization/markers` | Reliable | Keep last 10 | Volatile |

Inputs use the profiles of their publishers with a queue of 100, like the other nodes. The four
existing M2 and M3 nodes, all messages and their queues stay as they are.

Not included: risk, ranking and scores (M5), TF for sensors, `/clock`, video files, and a
picture of the road from real maps.

## 6. Tests and acceptance

The limits are fixed before the measurement. A missed limit is reported and explained, not
changed or repeated until it passes.

**Automatic, on macOS and Ubuntu.** CI has no screen, so these tests check messages, not pixels.

1. For all 241 samples of each scene the transform equals the odometry within `1e-9`, with the
   same stamp. `base_link` has exactly one parent.
2. The other car, transformed to `odom`, ends at 0.0 m sideways in the cut-in and stays at
   3.5 m in the other two scenes. Every sample matches the reference within `1e-9`.
3. Known points, also with a rotated car, are transformed correctly.
4. Each marker has the right place, size, colour and frame. Invalid size, heading or speed is
   not drawn as if it were known.
5. The red line never appears before the event was confirmed, and then covers exactly its
   start and end. In `quiet_road` it never appears.
6. A vanished car is removed. A time jump clears the paths. The stored path stays limited.
7. A missing transform gives a warning and no wrong picture.
8. Two recordings are shown with separate names and start together within 50 ms.
9. With the view running, a live scene still delivers all 241 samples to all M2 nodes, and its
   replay is equal.
10. All earlier tests pass without new skips.

**Judged by you on this Mac.** This needs eyes, so it is your check:

| Look for | Yes or no |
| --- | --- |
| Both cars stand on the road and point forward | |
| In `cut_in` the other car moves into our lane, smoothly | |
| The red line appears shortly after the brake, not during it | |
| In the double view our two cars stay level with each other | |
| You can tell the two scenes apart within a few seconds | |

**Measured on this Mac, without a limit:** processor time and memory of RViz2. In the trial it
was about 9 % of one core and 190 MB.

As a last check I will break the nodes on purpose, for example with the transform of the next
sample, and confirm that a test fails each time.

## 7. What M4.3 will not show

- **Relevance.** You will see that one car cuts in. The system itself does not know it yet.
  That is M5.
- **Cause.** The picture shows a brake after a cut-in. It does not prove why we braked.
- **Lanes.** The grey lines are a drawing. No part of the system can detect them.
- **Correct pixels.** Tests check the messages. Only you can check the picture.

After M4.3, M4 is complete. Then the pull request into `main` follows, and version `v0.4.0`.

## 8. Your part

The place of our own box is a small C++ function. `base_link` is at the rear axle, but RViz2
draws a box around its centre. From the distances to the front and back, 3.75 m and 0.75 m,
you calculate the centre and the length. It is about five lines. I would prepare the function
and its tests, and you write the body. This is optional.

## Self-check

1. Why does a parked car move in `base_link` but not in `odom`?
2. The red line appears at 5.95 s, although we brake from 4.0 s. Is that an error?
3. Why must the transform have the stamp of the odometry and not the current time?

**Answers.** In `base_link` everything is seen from our moving car. No, it shows the moment when
the system knew it. Otherwise a position would be combined with the place of our car at another
moment.
