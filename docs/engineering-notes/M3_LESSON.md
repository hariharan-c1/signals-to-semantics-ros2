# M3 — A synthetic cut-in and two control scenes

**Status:** Proposed on 2026-12-28 and approved completely by the product owner on
2026-12-31, including the 3 s lane change and version 1 without uncertainty values. The
approval covers local work only. Committing and pushing need a separate approval. The
[results](M3_ACCEPTANCE.md) include the few differences from this text.

M2 can follow our own car, find a brake and freeze a window. It knows nothing about other
cars, and its input came from test scripts. M3 adds a small ROS node that plays a traffic
scene, and the message that describes other cars.

The numbers in sections 1 and 2 come from a throwaway script outside the repository. It
fed the scenes to the compiled M2 cores on macOS arm64 on 2026-12-28, without ROS. They
helped to choose the proposal. They are not acceptance evidence.

## Decisions at a glance

| Question | Proposal | Main alternative |
| --- | --- | --- |
| Which scenes? | Cut-in, quiet road, braking without a cut-in (decided) | Two scenes, as V3 names them |
| How fast is the lane change? | 3 s, from 2.5 s to 5.5 s | 2 s, as first sketched in chat |
| In which frame are other cars described? | `base_link`, the frame of our own car | `odom`, the fixed road frame |
| Is their speed relative to us? | No. Speed over ground, along our axes. | Relative speed |
| What about uncertainty? | Not in version 1. Each optional value has a validity flag. | Add standard deviations now |
| Which language? | Python, one new package `sts_synthetic_source` | C++ |
| Which time do the messages carry? | Start time of the run plus exact 50 ms steps | A fixed start time, equal in every run |

## 1. The three scenes

All scenes last 12 s at 20 Hz, which is 241 samples including both ends. The road is
straight and flat. Our car stays in the middle of its lane.

| | 1. `cut_in` | 2. `quiet_road` | 3. `braking_without_cut_in` |
| --- | --- | --- | --- |
| Our car | 15 m/s, brakes at 2.5 m/s² from 4.0 to 5.6 s, then 11 m/s | 15 m/s | As in scene 1 |
| Other car | 12 m/s forward, starts 25 m ahead in the left lane, moves into ours | The same, but stays in its lane | As in scene 2 |

Each control scene has its own purpose:

- **Scene 2** catches a system that invents events.
- **Scene 3** catches a system that says "we braked, so someone cut in".

V3 names a cut-in and one negative control. Scene 3 is a second negative control, added by
the product owner on 2026-12-28.

### Motion as formulas

With `t` in seconds from the start of the scene and `d = clamp(t - 4.0, 0, 1.6)`:

- Our speed while braking and after it is `15 - 2.5 d`.
- The other car is at `31 + 12 t` along the road. Section 3 explains the 31 m.
- With `u = clamp((t - 2.5) / 3, 0, 1)`, its sideways position in the cut-in is
  `3.5 (1 - 10 u³ + 15 u⁴ - 6 u⁵)`. It starts and ends smoothly.

Every position and speed is calculated from `t`, not added up step by step. Rounding errors
therefore cannot grow.

### Reference values for scene 1

| Time | Our speed | Gap | Other car, sideways | What happens |
| ---: | ---: | ---: | ---: | --- |
| 0.0 s | 15.00 m/s | 25.00 m | 3.500 m | Both drive steadily |
| 2.5 s | 15.00 m/s | 17.50 m | 3.500 m | Lane change starts |
| 4.0 s | 15.00 m/s | 13.00 m | 1.750 m | Its centre crosses the line and we start to brake |
| 5.2 s | 12.00 m/s | **11.20 m** | 0.030 m | Smallest gap, equal speeds |
| 5.5 s | 11.25 m/s | 11.31 m | 0.000 m | Lane change finished |
| 5.6 s | 11.00 m/s | 11.40 m | 0.000 m | Braking ends |
| 12.0 s | 11.00 m/s | 17.80 m | 0.000 m | Scene ends |

"Gap" is the free space from our front bumper to the rear bumper of the other car,
measured along the road.
In scene 3 our speed and the gap are the same, but the other car stays 3.500 m to the left.
In scene 2 we catch up with it after 8.33 s and pass in our own lane.

### A correction to the chat draft

The draft had a lane change of 2 s. The smooth curve then needs 5.1 m/s² sideways, which
is closer to an emergency swerve than to normal driving. With 3 s it needs 2.2 m/s², which
is brisk, and with 4 s 1.3 m/s². I propose 3 s. The braking and all gaps stay as agreed.

## 2. What the M2 chain should answer

| | Scenes 1 and 3 | Scene 2 |
| --- | --- | --- |
| Braking events | 1, from 4.10 to 5.70 s, confirmed at 5.95 s | 0 |
| Speed drop | 4.0 m/s, above the threshold | None |
| Windows | 1, from 2.10 to 7.70 s, complete, 113 samples | 0 |

The detector reports the start and end 0.10 s late because it smooths the speed. This is
known from M2.3. The window contains the whole lane change.

**M3 cannot tell scenes 1 and 3 apart by event or window.** `ScenarioWindow v1` holds only
our own car. Only the sideways position in the new stream differs. Adding other cars to the
window and ranking them is M5 work. M3 provides the input and the known answer.

## 3. Proposed messages: `ActorState v1` and `ActorStateArray v1`

Topic: `/sts/actors/tracked`. Types: `sts_interfaces/msg/ActorStateArray` and `ActorState`.

```text
# ActorStateArray
std_msgs/Header header
ActorState[] actors
```

```text
# ActorState
uint8 CLASS_UNKNOWN=0
uint8 CLASS_VEHICLE=1
uint8 CLASS_CYCLIST=2
uint8 CLASS_PEDESTRIAN=3

uint32 track_id
uint8 classification
geometry_msgs/Point position
float64 yaw_rad
geometry_msgs/Vector3 velocity
geometry_msgs/Vector3 size
bool yaw_valid
bool velocity_valid
bool size_valid
```

| Field | Meaning |
| --- | --- |
| `header.stamp` | Source time for which all actors in this message are described |
| `header.frame_id` | `base_link` |
| `actors` | Sorted by `track_id`, each ID at most once |
| `track_id` | Starts at 1 and keeps its meaning during one run of the source |
| `position` | Centre of the actor's box in metres: x forward, y left, z up. Always valid, because an actor without a position is left out. |
| `yaw_rad` | Heading relative to our own, positive to the left, from -π to π |
| `velocity` | Speed **over ground** in m/s, written along our axes. It is not relative speed. |
| `size` | Length, width and height of the box in metres |
| `*_valid` | As in `EgoState v1`: false means the value is a `0.0` placeholder and must not be used |

**An empty list and a missing message are different.** An empty list says "I looked and
nobody is there". No message says "I do not know".

No standard message fits. `vision_msgs/Detection3DArray` has boxes and IDs but no speed.
[ADR-007](../adr/ADR-007-standard-ros-interfaces.md) already allows custom actor messages.

### Why `base_link`

- Risk needs distances from our own car, and here they are simply x and y.
- Perception also measures from the car.
- In `odom` every consumer would need our position too. `EgoState` has none, and TF2 only
  arrives with M4.

The price is that a parked car appears to move backwards towards us in `position`, although
its `velocity` is zero. This is correct and worth remembering.

### Why speed over ground

A parked car then has speed zero, whatever we do. The closing speed is our speed minus
`velocity.x`. This holds on a straight road. In a curve our own turning also matters, and
`EgoState v1` has no turning rate. M5 must handle or exclude that case.

### Where exactly is our car?

[TF_TREE.md](../TF_TREE.md) leaves the origin of `base_link` open, but positions need one. I
propose the usual choice for cars: on the ground below the middle of the **rear axle**.

Our synthetic car reaches 3.75 m forward and 0.75 m back from there. The other car is 4.5 m
long, 1.8 m wide and 1.5 m high. The gap is therefore `position.x - 3.75 - 2.25`, and 25 m
gap means x = 31 m. M5 needs the size of our own car as a setting.

### Uncertainty

[ADR-003](../adr/ADR-003-gt-vs-perception.md) requires a clear rule before this message is
built. The proposed rule: version 1 carries no uncertainty, and a valid value is not a
promise that it is exact. The synthetic source is exact by design. Real perception starts at
M11 and will show which numbers it can deliver. The price is a version 2 at that point, a
full rebuild, and older recordings that need the older version.

## 4. The source node

```text
                      +--> /vehicle/odometry ----> M2 chain ----> event and window
synthetic_source -----+
                      +--> /sts/actors/tracked --> no consumer until M5
```

Package `sts_synthetic_source`, node `synthetic_source`, in Python.

**Why Python?** [ADR-002](../adr/ADR-002-cpp-python-boundary.md) reserves C++ for the
processing nodes. A source at 20 Hz is not time-critical. It also gives you a first real
`rclpy` node beside the C++ ones. As in M2, the motion formulas live in a file without ROS
and the node stays thin.

| Topic | Type | Reliability | History | Durability |
| --- | --- | --- | --- | --- |
| `/vehicle/odometry` | `nav_msgs/Odometry` | Reliable | Keep last 10 | Volatile |
| `/sts/actors/tracked` | `ActorStateArray` | Reliable | Keep last 10 | Volatile |

The ego node still reads odometry with Best Effort, so nothing changes there. The queue
sizes are reviewed at M4 with recordings.

**Odometry** uses `odom` as header frame and `base_link` as child frame. Its pose starts at
zero, so M4 can use it for TF2. The node does not publish TF. Covariances stay zero.

**One time for both.** Each step sends one odometry message and one actor list with exactly
the same stamp. Consumers can match them without guessing.

### Start, repeat and end

| Moment | Behaviour |
| --- | --- |
| Start | Waits until something subscribes to `/vehicle/odometry` and says so once in the log. |
| Time | Takes the ROS time once at the start. Every stamp is that time plus `k × 50 ms`, in whole nanoseconds. |
| Computer is late | Sends the next sample late. It never skips one and never changes a stamp. |
| End | Waits up to 2 s until reliable receivers confirm, logs the number of samples and exits with code 0. |
| Repeat | Start the command again. The stamps move forward, so the running M2 nodes accept them. |

The scene goes on for 6.4 s after the brake, more than the 3 s that
[M2.3E](M2_3E_STANDSTILL_TOLERANCE.md#downstream-implications) recommends. The window closes
by itself. Do **not** call `/window_manager/finish` between two scenes, because the window
node then rejects all later input.

A gap between two runs above 0.25 s gives the known "history reset" warning. Two sources at
the same time are not supported.

### Scenes are data, not code

Each scene is one parameter file: `cut_in.yaml`, `quiet_road.yaml` and
`braking_without_cut_in.yaml`. They contain the same settings, such as speeds, brake times
and sideways shift. You can see with `diff` that scenes 1 and 3 differ only in the lane
change. Changing a number gives a new scene without new code.

All settings are required and read-only, as in the detector. The node refuses to start with
impossible values, for example a brake that would make our car drive backwards.

The expected answers stay in the tests. The node never publishes "this is a cut-in", because
a later stage could then read the solution instead of finding it.

## 5. What will be built

| Place | Change |
| --- | --- |
| `sts_interfaces` | Two new messages. The existing ones do not change. |
| `sts_synthetic_source` (new) | Motion formulas, node, three scene files, tests |
| CI workflow | The new package joins the build and the tests |
| Documents | `ROS_INTERFACE_SPEC.md`, `QOS.md` and `TF_TREE.md` before the code; package map, graph, results and handoff after it |

Not included: launch files, recordings, TF2 and RViz2 (M4), risk, ranking and a window with
other cars (M5), noise, curves, several other cars. The three M2 nodes do not change.

## 6. Tests and acceptance

The limits are fixed before the measurement. A missed limit is reported and explained, not
changed or repeated until it passes.

**Automatic, on macOS and Ubuntu**

1. The formulas match the reference values of section 1 within `1e-9`, using numbers worked
   out separately from the code. Position and speed also agree with each other.
2. The node sends 241 odometry messages and 241 actor lists per scene, with equal stamps
   exactly 50 ms apart and with every field as specified.
3. All three scenes run through the three installed M2 nodes and give the answers of
   section 2, with times exact to the nanosecond relative to the start.
4. Scenes 1 and 3 give the same odometry, event and window apart from the start time, IDs
   and rounding below `1e-9`. Their actor lists differ.
5. Two scenes one after the other work without restarting the M2 nodes.
6. A missing or impossible setting stops the node with a clear error.
7. A C++ program reads the Python actor list correctly, including an empty list and invalid
   fields.
8. All earlier tests pass without new skips.

**Measured on this Mac**

| Measurement | Must hold |
| --- | --- |
| Each scene three times at 20 Hz: nine runs, 2,169 samples per topic | Every sample arrives at all three M2 nodes and at an actor receiver. Six events, six complete windows, none in scene 2. Every window within 250 ms of its closing sample. |
| Time between sent samples | Recorded without a limit |

As a last check I will break the source on purpose, for example with a mirrored sideways
direction, and confirm that a test fails each time.

## 7. What M3 will not show

- **Cause.** The brake is scripted. The scenes cannot prove that the cut-in caused it.
- **A cut-in without a brake.** It still creates no window. A risk trigger is an M5 decision.
- **Realism.** The motion is ideal and free of noise. A perfect result here says little about
  real sensors.

## 8. Your part

One small piece suits you well: the lane-change function, about five lines in the file
without ROS. I would prepare the function, its description and its tests. You write the
formula from section 1 and the tests tell you when it is right. This is optional.

## Self-check

1. A parked car stands ahead while we drive at 15 m/s. What are its `velocity.x` and the
   change of its `position.x` per second?
2. Why is scene 2 alone a weak control?
3. Why does the source not publish the name of the scene?

**Answers.** Zero, and -15 m each second. A system that never reports anything would pass it.
A later stage could read the answer instead of working it out.
