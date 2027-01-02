# TF Tree

**Status:** Conceptual TF model. The origin of `base_link` is approved since 2026-12-31 (M3)
and the transform from `odom` to `base_link` since 2027-01-02 (M4.3). All other transforms are
Planned.

## Approved conceptual tree

```text
map
└── odom
    └── base_link
        ├── front_camera_link
        │   └── front_camera_optical
        ├── lidar_link
        └── imu_link
```

This tree establishes the intended ownership relationships but does not yet approve
transform publishers, calibration values, axis conventions beyond standard ROS
message expectations, or the normalized calculation frame.

## Required invariants

- Every spatial value has explicit frame ownership.
- Every message carrying spatial data identifies or inherits an unambiguous frame.
- Sensor observations are transformed into a normalized frame before physical risk
  calculations.
- Transform timestamps must be compatible with the sensor or actor observation
  being processed.
- Replay, CARLA ground truth, and perception must obey the same downstream frame
  contract.
- Missing, stale, or unavailable transforms must be handled explicitly rather than
  silently treating coordinates as if they share a frame.

## base_link origin

Approved on 2026-12-31 with the [M3 lesson](engineering-notes/M3_LESSON.md#where-exactly-is-our-car).
The origin is on the ground below the middle of the **rear axle**. The axes follow the ROS
convention: x forward, y left, z up. The synthetic ego vehicle reaches 3.75 m forward and
0.75 m back from there.

Actors in `ActorStateArray` are described in this frame, so `base_link` is the normalized
frame for distances to other road users.

## Transform from odom to base_link

Approved on 2027-01-02 with the [M4.3 lesson](engineering-notes/M4_3_LESSON.md#1-why-tf2).

- The only owner is the node `odometry_tf` in `sts_visualization_cpp`.
- It copies position and rotation from `/vehicle/odometry` and keeps **the stamp of the
  message**. It calculates nothing.
- It rejects odometry with a frame other than `odom`, a child frame other than `base_link`, a
  malformed stamp, a value that is not finite, or a rotation that is not normalized.
- A setting can put a prefix before both names, such as `left/odom`. This is only for showing
  two recordings in one picture. The frame `world` exists only there too.
- `map` is not published.

## Expected frame roles

- `map`: conceptual global frame at the top of the initial tree.
- `odom`: locally continuous odometry frame beneath `map`.
- `base_link`: ego-vehicle body frame.
- `front_camera_link`: physical front-camera frame.
- `front_camera_optical`: optical frame used by camera projection.
- `lidar_link`: LiDAR sensor frame.
- `imu_link`: IMU sensor frame.

Apart from `base_link`, the descriptions above state conceptual roles only. Other exact
origins, orientation conventions, static extrinsics, transform authority, and any
other frame that a risk computation uses must be specified and
tested before implementation.

## Validation plan

When TF2 enters scope in M4, validation should include:

- tree connectivity and single-parent checks;
- timestamp and transform-availability behavior;
- known-point transformations with numerical tolerances;
- camera optical projection consistency;
- replay determinism; and
- equivalent downstream actor coordinates for GT and perception inputs that
  describe the same physical state.
