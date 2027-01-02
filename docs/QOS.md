# QoS Policy

**Status:** Principles approved; the `/sts/ego/state` M1 profile is implemented and
cross-language verified. The M2.1 `/vehicle/odometry` subscription profile is
approved below and implemented locally in M2.2B; M2.2D verified Best Effort and
Reliable publisher compatibility on macOS and Ubuntu 24.04 CI. M2.3C braking and M2.4B window endpoints are approved below. Other per-topic profiles remain unfinalized.

QoS must follow data semantics and be validated in tests. Profiles must not be
selected blindly or copied across every topic.

## Approved principles

- High-rate sensor streams may prioritize freshness with Best Effort, shallow
  queues, and Keep Last where appropriate.
- Important event and semantic outputs should prioritize delivery with Reliable and
  Keep Last.
- Exact queue depths and other policies require measurement and integration testing.
- Producer and consumer profiles must be compatibility-tested.

## Preliminary topic classification

| Topic group | Delivery priority | Approved direction | Unresolved before implementation |
| --- | --- | --- | --- |
| Images, point clouds, high-rate sensor streams | Freshness | Best Effort where appropriate; Keep Last; shallow queue | Exact profile and depth per topic |
| IMU | Timely state | Select by source and consumer semantics | Reliability, depth, and loss behavior |
| `/vehicle/odometry` subscription | Timely streaming state; freshness | KEEP_LAST; depth 100 since [M4.1](#approved-m41-queues-and-transport), 5 before; BEST_EFFORT; VOLATILE; remaining policies default | Implemented in M2.2B; M2.2D compatibility tests passed on macOS and Ubuntu 24.04 CI |
| `/tf` and `/tf_static` | Transform correctness | Follow established TF2 semantics | Approved for M4.3 |
| `/sts/ego/state` | Timely normalized ego state | Reliable; Keep Last; depth 10; Volatile | None for M1: implementation and cross-language compatibility verified on macOS and Ubuntu CI |
| `/sts/actors/tracked` publication | Timely world model | Reliable; Keep Last; depth 10; Volatile | Approved and verified on macOS and Ubuntu 24.04 CI (M3). Review the depth at M4 with recordings |
| Actor risk | Timely physical output | To be specified | Reliability, depth, and overload behavior |
| `/sts/events/braking` | Delivery | Reliable; Keep Last; depth 10; Volatile | M2.3C/D DDS and cross-language verification passed on macOS and Ubuntu 24.04 CI |
| Frozen scenario windows | Delivery | Reliable; Keep Last; depth 16; Transient Local | M2.4B DDS and cross-language verification passed on macOS and Ubuntu 24.04 CI |
| Rankings, evidence, and semantics | Delivery | Reliable and Keep Last direction | Depth, durability, and duplicate handling |
| `/sts/visualization/markers` | Freshness | Reliable; Keep Last; depth 10; Volatile | Approved for M4.3. Without RViz2 the markers go nowhere and nothing waits |

“Direction” is not a complete QoS contract. No topic is **Implemented** until the
exact profile is recorded alongside its interface and verified.

## Approved M1 topic profile

The following profile is part of the approved `EgoState v1` contract:

| Topic | Reliability | History | Depth | Durability | Status |
| --- | --- | --- | --- | --- | --- |
| `/sts/ego/state` | Reliable | Keep Last | 10 | Volatile | **Implemented and cross-language verified** |

The M1 publisher and subscriber must use compatible QoS settings, and the profile
must be verified as part of cross-language communication testing before the topic is
reported as implemented.

## Approved M2.1 Odometry subscription profile

**Status:** Approved specification; implemented locally in M2.2B; M2.2D runtime
compatibility verified on macOS and Ubuntu 24.04 CI.
This is the `ego_state` node's subscription to `/vehicle/odometry` using
`nav_msgs/Odometry`, not a mandate to change the source publisher's QoS.

| Policy | Approved value |
| --- | --- |
| History | KEEP_LAST |
| Depth | 5; 100 since [M4.1](#approved-m41-queues-and-transport) |
| Reliability | BEST_EFFORT |
| Durability | VOLATILE |
| Deadline / lifespan / liveliness | Defaults; no overrides |

Implementation should use the semantics of `rclcpp::SensorDataQoS()`. The
[Jazzy SensorDataQoS declaration](https://github.com/ros2/rclcpp/blob/jazzy/rclcpp/include/rclcpp/qos.hpp)
and [sensor-data profile](https://github.com/ros2/rmw/blob/jazzy/rmw/include/rmw/qos_profiles.h)
define this policy combination. No new deadline, lifespan, or liveliness constants
are selected here.

Odometry is timely streaming state, so freshness is prioritized. Under ROS 2
requested/offered reliability rules, a BEST_EFFORT subscription is compatible with
both BEST_EFFORT and RELIABLE publishers, assuming all other policies are
compatible. Reliability compatibility alone does not guarantee a connection or
lossless delivery; see the [ROS 2 Jazzy QoS compatibility documentation](https://repo.test.ros2.org/en/jazzy/Concepts/Intermediate/About-Quality-of-Service-Settings.html).

| Publisher offers | Subscription requests | Reliability compatible? |
| --- | --- | --- |
| BEST_EFFORT | BEST_EFFORT | Yes |
| RELIABLE | BEST_EFFORT | Yes |

M2.2D integration tests verify endpoint settings and actual reception from
both publisher profiles, with the other policies held compatible. They must check
accepted-sample outputs, not only node startup, and must not assume Best Effort is
lossless. The complete [M2.1 test matrix](tasks/M2_STREAMING_VEHICLE_CORE.md#m21-deterministic-test-matrix)
also separates callback-delay invariance from delivery loss.

Measured on 2026-11-01 (macOS arm64, RoboStack Jazzy): ROS graph introspection
reports discovered endpoint reliability and durability, but reports history as
UNKNOWN and depth as 0. M2.2D therefore asserts BEST_EFFORT/VOLATILE input and
RELIABLE/VOLATILE output through discovery; KEEP_LAST depths 5 and 10 are
verified by source review of `rclcpp::SensorDataQoS()` and `rclcpp::KeepLast(10)`.

The `/sts/ego/state` output remains Reliable, Keep Last, depth 10, Volatile with
unchanged `EgoState v1` semantics. M1 verification evidence remains unchanged.

## Approved M2.3C braking endpoints

| Endpoint | Reliability | History | Depth | Durability |
| --- | --- | --- | ---: | --- |
| `event_detector` subscription to `/sts/ego/state` | Reliable | Keep Last | 10; 100 since [M4.1](#approved-m41-queues-and-transport) | Volatile |
| `event_detector` publication to `/sts/events/braking` | Reliable | Keep Last | 10 | Volatile |

Deadline, lifespan and liveliness use defaults. Start recorders and consumers before
input. Reliable DDS supports retransmission within bounded middleware history.
Volatile messages reach matched consumers as events arrive. The detector uses only
delivered observations, with its own separate bounded history. Verify compatibility,
discovered settings and actual C++/Python event exchange in M2.3C.

The [local verification](engineering-notes/M2_3C_ROS_ADAPTER.md#cli-lab)
confirmed Reliable and Volatile for both endpoints and actual cross-language
exchange. Discovered remote history is UNKNOWN on the local DDS environment.
The executable specifies Keep Last 10 for both endpoints.

## Approved M2.4B window endpoints

| Endpoint | Reliability | History | Depth | Durability |
| --- | --- | --- | ---: | --- |
| `window_manager` subscription to `/sts/ego/state` | Reliable | Keep Last | 100 | Volatile |
| `window_manager` subscription to `/sts/events/braking` | Reliable | Keep Last | 10 | Volatile |
| `window_manager` publication to `/sts/scenario/window` | Reliable | Keep Last | 16 | Transient Local |

The existing publishers do not change. The deeper ego queue keeps every sample during a
pause of up to 1 s at 100 Hz. One `finish` request can publish 16 windows at once, so
consumers of `/sts/scenario/window` must also use a depth of 16. A consumer chooses
Transient Local to receive the last 16 windows of a running node, or Volatile to receive
new ones only. The [lesson](engineering-notes/M2_4B_LESSON.md#5-proposed-qos) holds the
measurements.

## Approved M3 source endpoints

Approved on 2026-12-31 with the [M3 lesson](engineering-notes/M3_LESSON.md#4-the-source-node).

| Endpoint | Reliability | History | Depth | Durability |
| --- | --- | --- | ---: | --- |
| `synthetic_source` publication to `/vehicle/odometry` | Reliable | Keep Last | 10 | Volatile |
| `synthetic_source` publication to `/sts/actors/tracked` | Reliable | Keep Last | 10 | Volatile |

The `ego_state` subscription stays Best Effort, so its link is still Best Effort. Its depth
was 5 and is 100 since [M4.1](#approved-m41-queues-and-transport). Offering Reliable lets a recorder ask for it. The depths are reviewed at M4 with
recordings.

## Approved M4.1 queues and transport

Approved on 2027-01-01 with the [M4 lesson](engineering-notes/M4_LESSON.md) and
[verified](engineering-notes/M4_1_ACCEPTANCE.md) on macOS and Ubuntu 24.04 CI. These values
replace the earlier depths of the two subscriptions. Nothing else in their profiles changes.

| Endpoint | Reliability | History | Depth | Before | Durability |
| --- | --- | --- | ---: | ---: | --- |
| `ego_state` subscription to `/vehicle/odometry` | Best Effort | Keep Last | 100 | 5 | Volatile |
| `event_detector` subscription to `/sts/ego/state` | Reliable | Keep Last | 100 | 10 | Volatile |

The publication to `/sts/events/braking` keeps its depth of 10.

A queue is a time budget: 100 samples cover a pause of 5 s at 20 Hz or 1 s at 100 Hz. Longer
pauses still lose samples, and the nodes report it.

**Transport.** `pixi.toml` sets `FASTDDS_BUILTIN_TRANSPORTS=UDPv4` for everything that runs
through Pixi. With the default shared memory, a paused node lost samples whatever its queue
size. Review this when large camera messages arrive at M11.

## Approved M4.3 visualization endpoints

Approved on 2027-01-02 with the [M4.3 lesson](engineering-notes/M4_3_LESSON.md#5-what-will-be-built).

| Endpoint | Reliability | History | Depth | Durability |
| --- | --- | --- | ---: | --- |
| `odometry_tf` and `scene_markers` subscriptions to `/vehicle/odometry` | Best Effort | Keep Last | 100 | Volatile |
| `scene_markers` subscriptions to actors and ego states | Reliable | Keep Last | 100 | Volatile |
| `scene_markers` subscription to braking events | Reliable | Keep Last | 10 | Volatile |
| `scene_markers` subscription to scenario windows | Reliable | Keep Last | 16 | Volatile |
| `scene_markers` publication to `/sts/visualization/markers` | Reliable | Keep Last | 10 | Volatile |

## QoS validation

Tests should cover:

- `rclcpp`/`rclpy` compatibility for v0.1 communication;
- expected behavior when publishers and subscribers start in different orders;
- loss and freshness under high-rate sensor load;
- queue behavior during slow consumption;
- reliable delivery of important event and semantic outputs;
- replay behavior with rosbag2; and
- observable dropped-message and latency metrics where applicable.

QoS changes that alter the externally visible interface require explicit review and
must not be made silently in one node.
