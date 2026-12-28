# M2.3C local ROS adapter verification

**Versioned input contract.** The experiments below used strict zero tolerance.
[M2.3E](M2_3E_STANDSTILL_TOLERANCE.md) amends the input domain and startup
configuration. Add `standstill_tolerance_mps: 0.10` to ros__parameters for
signed standstill measurements down to −0.10 m/s inclusive. Use `0.0`
for the historical domain. Both settings require an explicit read-only
double. Values below the limit leave accepted history intact. Preserve
signed velocities in conditioning, boundaries and raw medians.

The [approved contract](M2_3C_LESSON.md) governs this implementation.
The installed `event_detector_node` subscribes to `EgoState v1`, owns one
M2.3B `BrakingDetector` and emits `BrakeEvent v1` on
`/sts/events/braking`. Both endpoints use Reliable, Keep Last 10, Volatile.
The adapter passes validated velocity and integer source time to the core.
Gap closure is indicated by the change in core gap count during the same
serialized callback. Optional quantities use explicit flags and zero placeholders.
Node startup requires the ten double probes; duration conversion rounds to
integer ns with range checks and the core validates the resulting configuration.
All ten probes are read-only after construction. The installed development
file is selected explicitly.

## Installed-node verification

The [Python fixture](../../sts_ws/src/sts_event_detector_cpp/test/test_event_detector_node_integration.py)
launches installed executables in separate ROS domains with bounded discovery,
per-source-stamp debug acknowledgement, bounded shutdown and temporary logs.
It sends one observation at a time and compares each candidate with the pure
C++ probe using 1e-9 absolute tolerance, exact stamps, flags and IDs.

| Case | Delivered result |
| --- | --- |
| Direct EgoState fixture | 219 accepted observations, 7 rejected inputs and 5 candidates in one run |
| Negative epoch | Event 1 starts −0.95 s, ends −0.60 s, confirmed −0.35 s as sec −1, nanosec 650000000 |
| Inclusive merge boundary | No event at end + 200 ms, including after rejected inputs; first later valid sample closes |
| Evidence mapping | Above/equal, below (0.75 m/s), unavailable post, above/equal on gap with valid post, unavailable pre |
| Rejection | Wrong frame, malformed nanosec, duplicate stamp, invalid flag, negative, NaN and infinite velocity; warning for each, identical candidates to core |
| Parameter services | All ten values read back correctly; all ten changes rejected and configured values preserved |
| Invalid startup | 14 cases including absent file, wrong numeric type, sign, nonfinite, zero-rounded duration, overflow and evidence window/merge conflict; all exit 1 |
| Two-node fixture | 54 Odometry observations, 54 EgoState observations, one BrakeEvent; numeric agreement with core |

The direct fixture sent contradictory ego acceleration/jerk values and validity
flags to verify that the detector uses its own conditioned signals. Gap tests
include a closing observation at zero velocity outside the previous segment.
The preceding segment supplies the median evidence when available.

For the two-node short brake, the measured event is:

| Value | Observed |
| --- | ---: |
| ID | 1 |
| Start, end, confirmation (s) | 2.05, 2.40, 2.65 |
| Confirmation from event end (ms) | 250 |
| Raw boundary velocities (m/s) | 14.85, 14.10 |
| EMA boundary velocities (m/s) | 14.957479696586068, 14.268321432667282 |
| Minimum acceleration (m/s²) | −2.5939941502901576 |
| Minimum valid jerk (m/s³) | −17.008121365572748 |
| Pre and post raw medians (m/s) | 15.0, 14.1 |
| Velocity drop (m/s) | 0.9000000000000004 |
| Evidence | DROP_AT_OR_ABOVE_THRESHOLD (2) |
| Closed on input gap | false |

## Reproduction on macOS arm64, locked Pixi

From `sts_ws/`, build all five packages:

```sh
pixi run --locked colcon build --packages-select sts_interfaces sts_contract_publisher_cpp sts_contract_subscriber_py sts_ego_state_cpp sts_event_detector_cpp --cmake-args -DCMAKE_BUILD_TYPE=Release
```

Run the selected suites with local DDS networking available and a writable
log directory. The detector's cppcheck pass is explicitly enabled, leaving
the earlier package lint environment as previously verified.

```sh
pixi run --locked bash -c 'source install/setup.bash
export ROS_LOG_DIR=/private/tmp/sts-m23c-ros-logs
export AMENT_CPPCHECK_ALLOW_SLOW_VERSIONS=1
colcon test --packages-select sts_event_detector_cpp --return-code-on-test-failure --pytest-args -v'
pixi run --locked bash -c 'source install/setup.bash
export ROS_LOG_DIR=/private/tmp/sts-m23c-ros-logs
colcon test --packages-select sts_interfaces sts_contract_publisher_cpp sts_contract_subscriber_py sts_ego_state_cpp --return-code-on-test-failure --pytest-args -v'
pixi run --locked colcon test-result --test-result-base build/sts_event_detector_cpp --verbose --all
```

Use the last command with each package's build directory for its own report.

| Package | Colcon records | Failures / errors | Skips |
| --- | ---: | ---: | ---: |
| sts_interfaces | 5 | 0 / 0 | 0 |
| sts_contract_publisher_cpp | 12 | 0 / 0 | 1 |
| sts_contract_subscriber_py | 6 | 0 / 0 | 0 |
| sts_ego_state_cpp | 87 | 0 / 0 | 4 |
| sts_event_detector_cpp | 79 | 0 / 0 | 0 |
| Total | 189 | 0 / 0 | 5 |

Counts include CTest wrappers and lint records. The detector suite contains
22 GoogleTests, 16 installed-node pytest cases (including 14 startup checks),
one full M2.3B Python/C++ comparison (324 drives, 802 prefixes) and lint.
The earlier estimator suite includes 32 unit and 24 DDS integration cases.
The known five cppcheck tooling skips are from the earlier packages.

Additional detector static analysis passed on all six C++ files. From the
repository root:

```sh
.pixi/envs/default/bin/cppcheck --std=c++17 --language=c++ --library=googletest \
  --enable=warning,performance,portability --error-exitcode=1 \
  -Ists_ws/src/sts_event_detector_cpp/include -Ists_ws/src/sts_event_detector_cpp/test \
  sts_ws/src/sts_event_detector_cpp/include/sts_event_detector_cpp/*.hpp \
  sts_ws/src/sts_event_detector_cpp/src/*.cpp sts_ws/src/sts_event_detector_cpp/test/*.cpp \
  sts_ws/src/sts_event_detector_cpp/test/*.hpp
```

Early test attempts exposed two test-fixture errors. Ament APPEND_ENV added
a colon to the probe executable path, corrected using ENV. A dedicated
`rclpy` context required its own executor, now created explicitly. The
corrected fixture timed out discovering endpoints inside the sandbox and
passed outside it. Build warnings from RoboStack CMake and incremental
Mach-O RPATH editing are present, with installed executables verified over
DDS. The earlier M1 launch test reports its existing event-loop warning.

## CLI lab

From a sourced workspace, run:

```sh
ros2 run sts_event_detector_cpp event_detector_node --ros-args --params-file install/sts_event_detector_cpp/share/sts_event_detector_cpp/config/development.yaml
```

In the same ROS domain, the lesson's interface, node info, topic info,
parameter get, parameter dump and single-event echo commands were exercised
against the installed detector and a Python fixture. The CLI showed the
approved schema, node endpoints, parameter services and configured values.
With a subscriber matched before the clean short input, `ros2 topic echo
/sts/events/braking --once` printed candidate ID 1 with the numeric fields
shown above. The initial short CLI discovery missed one endpoint. Repeating
both topic queries with `--no-daemon --spin-time 2` showed one publisher and
one subscriber per topic, all Reliable and Volatile. The Python fixture
also waited for and asserted both endpoints.

Remote graph discovery reports Reliable and Volatile. History may be UNKNOWN
and depth zero under RoboStack DDS introspection. Keep Last 10 is verified
by the source declaration; the fixture asserts history/depth where reported.
The lockstep fixture demonstrates equal delivered observations and emitted
events in these tests. Overload, wall-time delay invariance, irregular
delivery and the broader ROS failure matrix belong to M2.3D. The source-time
confirmation delay is distinct from transport or wall-clock latency.
The seven fresh M2.3B misses and real-data calibration remain open.

## Independent review

The lessons and approvals chat inspected the adapter against the approved
schema and verified the installed executable separately over DDS using a
temporary Python probe and the compiled pure C++ braking probe. A direct
EgoState stream concatenated 12 synthetic segments with source gaps,
including clean short braking, weaker braking, missing post-event evidence,
irregular sampling and independently seeded velocity noise. The timestamps
spanned negative, zero-adjacent and large positive epochs. Wrong frames,
invalid velocity flags and duplicate stamps were injected, and upstream
derivatives were deliberately invalid with contradictory numeric values.

All 922 valid observations were acknowledged by the detector in exact source
order. All 12 published candidates agreed with the standalone core, including
timestamps, IDs, numeric fields within 1e-9, gap closure and all three evidence
categories. A parameter mutation through the ROS service was rejected.
A separate 81-sample Odometry-to-EgoState-to-BrakeEvent run observed every
intermediate message and matched the single expected event field by field.

The review checked the five final package test summaries independently.
They total 189 records, zero errors and failures, and five known tooling skips
in the earlier packages. No code change was required by the independent review.
