# M2.4C installed streaming chain

The owner approved the [lesson](M2_4C_LESSON.md) after independent M2.4A/B
review. The original lesson preserves the exploratory numbers. This record
covers the new local implementation and its fresh measurements.

## Frozen protocol

Use the [approved gates](M2_4C_LESSON.md#6-tests-and-acceptance) and the
published M2.3D motion repeated every 13 seconds with three seconds of
steady padding (one second before and two after the 10 s motion, giving
two seconds of real prehistory for the first onset). Include both endpoints. Run seven independent
13 s drives at 20 Hz (261 observations each), then one continuous 600 s
drive at 20 Hz (12001 observations), then 13 s each at paced 50 and 100 Hz
and 500 Hz in batches of 25 every 50 ms. Use fresh processes, development
YAML, local UDPv4, and monotonic send/receive timestamps. Measure process
RSS in KiB before and after the long drive. Use nearest-rank p95 pooled
over 21 reference windows, including every attempt. Require all observations
and exact core results, no warnings, p95 ≤100 ms and max ≤250 ms.
Stress and endurance require exact interior loss accounting, with delivered
sequence parity mandatory for endurance. Compare stamps, flags, counts and
IDs exactly, computed doubles to 1e-9 absolute. Only observations after
matching count. One strictly ordered writer per topic. Use the actual
per-node accepted stamp traces at debug level to distinguish subscriber
loss from upstream loss. Check the first and last deliveries separately.

## What the checks observe

For each installed consumer, use the positions of received source stamps in
its own upstream trace. Compare the list of interior jumps, in order, against
the list of warning counts. This checks both the magnitude and the number
of warnings. The ego and detector nodes compare consecutive publication
sequence numbers from the same writer. A new writer starts a new baseline.
An unsupported sequence number gives no evidence. The first and last missing
samples need an external sender trace. The window node already checks its
own ego stream and event IDs.

Replay the ego core on delivered odometry, the braking core on detector
input, and the window core on the actual order of its two callbacks. Match
the independent event subscriber against manager confirmations and the
core, including evidence validity. Compare the full nested windows, including
invalid derivatives, closure, completeness, boundaries and decision stamp.
Compare two full replays with different wall pacing directly. For short
replay, wait for the detector and retry finish until the manager agrees with
the last observed state stamp and event ID.

Use the monotonic time just before odometry publication and at entry to
the Python window callback. The matching key is the decision stamp. The
nominal two seconds of post-context are outside the measured interval.
The measurements include debug tracing, the middleware, executor scheduling
and Python deserialization.

## Reproduction on macOS

Use the locked workspace and an unused temporary area. Run one DDS suite
at a time. The measurement programs store synthetic messages, traces and
timestamps under the supplied directory. The offline check requires every
run. Ubuntu CI uses the normal workspace tests, which omit wall-time gates.

```bash
cd sts_ws
pixi run --locked colcon build --packages-select sts_interfaces sts_contract_publisher_cpp sts_contract_subscriber_py sts_ego_state_cpp sts_event_detector_cpp sts_window_manager_cpp --cmake-args -DCMAKE_BUILD_TYPE=Release
pixi run --locked bash
source install/setup.bash
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
export ROS_LOG_DIR="$(mktemp -d)"
export PYTHONPATH="$PWD/../tools:$PWD/src/sts_window_manager_cpp/test:$PYTHONPATH"
export DYLD_LIBRARY_PATH="$PWD/install/sts_interfaces/lib:$DYLD_LIBRARY_PATH"
export WINDOW_PROBE="$PWD/build/sts_window_manager_cpp/window_probe"
tests=src/sts_window_manager_cpp/test
capture="$(mktemp -d)"
python -B "$tests/measure_vehicle_chain.py" "$capture" endurance
python -B "$tests/measure_vehicle_chain.py" "$capture" reference
python -B "$tests/measure_vehicle_chain.py" "$capture" stress
python -B "$tests/verify_vehicle_chain.py" "$capture"
python -B -m pytest -v -s -p no:cacheprovider "$tests/test_vehicle_chain.py"
colcon test --executor sequential --packages-select sts_interfaces sts_contract_publisher_cpp sts_contract_subscriber_py sts_ego_state_cpp --return-code-on-test-failure --pytest-args -v
AMENT_CPPCHECK_ALLOW_SLOW_VERSIONS=1 colcon test --executor sequential --packages-select sts_event_detector_cpp sts_window_manager_cpp --return-code-on-test-failure --pytest-args -v
colcon test-result --verbose
for package in build/sts_*; do
  colcon test-result --test-result-base "$package"
done
```

Endurance ran first to use the full ten-minute slot. All seven fresh
reference runs followed, then stress. The motion, limits, scoring, number
of attempts and process isolation followed the frozen protocol.

## Installed measurements

This first set was finished at 12:04 on 2026-12-28. The final nodes were installed at
12:05, so the [repeat on the final build](#repeat-on-the-final-build) is the acceptance
evidence. Both sets pass the same limits.

Release, macOS arm64, locked RoboStack, Fast DDS UDPv4. All eleven drives
matched the cores on delivered observations. The manager accepted every
observed event in order. All published windows arrived once in order.
The three receipt columns count odometry at ego, then ego states at each
consumer. Every first and last sample arrived.

| Drive | Sent | Ego | Detector | Manager | Complete / emitted | Window p95 / max (ms) |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Seven 20 Hz | 1,827 | 1,827 | 1,827 | 1,827 | 21 / 21 | 6.513 / 7.271 |
| 600 s at 20 Hz | 12,001 | 12,001 | 12,001 | 12,001 | 138 / 138 | 8.391 / 36.043 |
| 50 Hz | 651 | 651 | 651 | 651 | 3 / 3 | 9.309 / 9.309 |
| 100 Hz | 1,301 | 1,301 | 1,301 | 1,301 | 3 / 3 | 9.001 / 9.001 |
| 500 Hz bursts | 6,501 | 3,493 | 3,487 | 3,493 | 3 / 3 | 41.026 / 41.026 |

**Both 20 Hz delay gates passed.** The 21 windows had median 4.666 ms.
Every reference run contained 95, 87 and 99 states per window. There were
zero warnings in the reference, continuous and paced stress runs.

| Fresh run | First window (ms) | Second (ms) | Third (ms) |
| --- | ---: | ---: | ---: |
| 1 | 1.566 | 5.107 | 6.259 |
| 2 | 6.513 | 3.700 | 4.666 |
| 3 | 4.341 | 4.495 | 4.893 |
| 4 | 7.271 | 4.220 | 4.382 |
| 5 | 2.325 | 4.192 | 1.371 |
| 6 | 5.923 | 4.501 | 5.107 |
| 7 | 6.479 | 6.409 | 6.138 |

The separate confirmation-to-event observer saw p95 5.092 ms and max
211.604 ms. In run 7, detector callbacks for 5.00 and 5.05 s arrived
355 ms apart, then seven callbacks ran in quick succession. The input
publisher's longest interval that run was 54.630 ms. The detector caught
up before the second window closed. The traces establish the timing of the
stall but leave its cause open.

The long drive produced 46 repetitions of each window and finished cleanly.
Resident memory in KiB before the first and just after the last send was
22,368 → 20,112 for window, 22,112 → 16,752 for detector and
22,864 → 16,032 for ego. Two snapshots cannot establish peak use or
exclude growth in allocated memory.

In the burst run all 649 odometry warnings summed to 3,008 missing samples.
Four detector warnings accounted for six more skips. Every individual
jump matched the upstream trace. The manager received every published
ego sample. Its three complete windows held only 1,204 of 2,318, 1,115 of
2,132 and 1,251 of 2,405 source observations within the respective requested
intervals. Short gaps preserve temporal coverage despite substantial loss.
Candidate parity here applies to the detector's delivered sequence.

## Installed automatic checks

The focused suite passed five cases. Acknowledged delivery and irregular
delivery including five 350 ms pauses yielded identical messages on two
fresh graphs. All three windows were complete. Ending at source time 8.55 s
produced two ready windows and one partial end-of-input window after the
finish handshake. The final window lacked post-context.

For each loss case, acknowledge 45 observations, pause one installed reader
with SIGSTOP, send 20,000 observations spaced 1 ms in source time as fast
groups of 25, resume the reader in a finally block, then return to 20 Hz
source spacing for 336 observations. The dense grid keeps the 200 ms
velocity evidence within the detector's 256-sample limit. A complete later
cycle exercises recovery. Pausing one process can also overload another.
Counts below are one focused execution. The tests require actual loss at
the target and exact matching of **every** warning on all three links.

| Paused reader | Link 1 lost / reports | Link 2 lost / reports | Link 4 lost / reports | Complete / emitted |
| --- | ---: | ---: | ---: | ---: |
| Ego | 19,847 / 120 | 0 / 0 | 0 / 0 | 3 / 4 |
| Detector | 2,747 / 1,300 | 15,420 / 655 | 0 / 0 | 3 / 5 |
| Manager | 2,673 / 1,463 | 24 / 14 | 15,817 / 424 | 4 / 9 |

Across all three cases there was zero leading or trailing loss and every
event and window matched replay. The final three windows in each contained
95, 87 and 99 samples.

## Workspace evidence and remaining gates

The locked Release build completed for all six packages. The incremental
macOS install printed signing messages and attempts to remove already absent
build RPATHs from generated interface libraries. The installed graph and
bindings loaded successfully. The sequential regression reported the
following results in the six current package build directories.

| Package | Records | Errors / failures | Skipped |
| --- | ---: | ---: | ---: |
| Interfaces | 5 | 0 / 0 | 0 |
| Contract publisher | 12 | 0 / 0 | 1 |
| Contract subscriber | 6 | 0 / 0 | 0 |
| Ego | 87 | 0 / 0 | 4 |
| Detector | 115 | 0 / 0 | 0 |
| Window | 127 | 0 / 0 | 0 |
| Total | 352 | 0 / 0 | 5 |

The recursive workspace report also finds an older nested M1.4 build,
giving 375 records and six skips. The table excludes those 23 stale records.
All five current skips were earlier cppcheck tooling skips. The Python
contract subscriber emitted an event-loop warning. Both detector and window
ran slow cppcheck. Window passed all 12 CTest entries, including 39 earlier
node cases and all five new cases on a second execution. The core regression
matched 28,940 random windows and 239 windows in each of four delivery orders.

Direct cppcheck with warning, performance and portability checks passed on
the three changed C++ translation units. Adding package include paths also
produced five missing-initializer findings in the existing estimator header.
Checking the HEAD version of the ego node against the same header reproduced
the identical five diagnostics. The estimator constructs those aggregates
with explicit values. Python lint, docstrings, C++ style and diff checks passed.

## Independent review

Before M2.4C, the lessons chat checked M2.4A/B against the approved contracts.
The core agreed with the Python definition on 7,500 sequences, 43,470
windows and 5,910 detector restarts. All 239 candidates from 324 drives
gave the same windows under four delivery orders. The 58 partial windows
lacked prehistory. Another 432 checks varied the epoch, trigger order,
input cutoff and zero to five consecutive missing observations on a 50 ms
grid. Four missing observations leave a 250 ms interval. Five leave a
300 ms interval and set the gap flag. Repeated finish returned no duplicates.
All 39 installed window cases passed over local UDP.

After implementation the reviewer inspected the C++ changes, test registration,
measurement code and field comparisons. All five installed chain cases passed
again in a separate run. Pausing ego, detector and manager caused respectively
19,768, 15,568 and 15,962 missing observations on the targeted links. Every
interior jump matched the warnings, including loss on the other links.
The final three windows in each case again held 95, 87 and 99 samples.

The reviewer replayed all eleven captures offline and independently counted
missing stamps against each upstream trace. The burst counts matched all
649 ego and four detector warnings. Reading the serialized window decision
timestamps and matching the monotonic send and receive logs reproduced
the 21-window p95 of 6.513 ms and maximum of 7.271 ms. Separately, the
Python braking reference agreed on onset, end and confirmation for all
159 events across the seven reference drives and endurance. The embedded
event fields matched their separately captured messages. Counting the six
current package result directories independently gave 352 records, zero
errors or failures and five existing skips.

Local review passed.

## Repeat on the final build

On 2026-12-28 Claude Code rebuilt all six packages and repeated every test and
measurement with the same scripts, order and limits. The node source had changed at 12:00
and the final nodes were installed at 12:05, after the last capture of the first set.
Each measurement was run once.

| Drive | Sent | Ego | Detector | Manager | Complete / emitted | Window p95 / max (ms) |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Seven 20 Hz | 1,827 | 1,827 | 1,827 | 1,827 | 21 / 21 | 8.070 / 12.810 |
| 600 s at 20 Hz | 12,001 | 12,001 | 12,001 | 12,001 | 138 / 138 | 12.958 / 29.916 |
| 50 Hz | 651 | 651 | 651 | 651 | 3 / 3 | 16.081 / 16.081 |
| 100 Hz | 1,301 | 1,300 | 1,300 | 1,300 | 3 / 3 | 16.474 / 16.474 |
| 500 Hz bursts | 6,501 | 3,390 | 3,389 | 3,390 | 3 / 3 | 37.244 / 37.244 |

- **Both delay limits passed.** The 21 windows had a median of 5.107 ms.
- The seven 20 Hz runs and the ten-minute run lost nothing and logged no warning.
- The 100 Hz run lost one odometry sample without any forced pause, and the ego node
  reported exactly one. The cause was not looked for.
- In the burst, 640 odometry warnings and one detector warning matched the 3,111 and 1
  missing samples.
- Every event and window matched the cores fed with the samples that arrived.
- Resident memory over the long drive in KiB was 22,416 → 16,192 for window,
  22,000 → 15,728 for detector and 22,944 → 16,272 for ego.
- The tests gave the same 352 records: zero errors or failures and five known skips.

**Deliberate faults.** In a copy outside the repository, five faults were added one at a
time. The new tests caught each one, and the unchanged copy passed the three loss cases.

| Fault | Result |
| --- | --- |
| Ego node reports one sample too many | Caught |
| Ego node ignores the loss of a single sample | Caught |
| Detector never warns | Caught |
| Window node never warns | Caught |
| Ego node flips the sign of the acceleration | Caught |

The [task acceptance record](../tasks/M2_STREAMING_VEHICLE_CORE.md#v02-acceptance-record)
was confirmed by the product owner on 2026-12-28.

## Ubuntu CI

[Run 52293169374](https://github.com/hariharan-c1/signals-to-semantics-ros2/actions/runs/52293169374)
passed on Ubuntu 24.04 on 2026-12-28 for `bac64a8`: six packages built, 352 test records,
zero errors or failures and five earlier tooling skips. All five whole-chain cases passed,
including the three forced losses. CI does not check the delay limits.
