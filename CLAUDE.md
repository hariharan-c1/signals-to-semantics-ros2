# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

Scope: this file describes `main` since v0.3.0, which was merged on 2027-01-01 and contains
the M2 packages and the M3 package `sts_synthetic_source`.

@AGENTS.md

## Working rules (product owner)

- Default to read-only analysis. Do not modify source code, configuration,
  dependencies, or tests unless implementation is explicitly requested.
- Before implementing anything, explain the proposed modifications and wait for approval.
- Always inspect existing Git changes (`git status`, `git diff`) before starting new work,
  and preserve them. The owner may keep in-progress files uncommitted on purpose; when
  committing, stage around them hunk by hunk rather than with `git add -A`.
- Never delete, move, or overwrite existing files without permission. Never run
  destructive commands.
- Do not commit, push, or create pull requests without explicit permission.

## Project purpose

ROS 2 extension of the Master's thesis
[Signals_to_Semantics](https://github.com/hariharan-c1/Signals_to_Semantics) (offline
S0–S7 pipeline on Argoverse 2: signal kinematics → braking-event verification → actor
representation → GATv2 actor ranking → deterministic evidence → constrained LLM
reasoning → PostgreSQL/pgvector → semantic retrieval). The goal is a streaming
autonomous-driving **scenario-intelligence subsystem** for synthetic, replayed and later
simulated data, not a planner, controller, or full AD stack.

**Immediate goal (V3): learn ROS 2 by delivering a working online demo at M8.** A
synthetic cut-in and a negative control run through event detection, frozen windows,
physics-based actor ranking, deterministic evidence, asynchronous cloud reasoning,
storage and retrieval. The thesis ML stages (learned S1, S2/S3 GATv2) are an optional
comparison at M9 and are not part of the MVP.

**Authority:** `docs/DESIGN_SESSION_1_V3.md` (V3) governs everything it changes;
`docs/DESIGN_SESSION_0_V2.md` (V2) governs the rest. ADRs in `docs/adr/` refine both.
V3 replaced V2's release order (V2 section 26):

| Milestone | Outcome |
| --- | --- |
| M1 / v0.1 | ROS 2 foundation |
| M2 / v0.2 | Ego state, braking detection, rolling history |
| M3 | Lightweight synthetic cut-in and negative control |
| M4 | Launch, rosbag2, TF2, RViz2 |
| M5 | Actor risk and physics-based relevance ranking |
| M6 | S4 evidence and asynchronous S5 cloud reasoning |
| M7 | S6 storage and S7 retrieval |
| M8 | Online MVP acceptance |
| M9 | Optional lightweight ML and thesis S1/S2/S3 comparison |
| M10–M12 | Gazebo; CARLA and perception on Linux/NVIDIA; advanced AI and release |

**Status as of 2027-01-01.** The live status is the current handoff in
`docs/MILESTONES.md`; trust it over this summary.

- **Implemented:** M1 and M2 (v0.2, accepted by the owner on 2026-12-28 on synthetic
  data). The ego-state node (M2.2), braking detector (M2.3B–E) and
  rolling-history core (M2.4A) are verified on macOS and Ubuntu CI. The `ScenarioWindow`
  message and window ROS node (M2.4B) are verified there too. M2.4C (loss
  warnings and whole-chain tests) is verified on macOS and Ubuntu CI.
  M3 (v0.3, accepted on 2027-01-01): the synthetic source, its three scenes and the actor
  messages are verified there too. The target of zero odometry loss at 20 Hz is **not met**;
  the owner accepted this temporarily, and M4 revisits it first. See the
  [results](docs/engineering-notes/M3_ACCEPTANCE.md).
- **In Progress:** M4. Step M4.1 (longer input queues, UDP, start list) is built and tested
  on macOS and Ubuntu CI and accepted on 2027-01-01. Its measurement met the zero-loss
  target for the agreed drives and 2 s pauses. See the
  [results](docs/engineering-notes/M4_1_ACCEPTANCE.md).
  Step M4.2 (`sts_bringup`: launch, record, replay, compare) is built and tested on macOS and
  Ubuntu CI and accepted on 2027-01-02. See the
  [results](docs/engineering-notes/M4_2_ACCEPTANCE.md).
  Step M4.3 (`sts_visualization_cpp` and a view command) is built and tested on macOS and
  accepted on 2027-01-02. The first Ubuntu run failed in one test; the correction is
  tested on macOS and its Ubuntu run is pending. See the
  [results](docs/engineering-notes/M4_3_ACCEPTANCE.md).
- **Planned:** M5–M12.

## Architecture

The target flow is mostly **Planned**. Only the synthetic source and the ego-state,
braking-detector and window nodes exist so far:

```text
synthetic source (M3) / rosbag2 replay (M4) / later Gazebo and CARLA adapters
→ ego odometry + actor streams → EgoState + ActorStateArray, TF2
→ C++ deterministic core: braking events, physical risk, actor relevance ranking
→ rolling history → frozen ScenarioWindow with ranking evidence
→ S4 deterministic evidence ─┬→ RViz2 and S6 storage → S7 retrieval
                             └→ asynchronous S5 cloud reasoning → enriches S6/S7 and RViz2
```

Invariants that span many files and must not be changed silently (the full rules are in
`AGENTS.md` and the ADRs):

- **Physics first (ADR-008):** the MVP ranks actors with a transparent physical baseline.
  The ranking expresses relevance, not causal responsibility. Do not add learned S1 or
  S2/S3 inference before M9.
- **Language split (ADR-002):** C++/`rclcpp` for deterministic streaming work (ego state,
  risk, events, windows). Python/`rclpy` for perception, evidence and ML/data. Do not
  port ML models to C++.
- **One downstream contract (ADR-003, ADR-009):** synthetic, ground-truth and perception
  providers all publish `ActorStateArray`. Simulator types stay inside adapters.
- **Online vs offline-parity (ADR-004):** online code uses only current and past samples.
  Future-data leakage is a correctness failure.
- **Keep every braking candidate (ADR-010):** each candidate that passes the duration rule
  is published, including those with weak or unavailable velocity evidence. Downstream
  code reads `drop_evidence`; it must not assume every event is a strong brake.
- **LLM isolation (ADR-005):** S5 is asynchronous and never in the physical path.
- **Contracts before code:** topics, schemas, frames, units, timestamps, validity, and QoS
  are specified in `docs/ROS_INTERFACE_SPEC.md`, `docs/QOS.md`, and `docs/TF_TREE.md`
  before implementation. Changing them requires review, plus an ADR if the change is
  architectural.

### Implemented ROS graph (`sts_ws/src/`)

| Package | Role |
| --- | --- |
| `sts_interfaces` | `msg/EgoState.msg` (`EgoState v1`, frozen): header + signed longitudinal v/a/j + one validity flag each. An invalid value is sent as a `0.0` placeholder; consumers must check the flag. `msg/BrakeEvent.msg` (`BrakeEvent v1`): one confirmed braking candidate with source times, raw and filtered boundary velocities, evidence and validity. |
| `sts_contract_publisher_cpp` / `sts_contract_subscriber_py` | M1 verification only: a C++ publisher sends a canonical payload on `/sts/ego/state`, and a Python subscriber validates it. Not production ego processing. |
| `sts_ego_state_cpp` | Production M2 node `ego_state` (executable `ego_state_node`): `/vehicle/odometry` (`nav_msgs/Odometry`, BEST_EFFORT, depth 100) → `/sts/ego/state` (RELIABLE, KEEP_LAST 10, VOLATILE). |
| `sts_event_detector_cpp` | Production M2 node `event_detector` (executable `event_detector_node`): `/sts/ego/state` (depth 100) → `/sts/events/braking` (`BrakeEvent`, depth 10). Both endpoints are RELIABLE, KEEP_LAST, VOLATILE. |
| `sts_window_manager_cpp` | Production M2 node `window_manager` (executable `window_manager_node`): `/sts/ego/state` (depth 100) and `/sts/events/braking` (depth 10) → `/sts/scenario/window` (`ScenarioWindow`, RELIABLE, KEEP_LAST 16, TRANSIENT_LOCAL), plus the service `/window_manager/finish`. |

`sts_synthetic_source` (M3) plays one scene and exits. Node `synthetic_source` (executable
`synthetic_source_node`, Python) → `/vehicle/odometry` and `/sts/actors/tracked`
(`ActorStateArray`), both RELIABLE, KEEP_LAST 10, VOLATILE:

- `scene.py` holds the motion without ROS. `config/*.yaml` holds one file per scene. All
  eleven settings are required, read-only doubles.
- Both messages of a step carry the same stamp: start time plus exact 50 ms steps.
- Actor positions are in `base_link` (rear axle, on the ground). Actor velocity is over
  ground, **not** relative to us.
- The node never publishes the scene name or the expected answer.
- Do not call `/window_manager/finish` between two scenes.
- Without `wait_for_subscribers` it starts 1 s after **any** odometry subscriber appears, also
  a recorder. With that list ("/topic node_name" per entry) it waits until all of them are
  there and fit in message type, version and QoS. It stops with an error after
  `wait_timeout_s` (30 s).
- Contracts and results: `docs/engineering-notes/M3_LESSON.md` and `M3_ACCEPTANCE.md`.

`sts_bringup` (M4.2, Python) starts whole runs:

- `scene.launch.py` plays and records a scene, `replay.launch.py` replays the **inputs** of a
  recording into fresh nodes, and `compare_recordings` compares every message of two runs.
- `graph.py` describes the processes. `end_with()` makes a failed run return exit code 1 and
  name the first cause; plain `ros2 launch` returns 0 then.
- `replay_gate` resumes the paused player with the same start rule as the source. That rule
  lives only in `receivers.py` and `endpoints.py` of `sts_synthetic_source`.
- Recordings go to `recordings/` (ignored by Git). Never commit them.
- For a live view play the scene with `view:=true`. Otherwise the view can miss the beginning.
- `view.launch.py` shows the live topics, one recording or two side by side. `play_recordings`
  sends the recorded messages again, under `/left` and `/right` for two.

`sts_visualization_cpp` (M4.3, C++) only draws. Nothing depends on it:

- `odometry_tf` is the **only** owner of the transform `odom` → `base_link`. It keeps the stamp
  of the odometry.
- `scene_markers` is thin. `ScenePainter` holds all drawing rules without communication. Shapes
  are sent in `odom`. A brake is drawn only once the odometry has reached its confirmation.
- Lane lines are a setting, because no message contains lanes.

In `sts_ego_state_cpp`, the ROS boundary and the math are deliberately separate:

- `src/ego_state_node.cpp` (`EgoStateNode`): validates `child_frame_id == "base_link"`
  and the stamp components, reads the read-only parameter `max_sample_gap_s` (default
  0.25 s), maps estimator results to `EgoState`, and logs a WARN for each rejection.
  It preserves the source stamp exactly.
- `include/.../ego_kinematics_estimator.hpp` and `src/ego_kinematics_estimator.cpp`
  (`EgoKinematicsEstimator`): ROS-free, operates on `(int64 timestamp_ns, double
  velocity)`. It computes causal backward differences for a and j, compares ordering and
  gaps in integer nanoseconds, and treats an interval strictly `> gap` as a reset. Its
  states (EMPTY / HAVE_VELOCITY / HAVE_ACCEL) come only from `std::optional` history, and
  rejections never mutate history.
- `docs/tasks/M2_STREAMING_VEHICLE_CORE.md` freezes the exact behavior: the state
  table, the deterministic test matrix, and a `1e-9` tolerance. Read it before touching
  this package.

`sts_event_detector_cpp` has the same split:

- `src/event_detector_node.cpp` (`EventDetectorNode`): checks `frame_id == "base_link"`,
  the stamp and the velocity flag, maps candidates to `BrakeEvent`, and logs a WARN for
  each rejection or reset. All **eleven parameters are required, read-only doubles with no
  defaults**, so the node exits at startup without a parameter file such as
  `config/development.yaml`. Those values are synthetic development probes, not a
  calibration.
- `include/.../braking_detector.hpp` and `src/braking_detector.cpp` (`BrakingDetector`):
  ROS-free state machine (Idle / Hint / Tentative / Running / Pending) with a time-aware
  velocity EMA. Sustained acceleration opens a candidate; jerk only moves the onset
  earlier. Memory is bounded (`kCapacity` = 256 readings).
- **Signed standstill input (M2.3E):** velocities down to `-standstill_tolerance_mps`
  (0.10 in development) are accepted and keep their sign. Do not clamp them to zero.
- **A candidate closes only when later samples arrive.** There is no timeout or flush, so
  a source must keep streaming after the last brake.
- Contracts: ADR-010 and `docs/engineering-notes/M2_3B_*`, `M2_3C_*`, `M2_3D_*`, `M2_3E_*`.

`sts_window_manager_cpp` has a ROS-free core, `WindowManager`, and a thin node,
`src/window_manager_node.cpp`:

- `add_sample()`, `add_event()` and `finish()` each return the windows they froze. The core
  works in source time only and never reads a clock.
- The development window is `[start - 2 s, end + 2 s]`. It is ready once an accepted ego
  sample reaches both the requested end and the event's confirmation time.
- **Closure is not completeness.** `closure` says why a window closed (`Ready`,
  `CapacityLimit`, `EndOfInput`). `complete` says whether anything is known to be missing. A
  `Ready` window can be partial.
- **The confirmation time decides whether an event is new.** A repeated ID with a later
  confirmation means a restarted detector and is accepted. `window_id` identifies a window.
- `finish` works only when the request names the last ego stamp and event ID that the node
  accepted. All seven parameters are required, as in the detector.
- After a message change rebuild all packages. An old sender and a new receiver exchange
  nothing and show no error.
- Contracts and results: `docs/engineering-notes/M2_4A_LESSON.md` and `M2_4B_LESSON.md`.

## Environment and dependencies

- **Pixi 0.81.0** with the RoboStack **ROS 2 Jazzy** channel; the dependencies are listed
  in `pixi.toml`. Platforms are `osx-arm64` (local Apple M1 Pro, 16 GB) and `linux-64`
  (CI). The lockfile `pixi.lock` is committed; always use `--locked`. The environment's
  Python is 3.12.
- `pytest` is pinned `<9` because Jazzy's `launch_testing` plugin breaks on pytest 9.
- No Docker, CARLA, GPU, datasets, or database yet; all are Planned. CARLA/GPU work is
  reserved for a future Linux/NVIDIA environment (ADR-006).
- CI (`.github/workflows/ros2-ci.yml`, Ubuntu 24.04) builds and tests all nine packages.

## Commands

Run from `sts_ws/` unless noted. The build, the full test run and the detector commands
were run on macOS arm64 on 2027-01-02; the other subset commands on 2026-11-01.

```bash
pixi install --locked          # documented in docs/TESTING.md
pixi run --locked colcon build --packages-select sts_interfaces sts_contract_publisher_cpp sts_contract_subscriber_py sts_ego_state_cpp sts_event_detector_cpp sts_window_manager_cpp sts_synthetic_source sts_visualization_cpp sts_bringup

# Full test run (the same two steps as CI, one after the other); tests need the overlay sourced
pixi run --locked bash -c 'source install/setup.bash; colcon test --executor sequential --packages-select sts_interfaces sts_contract_publisher_cpp sts_contract_subscriber_py sts_ego_state_cpp --return-code-on-test-failure --pytest-args -v'
pixi run --locked bash -c 'source install/setup.bash; AMENT_CPPCHECK_ALLOW_SLOW_VERSIONS=1 colcon test --executor sequential --packages-select sts_event_detector_cpp sts_window_manager_cpp sts_synthetic_source sts_visualization_cpp sts_bringup --return-code-on-test-failure --pytest-args -v'
pixi run --locked colcon test-result --test-result-base build/sts_event_detector_cpp --verbose --all   # per-package counts
```

Running a subset:

```bash
# One CTest target of an ament_cmake package (also runs a lint target, e.g. -R flake8)
pixi run --locked bash -c 'source install/setup.bash; colcon test --packages-select sts_ego_state_cpp --ctest-args -R test_ego_kinematics_estimator'
# One GoogleTest case: run the built binary directly
./build/sts_ego_state_cpp/test_ego_kinematics_estimator --gtest_filter='*Gap*'
./build/sts_event_detector_cpp/test_braking_detector --gtest_filter='*Standstill*'
./build/sts_window_manager_cpp/test_window_manager --gtest_filter='*Gap*'
# Pytest filter in the ament_python package
pixi run --locked bash -c 'source install/setup.bash; colcon test --packages-select sts_contract_subscriber_py --pytest-args -k test_validation'
# One node-integration case (macOS needs DYLD_LIBRARY_PATH restored for the in-process rclpy probe)
pixi run --locked bash -c 'source install/setup.bash; DYLD_LIBRARY_PATH=$PWD/install/sts_interfaces/lib:$DYLD_LIBRARY_PATH python -m pytest src/sts_ego_state_cpp/test/test_ego_state_node_integration.py -k "test_scenario and gap_reset" -p no:cacheprovider'
# Lint a single file (ament_cpplint, ament_uncrustify, ament_lint_cmake, ament_xmllint, ament_pep257 and ament_copyright also exist)
pixi run --locked ament_flake8 <file>

# From the repository root: detector C++/Python parity (about 1 s), the M2.3E stop replication
# (about 1 min) and the window core against its Python definition (about 10 s)
python3 -B tools/m2_3b_verify.py
python3 -B tools/m2_3e_standstill.py
python3 -B tools/m2_4a_verify.py
```

Playing a scene (after `source install/setup.bash`):

```bash
ros2 launch sts_bringup scene.launch.py scene:=cut_in
ros2 launch sts_bringup replay.launch.py recording:=recordings/<folder> rate:=5.0
ros2 run sts_bringup compare_recordings recordings/<folder> recordings/<replay folder>
ros2 launch sts_bringup view.launch.py recording:=recordings/<folder> compare:=recordings/<other folder>
```

Testing gotchas:

- **A sleeping Mac ruins a test run.** Keep the lid open. The full run takes about 12 minutes.
- **Keep the repository out of folders that iCloud syncs,** such as `Documents`. After moving it,
  delete and recreate `.pixi`, `sts_ws/build` and `sts_ws/install`, because they contain full
  paths. Measure times only on a calm computer.
- **ROS/DDS integration tests require local networking.** If the execution environment
  restricts networking or child processes, run those tests outside that restricted
  environment.
- **Aggregate counts mix in old results.** A workspace-wide `colcon test-result` also
  picks up historical `build/m1_4` results. Use `--test-result-base build/<pkg>` for
  evidence counts.
- **DDS suites must not overlap.** The node tests pick random ROS domain IDs, so two suites
  running at once can collide and fail falsely. colcon tests packages in parallel by default,
  so keep `--executor sequential` in both steps and run them in sequence. Leave some
  processor cores free, because a fully loaded computer can starve the tests.
- **The detector, window and synthetic-source ROS tests use UDP only** (`FASTDDS_BUILTIN_TRANSPORTS=UDPv4`, set
  in their `CMakeLists.txt`). Fast DDS shared memory can silently disconnect two nodes that stall or
  start together, and a paused node loses samples over it. Since M4.1 `pixi.toml` sets UDP for
  everything that runs through Pixi. Set it yourself outside Pixi.
  See "ROS test start-up and isolation" in `docs/TESTING.md`.
- **cppcheck skips are expected.** cppcheck 2.22.0 skips its file checks in the first four
  packages, giving 5 skips (1 in M1, 4 in `sts_ego_state_cpp`). The detector, the window
  manager and the synthetic source run cppcheck through `AMENT_CPPCHECK_ALLOW_SLOW_VERSIONS=1`; do not set it for the
  other packages, because it exposes a known GoogleTest macro parse failure there.
- **The `launch_pytest` "There is no current event loop" warning** is a known dependency
  issue.
- **The `install_name_tool` RPATH/signature messages** printed during macOS builds come
  from the RoboStack environment; colcon still succeeds.
- **For a live manual probe**, launch the binary directly from
  `install/sts_ego_state_cpp/lib/sts_ego_state_cpp/` rather than through `ros2 run`
  inside a pipeline: killing the wrapper orphans the node and hangs the pipe. Also, do
  not run rclpy scripts with `python3 -I`, which drops the overlay `PYTHONPATH`.

## Conventions

- **Tests assert behavior, not startup.** They check numeric results within tolerance,
  exact stamps and flags, and publication counts. Node tests in
  `test_ego_state_node_integration.py` black-box the installed executable using a
  lockstep protocol: each sample must be acknowledged by an `EgoState` output or by an
  `ego_state` WARN on `/rosout`, and the probe never resends. Detector node tests compare
  the installed node's events with the pure C++ core through the `braking_probe` binary.
- **Every evidence claim in the docs is dated and scoped.** It records the platform,
  command, and exact counts, kept separate from other milestones. Use the status labels
  **Implemented / In Progress / Planned** exactly, and never call something verified
  without a run.
- **One lesson, one approval, one review per submilestone** (M2.3B, M2.4A…), as described
  in `AGENTS.md`. The lesson proposes the contract, the owner approves that scope only, and
  the result is reviewed with its evidence. Publishing needs a separate approval. Record
  start, blockers and completion in the `docs/MILESTONES.md` handoff.
- **`main` is protected.** Work on a branch and use a pull request. The check `m1-tests` must
  pass; renaming that CI job needs a matching change of the GitHub rule.
- **Commits are focused** and use `type(scope): summary`, e.g. `feat(m2): …`,
  `docs(m2): …`, `test(m2): …`.
- **Style:** C++17 with ament cpplint/uncrustify style, header guards like
  `STS_EGO_STATE_CPP__..._HPP_`, and the MIT copyright header on every source file.
  Python follows ament flake8 (google import order, single quotes, max line length 99)
  and pep257.
- **macOS-only workarounds stay behind `if(APPLE)` in CMake** (dead-strip of dylibs, the
  gtest `-iquote` include fix, `APPEND_LIBRARY_DIRS`) and are explained in
  `docs/engineering-notes/`.
- **Repository hygiene:** never commit datasets, rosbags (`*.bag`, `*.db3`, `*.mcap`),
  model weights, database volumes, or local config; `.gitignore` enforces most of this.

## Not verified / unknown

- No local Linux development has been exercised; Linux evidence comes only from GitHub
  Actions.
- CI has no screen. What RViz2 really shows is checked only by eye on the Mac.
- All detector results come from synthetic data. Nothing has been calibrated on real
  vehicle signals.
