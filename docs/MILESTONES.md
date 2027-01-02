# Milestones

**Project status:** Active Development  
**Current milestone:** M4 launch, rosbag2 replay, TF2 and RViz2 — In Progress (M4.1 done, M4.2 done, M4.3 accepted); v0.3 is Implemented\
**Next planned milestone:** M5 actor risk and relevance ranking

The milestone states distinguish repository evidence from architectural intent.

## Current handoff

| Item | Status |
| --- | --- |
| Active agent | Codex completed the M4.2 independent review following Claude Code’s implementation. No task is running. The product owner alternates between Claude Code and Codex depending on available usage, in this same folder and branch. One agent works at a time. Before starting, re-read this table and run `git status` and `git diff`. Preserve the other agent's uncommitted work. Update this table at each step so that either agent can continue. |
| Owner | ROS 2 · Lessons and approvals. M2.3E passed [independent local review](engineering-notes/M2_3E_STANDSTILL_TOLERANCE.md#independent-review). M2.4C is the latest published and Ubuntu CI-verified baseline. |
| M2.3E local evidence | [Signed standstill amendment](engineering-notes/M2_3E_STANDSTILL_TOLERANCE.md#local-stop-and-parked-evidence). Eleven required read-only startup probes including 0.10 m/s signed tolerance. Four clean stops produced one candidate each over installed DDS. Paired independent replication covered and localized 5,400/5,400 stops at .10 and 5,049/5,400 at zero. Zero candidates on 200 parked controls per tolerance. All 239 existing candidates agreed on 324 drives. |
| M2.3E regression | Five packages built, 225 test records, zero failures or errors and five earlier cppcheck skips. Detector 115 records with no skips. All three 20 Hz reference runs delivered 201/201 with three exact candidates each and pooled p95/max 28.960 ms. A 100 Hz stress run missed one observation at each monitor and a 500 Hz burst accepted 2,028/5,001 at the detector. |
| M2.3E Ubuntu CI | [Run 51822498322](https://github.com/hariharan-c1/signals-to-semantics-ros2/actions/runs/51822498322) passed on Ubuntu 24.04 on 2026-12-25 for `7bdb860`, which contains implementation commit `fe2dff8`: five packages built, 225 test records, zero errors or failures, five earlier tooling skips. |
| M2.3D local evidence | [Acceptance and measurement report](engineering-notes/M2_3D_ROS_ACCEPTANCE.md). 15 additional installed-node cases passed, all five packages built and 209 test records reported zero errors/failures and five earlier cppcheck tooling skips. Three 20 Hz runs each delivered 201/201 observations and 3/3 exact oracle candidates; nine-event wall latency p95 and max 21.789 ms (both gates passed). |
| M2.3D Ubuntu CI | [Run 12](https://github.com/hariharan-c1/signals-to-semantics-ros2/actions/runs/51463051718) passed on Ubuntu 24.04 for implementation commit `1880956854a58e35c9735568a784187e0743d18d`: five packages built, 209 test records, zero errors or failures, five earlier tooling skips. |
| M2.3D independent verification | [Independent review](engineering-notes/M2_3D_ROS_ACCEPTANCE.md#independent-review) independently recomputed gates and verified all 903 observations and 12 candidates over paced 20 Hz, variable arrival with 350 ms pauses and paced 50 Hz. Earlier four packages passed regression. |
| M2.3D stress and limits | Paced 50/100 Hz reference motion matched all observations and candidates. The 500 Hz burst accepted 1975/5001 observations, emitted 3/3 delivered-sequence oracle candidates, logged one source gap and a 297.258 ms closing latency. The paused depth-ten subscriber observed IDs 6–15 after ID 2, while primary saw all 15. High individual intermediate monitor delays and loss under overload remain limitations. |
| M2.3C independent verification | [Independent review](engineering-notes/M2_3C_ROS_ADAPTER.md#independent-review) verified 922 direct EgoState observations and 81 two-node Odometry observations over DDS. All 13 emitted candidates matched the pure C++ detector. Final five-package test records total 189, zero errors and failures, five earlier tooling skips. |
| Independent verification | [Lesson and review](engineering-notes/M2_3B_LESSON.md#independent-review-protocol) cover 676 streams, including the 324 development and fresh drives. All 1,084 candidates agreed with Python. Apple Clang address and undefined-behavior checks passed. The previous four packages passed regression with five existing tool skips. |
| Local documentation | [V3 architecture](DESIGN_SESSION_1_V3.md), ADR-008/009, roadmap and [two-chat workflow](../AGENTS.md#lessons-and-local-implementation) recorded. On 2026-12-25 `CLAUDE.md`, the AI overview, roadmap, decision index and status texts were aligned with V3 and M2.3E. |
| Implementation evidence | [M2.3C local ROS adapter](engineering-notes/M2_3C_ROS_ADAPTER.md) verified `BrakeEvent v1`, read-only startup probes, 16 installed-node cases, and a 54-sample Odometry-to-BrakeEvent smoke. All five packages built; detector 79 records with zero skips, prior four packages 110 records with five existing tool skips, zero failures or errors. [M2.3B local results](engineering-notes/M2_3B_BRAKING_CANDIDATES.md#local-results) include 22 passing GoogleTests, expanded cppcheck, Python parity on 324 drives and 802 prefix checks. Colcon reported 53 records with zero failures, errors or skips. |
| Previous evidence | The [pilot review](engineering-notes/M2_3A_CONDITIONING_PILOT.md#mentor-review-after-the-pilot) confirmed raw C++ agreement and found repeated noise flags can keep a candidate open across a drive. |
| Trigger evidence | The [trigger comparison](engineering-notes/M2_3A_TRIGGER_COMPARISON.md#independent-review) traced all 23 assisted EMA misses to the drop check. |
| Approved local step | [Velocity-reduction comparison](engineering-notes/M2_3A_VELOCITY_REDUCTION.md) verified on 120 drives and 24 separate controls. Assisted A/B/C matched 1/7/17 short events respectively out of 24, with 0/0/2 supplemental false positives. Baseline, timing, prefix, window, gap and repeatability checks passed. |
| Approved direction | Time-aware velocity EMA with jerk-assisted onset and Method C for measuring speed reduction. The product owner clarified that the recall-first goal is to secure as many plausible braking episodes as possible for downstream assessment. Measure candidate coverage, interval recall, timing accuracy and false positives. |
| Approved M2.3B scope | Complete the [local C++ core proposal](tasks/M2_STREAMING_VEHICLE_CORE.md#m23b-proposal-for-the-local-c-core) including the development conditioning decision, bounded memory, recall-first candidates with Method C evidence, GoogleTest, Python regression, timing experiments, independent synthetic evaluation, performance and documentation. Run follow-up tests and fixes within scope autonomously. |
| Recall evidence | Retained baseline matched 67/72 existing and 109/140 fresh labels with 25 and 38 FP. A separate 100 ms shift matched 72/72 and 133/140 with 20 and 14 FP. [Seven fresh misses](engineering-notes/M2_3B_BRAKING_CANDIDATES.md#why-events-were-missed) followed interrupted entry and short retries. |
| Approved M2.3C scope | Implement and verify the complete [M2.3C ROS adapter, BrakeEvent v1, QoS and development configuration contract](engineering-notes/M2_3C_LESSON.md), including installed-node C++/Python fixture and two-node smoke test. Update the approved interface and QoS specifications before coding. Run all in-scope tests and fixes autonomously. |
| Approved M2.3D scope | Complete the [M2.3D ROS acceptance and measurement contract](engineering-notes/M2_3D_LESSON.md), including extended installed-node cases, delivery invariance, boundaries, recovery, load and latency measurements with frozen acceptance thresholds. Build, test and fix autonomously within the approved contract. |
| Approved M2.3E scope | Implement and verify the [standstill tolerance contract](engineering-notes/M2_3E_STANDSTILL_TOLERANCE.md) locally, with inclusive 0.10 m/s development tolerance, signed evidence, mandatory read-only startup parameter, probe, installed-node, paired stops, parked controls and regressions. Preserve existing message types, QoS, ego producer and braking qualification. |
| Approved M2.4A scope | On 2026-12-25 the product owner approved the [M2.4A core contract](engineering-notes/M2_4A_LESSON.md) with three [amendments](engineering-notes/M2_4A_LESSON.md#approved-amendments). Build `sts_window_manager_cpp` locally as a ROS-free C++ core with tests. No ROS node, message, commit or CI change is included. |
| Approved M2.4B scope | On 2026-12-27 the product owner approved the complete [M2.4B contract](engineering-notes/M2_4B_LESSON.md): `ScenarioWindow v1`, the `finish` service, QoS, the window ROS node with tests, and the restart rule that amends M2.4A. Local work only. Committing and pushing need a separate approval. |
| Approved M3 scope | On 2026-12-31 the product owner approved the complete [M3 lesson](engineering-notes/M3_LESSON.md), including the 3 s lane change and no uncertainty values in version 1. Local work only. Committing and pushing need a separate approval. |
| M3 local evidence | [Results](engineering-notes/M3_ACCEPTANCE.md), macOS arm64, 2026-12-31. All three scenes give the approved answers exactly through the installed M2 nodes. First run: seven packages built, 435 test records, zero failures or errors, five earlier tooling skips. Ten of ten deliberate faults caught. **One of nine measured 20 Hz runs missed the zero-loss limit:** the ego node paused for about 0.7 s twice and 3 of 241 odometry samples were lost and reported. The other limits passed, longest window delay 7.6 ms. Why the node paused is unknown. |
| v0.3 merge | On 2027-01-01 the product owner merged [pull request 3](https://github.com/hariharan-c1/signals-to-semantics-ros2/pull/3) into `main` as merge commit `4b491fe`, which carries the tag and pre-release `v0.3.0`. [Run 53144968963](https://github.com/hariharan-c1/signals-to-semantics-ros2/actions/runs/53144968963) passed on Ubuntu 24.04 for that commit: 457 test records, zero errors or failures, 5 earlier tooling skips. |
| M3 acceptance | The product owner accepted M3 as finished on 2027-01-01, with the zero-loss target still open. |
| Repository rules | Since 2027-01-01 `main` is protected. The check `m1-tests` must pass before a merge, also for the owner. Renaming that CI job needs a matching change of the rule. Commits in this folder use the owner's private GitHub address. |
| Approved M4.1 scope | On 2027-01-01 the product owner approved step M4.1 of the [M4 lesson](engineering-notes/M4_LESSON.md): input queues of 100 for ego and detector, UDP through `pixi.toml`, and a start list for the synthetic source. Local work only. Committing and pushing need a separate approval. |
| M4.1 local evidence | [Results](engineering-notes/M4_1_ACCEPTANCE.md), macOS arm64, 2027-01-01. Nine recorded 20 Hz drives and three deliberate 2 s pauses, run once: exactly the 241 expected stamps in all M2 nodes and both recorded topics in all 12 runs, approved events and windows, longest event delay 10.5 ms, window delay 6.9 ms and recovery 11.1 ms. 522 test records after the corrections below, zero failures or errors, five earlier tooling skips. Copies with the old queues fail the pause test and miss the brake. No Ubuntu run yet. |
| Active work | M4.1 is built and tested by Claude Code on `feat/launch-replay-visualization`, reviewed by Codex and accepted by the product owner on 2027-01-01. Published as `01a936a`. M4.2 is built and tested by Claude Code on the same branch and accepted by the product owner on 2027-01-02. Published as `8c21b4d`. [The first Ubuntu run failed](engineering-notes/M4_2_ACCEPTANCE.md#the-first-ubuntu-run). The corrected version `a353fd3` passed there. M4.3 is built and tested by Claude Code on the same branch and accepted by the product owner on 2027-01-02. Published as `5f1ce99`; its Ubuntu run failed in one test. The correction is approved for publishing; its Ubuntu run is pending. Last completed in M2: M2.4A/B independent review complete. M2.4C is published as `bac64a8`, reviewed, and verified on macOS and Ubuntu 24.04 CI. On 2026-12-28 Claude Code [repeated all tests and measurements](engineering-notes/M2_4C_ACCEPTANCE.md#repeat-on-the-final-build), because the first measurements were taken before the final node build. All limits passed. No code was changed. |
| M2.4C local evidence | [Protocol, evidence and reproduction](engineering-notes/M2_4C_ACCEPTANCE.md). Seven 20 Hz graphs delivered every observation and 21 matching windows with p95 8.070 ms and max 12.810 ms on the final build. Endurance matched 138 windows over 12,001 observations. At 100 Hz one of 1,301 observations was lost. Bursts at 500 Hz lost 3,111 before ego and one more before detection. All warning counts matched. Six packages built, 352 current records, zero failures or errors, five earlier tooling skips. The new tests caught five of five deliberate faults. See the [acceptance record](tasks/M2_STREAMING_VEHICLE_CORE.md#v02-acceptance-record). |
| M2.4C Ubuntu CI | [Run 52293169374](https://github.com/hariharan-c1/signals-to-semantics-ros2/actions/runs/52293169374) passed on Ubuntu 24.04 on 2026-12-28 for `bac64a8`: six packages built, 352 test records, zero errors or failures, 5 earlier tooling skips. All five whole-chain cases passed. The delay limits are measured on macOS only. |
| Independent M2.4A/B review | Lessons checked retention and gap boundaries, decision stamps, event identity, restart, closure, QoS and finish against the approved rules. The installed probe matched the Python definition on 7,500 sequences, 43,470 windows and 5,910 restarts. On 324 drives all 239 candidates matched under four delivery orders (181 complete, 58 missing start). The installed window suite passed 39/39 over UDP including restart and finish. No blocking finding. Finish still depends on the replay driver waiting for the detector, and complete allows short missing spans. |
| Approved M2.4C scope | Owner approved the [M2.4C lesson](engineering-notes/M2_4C_LESSON.md) locally after independent M2.4A/B review. Add loss warnings in ego and detector, preserve queues and interfaces, verify order, loss, source timing, finish, delay and load through all three nodes under section 6. Record evidence and v0.2 acceptance status. No publication or merge. |
| M2.4A local evidence | [Implementation and local results](engineering-notes/M2_4A_LESSON.md#5-implementation-and-local-results). `sts_window_manager_cpp` passed 8 of 8 CTest entries (65 records, 34 GoogleTests). An independent Python version agreed on 5,000 random sequences and 24,490 windows. All 239 earlier braking candidates produced exactly one window each. Full workspace run on macOS: six packages, 290 test records, zero failures or errors, five known cppcheck skips. See the independent M2.4A/B review above. |
| M2.4A Ubuntu CI | [Run 51833314556](https://github.com/hariharan-c1/signals-to-semantics-ros2/actions/runs/51833314556) passed on Ubuntu 24.04 on 2026-12-25 for `a679712`, which contains implementation commit `e2303bd`: six packages built, 290 test records, zero errors or failures, 5 earlier tooling skips. The ROS suites ran one at a time and over UDP only. |
| M2.4B local evidence | [Implementation and local results](engineering-notes/M2_4B_LESSON.md#10-implementation-and-local-results). On 2026-12-27 on macOS six packages built and 340 test records passed with zero failures or errors and five known cppcheck skips. The window package has 115 records with no skips. The Python definition agreed on 5,000 random sequences with 3,933 detector restarts. The real detector was killed and restarted without losing a window. See the independent M2.4A/B review above. |
| M2.4B Ubuntu CI | [Run 52103128973](https://github.com/hariharan-c1/signals-to-semantics-ros2/actions/runs/52103128973) passed on Ubuntu 24.04 on 2026-12-27 for `f0c3f96`: six packages built, 340 test records, zero errors or failures, 5 earlier tooling skips. All 39 window node test cases passed, including the pause and the detector restart. |
| ROS test reliability | One detector test failed once in the full runs of 2026-12-25. The tests, not the nodes, were at fault: they sent the first sample before the two nodes had found each other. They now check both links first. A second, rarer cause is a [shared-memory fault in Fast DDS 2.14.6](TESTING.md#ros-test-start-up-and-isolation) that can silently disconnect two nodes. The detector tests use UDP only for that reason, and CI uses it for every ROS test. The nodes themselves still use the default. Decide the transport for real runs when M4 adds launch files. |
| v0.2 acceptance | The product owner confirmed v0.2 on 2026-12-28 for the scope and limits in the [acceptance record](tasks/M2_STREAMING_VEHICLE_CORE.md#v02-acceptance-record). |
| v0.2 merge | The product owner merged [pull request 2](https://github.com/hariharan-c1/signals-to-semantics-ros2/pull/2) into `main` on 2026-12-28 as merge commit `416d360`, which carries the tag `v0.2.0`. [Run 52308401448](https://github.com/hariharan-c1/signals-to-semantics-ros2/actions/runs/52308401448) passed on Ubuntu 24.04 for that commit. |
| M3 decisions so far | On 2026-12-28 the product owner decided that our car brakes after the cut-in and that M3 has three scenes: cut-in, quiet road, and braking without a cut-in. |
| Independent M3 review | Codex reran 45 motion, installed-node and chain pytest cases successfully. A fresh nine-drive UDP measurement delivered 2,169/2,169 samples on each measured link, 2,169 actor lists, six matching complete windows, zero quiet-road events and a 5.916 ms maximum after the closing sample. The original three lost odometry samples remain part of the evidence. In a separate controlled cut-in, removing actor observation 80 from the test receiver before validation still gave a passing result with 240/241 actors. The measurement reports the count but omits both-stream completeness from its pass condition. |
| M3 after the review | On 2027-01-01 Claude Code confirmed the finding and [corrected it](engineering-notes/M3_ACCEPTANCE.md#review-and-repeat). A run now passes only when both recorded streams are complete, and 12 new test cases guard that. The new package has 98 test records without failures, 450 in total. The nine drives were repeated once and **missed the zero-loss limit again**: 2,168 of 2,169 odometry samples. A 0.27 s pause of the ego node overflowed its queue of five. All other limits passed. |
| M3 Ubuntu CI | [Run 53135173050](https://github.com/hariharan-c1/signals-to-semantics-ros2/actions/runs/53135173050) passed on Ubuntu 24.04 on 2027-01-01 for `9c9c73f`: seven packages built, 450 test records, zero errors or failures, 5 earlier tooling skips. CI does not run the nine measured drives, so it says nothing about the zero-loss and delay limits. |
| M3 open target | **Zero odometry loss at 20 Hz is not met.** On 2027-01-01 the product owner accepted the [documented loss](engineering-notes/M3_ACCEPTANCE.md#review-and-repeat) as a temporary limitation for the M3 synthetic demo. Revisit it first in M4, under recording load. **Update 2027-01-01:** met in the [M4.1 measurement](engineering-notes/M4_1_ACCEPTANCE.md), for the agreed drives and 2 s pauses, and accepted by the product owner. |
| Independent M4.1 review | Codex reran the installed 12-drive macOS UDPv4 protocol. All 2,892 stamp pairs matched all three processing traces and both recorded topics. Independent MCAP readback checked the motion values against the scene reference. Nine matching 113-sample windows. Normal event/window maxima 16.15 / 16.85 ms. Maximum recovery 17.41 ms. One normal run showed a 354 ms processing gap without loss. Maximum unadjusted event delay during forced pauses was 555 ms. All 60 selected startup, measurement and receiver cases passed. A separate incompatible odometry reader (wrong durability or type) with the requested name let the source finish successfully. Before M4.2 distinguish discovery from correct endpoint readiness and check the launch result against actual input stamps. The standalone measurement should also require each intended pause to be observed, as the automatic pause tests already do. Ubuntu CI and publication are pending. |
| M4.1 after the review | On 2027-01-01 Claude Code reproduced both findings and [corrected them](engineering-notes/M4_1_ACCEPTANCE.md#review-and-repeat). A listed receiver must now fit every sender in message type, version and QoS, and the measurement must observe each planned pause. Eleven deliberate faults are caught. The 12 runs were repeated once on the final version and all passed: event 6.5 ms, window 9.9 ms, recovery 9.1 ms at most. |
| M4.1 Ubuntu CI | [Run 53168001081](https://github.com/hariharan-c1/signals-to-semantics-ros2/actions/runs/53168001081) passed on Ubuntu 24.04 on 2027-01-01 for `01a936a`: seven packages built, 522 test records, zero errors or failures, 5 earlier tooling skips. The pause tests with recording passed there too. |
| Approved M4.2 scope | On 2027-01-01 the product owner approved the complete [M4.2 lesson](engineering-notes/M4_2_LESSON.md): `sts_bringup` with a scene and a replay launch file, a start check for the replay and a comparison of recordings. Local work only. Committing and pushing need a separate approval. |
| M4.2 local evidence | [Results](engineering-notes/M4_2_ACCEPTANCE.md), macOS arm64, 2027-01-01. One command plays and records a scene, one replays it into fresh nodes, one compares both. Nine replays at normal speed and one each at 1, 5 and 20 times the speed equal their live run in every message of five topics. All 241 expected stamps reached all nodes and the recording in all 15 runs. 609 test records, zero failures or errors, five earlier tooling skips. 25 deliberate faults caught. Failed runs return exit code 1 and name the first cause. No Ubuntu run yet. |
| Independent M4.2 review | Codex ran the installed 15-command protocol on macOS with UDPv4. All three live runs, nine normal replays and three additional cut-in replays at 1×, 5× and 20× passed. Checked all 3,615 expected source stamps in each M2 log and on each continuous recorded topic, motion against the reference, 11 complete 113-sample windows and no quiet-road triggers. Recomputed all five topic comparisons by independently reading MCAP. 54 focused tests passed. A changed nested velocity and missing first actor failed comparison. Two equally short captures or two with no ego output can compare equal. Use the existing scene checks alongside comparison when validating completeness. M4.2 meets the approved local checks. Ubuntu CI pending. |
| Repository folder | Since 2027-01-02 the repository is in `~/signals-to-semantics-ros2` and no longer in `Documents`, which iCloud syncs. The environment and the build were created again. |
| Open measurement | Repeat the M4.1 measurement on a calm computer. The full tests have passed in the new folder since. On 2027-01-02, with iCloud busy, [one drive missed the time limits](engineering-notes/M4_2_ACCEPTANCE.md#the-move-out-of-icloud). No sample was lost. |
| M4.2 Ubuntu CI | [Run 53307569264](https://github.com/hariharan-c1/signals-to-semantics-ros2/actions/runs/53307569264) passed on Ubuntu 24.04 on 2027-01-02 for `a353fd3`: eight packages built, 610 test records, zero errors or failures, 5 earlier tooling skips. |
| Approved M4.3 scope | On 2027-01-02 the product owner approved the complete [M4.3 lesson](engineering-notes/M4_3_LESSON.md): `sts_visualization_cpp` with `odometry_tf` and `scene_markers`, and a view command in `sts_bringup`. Local work only. Committing and pushing need a separate approval. |
| M4.3 local evidence | [Results](engineering-notes/M4_3_ACCEPTANCE.md), macOS arm64, 2027-01-02. One command shows a live scene, one recording or two side by side. In all scenes the transform and both cars match the reference in every sample. 681 test records in nine packages, zero failures or errors, five earlier tooling skips. Ten deliberate faults caught. This was the first complete test run in the new repository folder. The product owner judged and accepted the picture after two improvements. |
| M4.3 Ubuntu CI | [Run 53316797989](https://github.com/hariharan-c1/signals-to-semantics-ros2/actions/runs/53316797989) **failed** on Ubuntu 24.04 on 2027-01-02 for `5f1ce99`: 681 test records, one failed test. The live view drew 228 of 241 samples; the M2 nodes and the recording had all. Most likely the scene started before the view was connected. [Correction](engineering-notes/M4_3_ACCEPTANCE.md#the-first-ubuntu-run): `view:=true` lets the scene wait for the view. Tested on macOS, 682 test records in total. Its Ubuntu run is pending. |
| Next decision | After a green Ubuntu run the product owner decides about the pull request for M4 into `main` and version `v0.4.0`. |
| Publication | Product owner approved publishing through M2.3D on `feat/streaming-vehicle-core`. Implementation commit `1880956` and documentation-only CI record `a54b7e4` pushed to GitHub. Implementation verified by local acceptance and Ubuntu CI. On 2026-12-25 the product owner approved publishing M2.3E (`fe2dff8`) and the V3 document alignment. Both are pushed and Ubuntu CI passed. On the same day the product owner approved publishing M2.4A with the detector test fix (`c11fbb9`, `e2303bd`) and the extended Ubuntu checks (`a679712`). On 2026-12-27 the product owner approved publishing M2.4B (`f0c3f96`). On 2026-12-28 the product owner approved publishing M2.4C (`bac64a8`), confirmed v0.2 and approved opening the pull request into `main`, which is now merged. On 2027-01-01 the product owner approved committing the reviewed M3 files and pushing them to `feat/synthetic-cut-in` for the Ubuntu checks. The same day the product owner approved recording the Ubuntu result and opening the pull request into `main`, which is now merged. On 2027-01-01 the product owner approved publishing M4.1 on `feat/launch-replay-visualization` for the Ubuntu checks, without a pull request. On 2027-01-02 the product owner approved publishing M4.2 and M4.3 in the same way. |

## Implemented

### M0.1 — Repository Foundation

Documentation, governance, architecture derivatives, ADRs, task specifications,
license, and ignore policy are established. This milestone intentionally contains
no production source code, ROS packages, Docker files, checkpoints, or datasets.

Acceptance criteria are defined in
[`tasks/M0_REPO_FOUNDATION.md`](tasks/M0_REPO_FOUNDATION.md).

### v0.1 — ROS 2 Foundation — Implemented

Implemented and accepted: ROS 2 Jazzy environment, colcon workspace, the approved
`EgoState v1` custom interface in `sts_interfaces`, C++ publisher in
`sts_contract_publisher_cpp`, Python subscriber in `sts_contract_subscriber_py`,
basic package tests, and an automated installed-process cross-language integration
test. Local macOS build/runtime verification and GitHub Actions Ubuntu 24.04 CI
passed. Linux CI reported **3 packages finished** and **23 tests, 0 errors,
0 failures, 1 skipped** (the documented cppcheck tooling skip).

The execution contract is
[`tasks/M1_ROS_FOUNDATION.md`](tasks/M1_ROS_FOUNDATION.md).

### v0.2 — Streaming Vehicle Core — Implemented

M2.0/M2.1 established the Odometry-to-EgoState specification, and M2.2A approved
the package/API design. M2.2B `sts_ego_state_cpp` is implemented locally with
`EgoKinematicsEstimator` and `EgoStateNode`; selected-package build and estimator
unit tests have passed. M2.2D node-level ROS boundary/integration tests of the
installed node passed on macOS and GitHub Actions Ubuntu 24.04 CI (24 integration
cases; CI summary 110 tests, 0 errors, 0 failures, 5 skipped). M2.3B
`sts_event_detector_cpp` is implemented and verified locally under
[ADR-010](adr/ADR-010-braking-candidates.md). Independent review is complete.
M2.3C ROS adapter and BrakeEvent v1 are implemented, verified locally and
independently reviewed. M2.3D broader ROS verification passed on macOS and
Ubuntu 24.04 CI. Reference load gates passed locally on macOS and
independent review is complete. M2.3E standstill tolerance
has passed independent review, local checks and Ubuntu 24.04 CI.
The [M2.4A rolling-history core](engineering-notes/M2_4A_LESSON.md) is implemented and
verified on macOS and Ubuntu 24.04 CI. Its [message and node](engineering-notes/M2_4B_LESSON.md) (M2.4B) are
implemented and verified there too. [M2.4C](engineering-notes/M2_4C_ACCEPTANCE.md)
is verified on macOS and Ubuntu 24.04 CI and independently reviewed. The
product owner accepted v0.2 on 2026-12-28.

The execution contract is
[`tasks/M2_STREAMING_VEHICLE_CORE.md`](tasks/M2_STREAMING_VEHICLE_CORE.md), with the
[M2 engineering note](engineering-notes/M2_STREAMING_VEHICLE_CORE.md).

### v0.3 — Synthetic Environment (M3) — Implemented

Verified on macOS and Ubuntu 24.04 CI, reviewed, and accepted by the product owner on
2027-01-01. See the [lesson](engineering-notes/M3_LESSON.md) and the
[results](engineering-notes/M3_ACCEPTANCE.md). **One target stays open:** zero odometry loss
at 20 Hz is not met. The owner accepted this temporarily, and M4 starts with it.

## In Progress

### M4 — Launch, recording, replay, TF2 and RViz2

The [lesson](engineering-notes/M4_LESSON.md) divides M4 into three steps. M4.1 is
[verified](engineering-notes/M4_1_ACCEPTANCE.md) on macOS and Ubuntu 24.04 CI and accepted. M4.2 is
[verified](engineering-notes/M4_2_ACCEPTANCE.md) there too and accepted. M4.3 is built and
[tested locally](engineering-notes/M4_3_ACCEPTANCE.md) on macOS.

## Planned

The [V3 roadmap](../ROADMAP.md) uses milestone identifiers for future work.

| Milestone | Outcome |
| --- | --- |
| M5 | Physical risk and actor relevance ranking |
| M6 | Deterministic evidence and asynchronous cloud reasoning |
| M7 | Storage and retrieval |
| M8 | Integrated online MVP acceptance |
| M9 | Lightweight ML evaluation and comparison with thesis methods |
| M10 | Gazebo |
| M11 | CARLA, perception and tracking on Linux/NVIDIA |
| M12 | Advanced AI, integrated evaluation and portfolio release |

## Milestone governance

- A milestone is **Implemented** only when its acceptance criteria are satisfied and
  evidence is present in the repository or its approved CI results.
- Work under active construction is **In Progress**.
- Later releases remain **Planned** even when their design is documented.
- Scope changes require review against the authoritative architecture and relevant
  ADRs.
