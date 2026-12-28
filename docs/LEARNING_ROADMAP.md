# Learning Roadmap

**Status:** M1 foundation learning complete; M2 streaming lessons delivered;
later milestone learning remains Planned.

The project is intended to demonstrate understanding as well as produce software.
Implementation is not complete until the product owner understands the important
design and engineering decisions.

## v0.1 — ROS 2 foundations

**Learning status:** Complete through M1.4 and M1 closure, including installed-process
integration testing, macOS workarounds, locked Ubuntu CI, and accepted results.

Completed-work reference through M1 closure:
[M1 ROS 2 Foundation engineering note](engineering-notes/M1_ROS2_FOUNDATION.md).

- ROS 2 Jazzy concepts and environment structure.
- colcon workspaces and package boundaries.
- standard versus custom ROS interfaces.
- interface generation in `sts_interfaces`.
- `rclcpp` and `rclpy` node fundamentals.
- cross-language serialization and topic communication.
- introductory QoS compatibility.
- unit/integration testing and CI foundations.

## M2 through M8 — Online scenario intelligence

The M2 lessons are complete through M2.4C. M3 is next. See the
[M2 engineering note](engineering-notes/M2_STREAMING_VEHICLE_CORE.md) and
[M2.3B hands-on lesson](engineering-notes/M2_3B_LESSON.md), followed by the
[M2.3C ROS integration lesson](engineering-notes/M2_3C_LESSON.md),
[M2.3D verification lesson](engineering-notes/M2_3D_LESSON.md) and
[M2.3E standstill note](engineering-notes/M2_3E_STANDSTILL_TOLERANCE.md).
The latest lessons are [M2.4A rolling history](engineering-notes/M2_4A_LESSON.md), with its
results in section 5, and [M2.4B window message and node](engineering-notes/M2_4B_LESSON.md), with
results in section 10. The newest is
[M2.4C order, loss and delay](engineering-notes/M2_4C_LESSON.md), with its
[results](engineering-notes/M2_4C_ACCEPTANCE.md).

| Lesson | What you should be able to explain or demonstrate |
| --- | --- |
| M2.3 | Trace a braking candidate through a state machine. Distinguish source time, filter delay and confirmation time. |
| M2.4 | Retain pre-event samples with bounded memory and freeze a window only when required observations arrive. |
| M3 | Publish deterministic synthetic streams and keep expected labels separate from observable inputs. |
| M4 | Launch the graph, inspect transforms in RViz2 and compare rosbag2 replays under different timing. |
| M5 | Align actor states, calculate closing speed, handle inapplicable TTC and justify actor ordering. |
| M6 | Construct evidence, validate AI claims and show the physical path working during a cloud timeout. |
| M7 | Follow one event ID from capture to storage, enrichment and retrieval. |
| M8 | Run the demo, explain each node boundary and report measured latency and failure behavior. |

## M9 through M12 — Planned extensions

Practice evaluating learned models against the physical baseline, integrating
Gazebo, and comparing CARLA ground truth with perception. Study projection,
tracking, domain shift, diagnostics and deployment through those experiments.

## Recurring engineering method

In the lessons chat, review the goal, concepts, alternatives, contract, pseudocode
and expected results. One confirmation starts the scoped local implementation,
build, tests and fixes. Review the evidence here before the next lesson.
Milestone publication requires separate approval. See the
[current handoff](MILESTONES.md#current-handoff).

Learning artifacts should clarify why a design is correct, which assumptions it
makes, how it is tested, and how it differs between offline-parity and online use.
