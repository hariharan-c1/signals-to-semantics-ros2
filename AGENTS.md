# Agent Instructions

These instructions apply to the entire repository.

## Required reading before implementation

Before writing or changing production code, every coding agent must:

1. Read [`docs/DESIGN_SESSION_0_V2.md`](docs/DESIGN_SESSION_0_V2.md) completely.
   Then read the approved [V3 amendment](docs/DESIGN_SESSION_1_V3.md) completely.
   V3 governs its explicit changes. V2 governs the remaining architecture.
2. Read the ADRs relevant to the requested change under [`docs/adr/`](docs/adr/).
3. Read the applicable interface contracts, especially
   [`docs/ROS_INTERFACE_SPEC.md`](docs/ROS_INTERFACE_SPEC.md),
   [`docs/TF_TREE.md`](docs/TF_TREE.md), and [`docs/QOS.md`](docs/QOS.md).
4. Read the active task specification under [`docs/tasks/`](docs/tasks/).
5. Check the current milestone and status in [`docs/MILESTONES.md`](docs/MILESTONES.md).

If these sources disagree, stop implementation and surface the conflict for review.
The authoritative architecture wins until an explicit, reviewed decision changes it.

## Lessons and local implementation

- Both chats read the [current handoff](docs/MILESTONES.md#current-handoff)
  and check the working tree before work. The user's latest instructions govern.
- Use one lesson, one implementation approval and one consolidated review per
  submilestone (for example M2.3B). **ROS 2 · Lessons and approvals** explains
  the goal, contract, alternatives and checks. After user confirmation here,
  record the exact scope and pass it to **ROS 2 · Local implementation**.
  Monitor that chat and independently review the diff and evidence.
- The implementation chat owns the assigned files during execution. Build,
  test, diagnose, run follow-up experiments and fix within the approved scope
  autonomously. Keep intermediate findings in the work record. Update the
  handoff on start, a genuine blocker or completion. Pause for a decision
  only on a scope or contract conflict or a blocker requiring user input.
  Never infer approval from a status entry.
- Report the implementation, problems, mitigations and reasoning, measured
  results, remaining limits and downstream consequences together. Explain the
  next submilestone before requesting its approval.
- Local approval covers only the confirmed submilestone. Commit and push only the
  reviewed milestone files to the agreed branch after explicit user approval
  to publish that milestone. Keep unrelated local work out of the commit.

## Architecture and interface control

- Never silently change an architectural decision for implementation convenience.
- Never silently change a message schema, topic, frame, QoS contract, actor-mode
  contract, or online/offline semantic.
- Propose architecture changes through review and an ADR before implementation.
- Prefer standard ROS interfaces when an established message fits.
- Keep CARLA-specific representations inside adapters.
- Preserve the shared downstream `ActorStateArray` interface for both ground-truth
  and perception modes.
- Keep LLM processing asynchronous and outside the physical or safety-critical path.
- Do not rewrite existing ML models in C++ merely as a technology demonstration.

## Scope and truthfulness

The project is in **Active Development** and the current milestone is
**v0.2 Streaming Vehicle Core — Implemented**; v0.1 ROS 2 Foundation is also
**Implemented** and later milestones are **Planned**. Distinguish **Implemented**,
**In Progress**, and **Planned** in code comments, documentation, tests, and reports.
Never claim planned functionality is operational without implementation and
verification evidence.

Implement only the approved task scope. Do not add speculative packages,
dependencies, Dockerization, datasets, checkpoints, or placeholder production
components. Preserve unrelated user changes and do not commit unless explicitly
asked.

## Engineering expectations

- Specify contracts before implementation.
- Make frame ownership, units, timestamps, validity, and failure semantics explicit.
- Test outputs and tolerances rather than only checking that a node starts.
- Measure performance claims; do not guess them.
- Keep local development compatible with the Apple M1 Pro constraint, reserving
  CARLA/GPU work for the planned Linux/NVIDIA phase.
- Do not commit credentials, local configuration overrides, raw datasets, rosbag
  recordings, database volumes, or large/private model artifacts.
