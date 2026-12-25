# ADR-008: Deliver the Online MVP with Physics-First Intelligence

- **Status:** Accepted by the product owner
- **Decision scope:** Initial online intelligence pipeline and delivery order
- **Implementation status:** Planned beyond the verified ego-state node and braking detector
- **Authority:** [Architecture V3](../DESIGN_SESSION_1_V3.md)

## Context

The project prioritizes learning ROS 2 and demonstrating a working online
scenario-intelligence pipeline on the Apple M1 Pro. V2 made thesis S2/S3 model
inference part of the initial integration path. This adds model and feature
adaptation work before the core ROS integration and evidence flow can be validated.

## Decision

- Build the initial online pipeline around causal event detection, rolling
  history, actor-relative physical risk, and deterministic actor relevance ranking.
- After a scenario window is frozen, use the physical ranking and its provenance
  for S4 deterministic evidence, then S5 constrained asynchronous cloud reasoning,
  S6 storage, and S7 retrieval.
- Treat learned S1 event verification and thesis S2 actor representation / S3
  GATv2 ranking as optional later ML and thesis-comparison work (M9).
- Preserve [ADR-004](ADR-004-online-vs-offline.md) and
  [ADR-005](ADR-005-async-llm.md). Online decisions use only information available
  at decision time, and semantic enrichment is independent of the physical path.

## Consequences

- A physics-first end-to-end baseline is required for M8 acceptance. Its ranking
  expresses actor relevance, with uncertainty and evidence provenance retained.
  Any attribution of causal responsibility requires supporting evidence.
- Deterministic evidence must be usable independently of S5. Unsupported semantic
  claims require abstention, and failed or unavailable reasoning must be visible.
- The baseline supports later measured comparisons with learned verification and
  ranking, with explicit online and offline-parity information horizons.
- This amendment changes the initial integration order in V2 sections 3, 14, 15,
  and 26. The long-term research stages and existing language boundary are retained.
- Exact interfaces, ranking formulas, detector thresholds, model/provider choices,
  cloud access and spending, and stage-specific test tolerances require separate
  approval before implementation.
