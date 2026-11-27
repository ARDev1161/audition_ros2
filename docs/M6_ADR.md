# M6 ADR — persistent acoustic memory

Status: ACCEPTED by owner, 2026-11-27. Implementation pending.
Context: M2 provides canonical events and source state; M4 provides diagnostic association/geometry, not validated physical localization; M5 is an optional consumer of independently verified metric data.

| Decision | Rationale / consequence |
| --- | --- |
| Separate audition_memory package | No changes to real-time audio path, independent mono operation; opt-in launch. |
| Python rclpy + stdlib sqlite3, WAL | Simple embedded persistence, portable CI, no DB daemon. Keep bounded writer off callbacks; optimize only after measuring. |
| Session-scoped identities; additive canonical event envelope | Existing events lack scene session. Prevent cross-session attribution; preserve legacy ROS APIs. |
| Store observation and localization separately | Missing TF or range does not prevent semantic history; diagnostic M4 results cannot become verified coordinates. |
| Explicit map identity/revision and clock epochs | Avoid mixing incompatible maps, simulated replays and real observations. |
| Explicit configured place polygons | Predictable room summaries; no automatic acoustic room segmentation in M6. |
| Deterministic baseline and change analysis first | Explainable, testable, no unproven ML dependency. |
| Metadata only by default, bounded retention | No persistent speech text/raw audio by default; operator controls storage and privacy. |
| Advisory revisit, separate optional PlanSys2/OpenRMF adapters | No direct actuation or unverified PDDL entity assertions; core works without planners. |
| Feature-first, targeted regression tests and ROS graph CI | Deliver useful vertical slices; no test-only submilestones or synthetic field claims. |

Rejected for initial M6: external DB service, rewriting libaudition, generic knowledge graph/LLM reasoning, automatic promotion of M4 diagnostics, direct Nav2 commands, unbounded logging, mandatory PlanSys2/fleet dependencies.

Interfaces, concrete defaults and schema migrations are reviewed during the first implementation increment. Changes affecting safety/provenance, architectural boundaries or milestone scope require an explicit ADR update and owner review; ordinary implementation details do not require repeated approval.
