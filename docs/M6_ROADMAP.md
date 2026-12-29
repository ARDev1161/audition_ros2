# M6 detailed implementation roadmap

Approved architecture: [M6_ARCHITECTURE.md](M6_ARCHITECTURE.md); [M6_ADR.md](M6_ADR.md).
Branch: feat/m6-acoustic-memory; initial baseline 752c0de. Status: M6.1–M6.5 SOFTWARE PASS; core M6 ready for owner review.
Goal: usable persistent acoustic memory, spatial summaries and advisory reasoning. M6 does not reopen M0–M5 or require the acoustic simulator. Work in order; optional adapters do not block the core.

| ID | Priority | Functional increment and exit criteria | Status |
| --- | --- | --- | --- |
| M6.1 | P0 | Canonical session-tagged event stream (additive), audition_memory package, SQLite store with migrations and bounded writer, ingestion, lifecycle/dedup, typed paginated search and status, opt-in launch. Demonstrate events written, reopened and queried across process restart; duplicate/reorder/restart handling and bounded queues. | SOFTWARE PASS (Humble CI 52481494995) |
| M6.2 | P0 | Exact-time TF2 observer pose, optional bearing and verified metric enrichment with provenance; map ID/revision partitioning; configurable zone polygons, spatial query and room summaries. Demonstrate same event with/without pose, different map revisions, heard-in vs source-in; diagnostics cannot become verified positions. | SOFTWARE PASS (Humble CI 52491360462) |
| M6.3 | P1 | Distinct-event counts/durations, exposure-aware baseline when available, configurable comparison windows, minimum evidence and change advisory with evidence IDs. Demonstrate recurrent event and meaningful change on deterministic history; insufficient/incompatible data stays unknown. | SOFTWARE PASS (Humble CI 52510545018) |
| M6.4 | P1 | Expiring revisit advisory with evidence/location kind, bounded ranking and dedup; operator query/acceptance boundary. Demonstrate querying a proposal from recorded history; no direct motion; old map/expired candidates rejected. | SOFTWARE PASS (Humble CI 52513762738, 52513754483) |
| M6.5 | P1 | Separate optional PlanSys2 adapter, allow-listed domain facts, expiry/retraction and reconciliation, sample domain/config and runnable example. Check domain signatures and actual supported Humble interface; core builds without PlanSys2. Demonstrate add/retract in optional integration CI or clearly report unavailable dependency. | SOFTWARE PASS (optional Humble CI 52519196712) |
| M6.6 | P2 optional | Export and limited OpenRMF adapter if usable and justified; bounded history export with metadata-only defaults. Separate from core; no requirement for initial M6 acceptance. | TODO |

## First vertical slice (M6.1)

1. Review existing canonical event publishing, implement session-tagged envelope with monotonic publication order and correct old-session cancellation. Do not break legacy consumers. Define minimal typed query/status interfaces and install targets.
2. Implement SQLite migrations, event persistence/state machine, idempotent writes and bounded query. Build runnable memory node and launch with explicit DB configuration. Use transaction semantics and observable failures.
3. Wire real canonical ROS topic -> store -> query service; demonstrate reopen and history lookup, not only mocked functions. Add retention/quota and bounded writer/status in the same increment. Update usage docs.
4. Run focused unit tests and one ROS graph smoke; verify existing CI and new checks. Record exact commit/run and actual result. Fix regressions before calling increment software PASS.

## CI strategy

Use existing Humble workflow and relevant native workflows. Add a small deterministic Python test suite for store/state/retention, temp SQLite on disk, clock/map handling and semantic rules as each functional increment appears. Use real DDS/service/TF graph smoke for integration, deterministic published stamps, explicit readiness, bounded timeouts. Cover session/ID collisions, replay/out-of-order, crash/reopen, malformed input, missing TF, map change, quota/write failures and fact retraction when relevant. Do not create tests for every getter, multiple redundant variants of one contract, large benchmark matrices, artificial retries or weakened assertions to green CI. If a CI issue is due to test fixture, prove the cause; preserve production contract. Do not remove old tests. Avoid adding heavy dependencies to base CI for optional integrations.

## Work/run policy

- Read AGENTS.md, ROADMAP.md, LIBAUDITION_INTEGRATION.md and M6 docs before changes. Inspect current branch SHA, progress and CI; avoid overlapping writes and force pushes.
- Implement one meaningful runnable vertical slice or fix a blocking regression per iteration; prioritize functional delivery. Keep commits cohesive. Only edit M0–M5 files for minimal additive integration or a demonstrated M6-blocking bug, explicitly explain why. No unrelated refactor, upstream libaudition work or M7 research.
- Work only on feat/m6-acoustic-memory; keep main untouched, no merge without owner approval. Maintain one draft PR when implementation starts, if supported. Verify remote SHA and CI trigger; check prior CI outcomes at each iteration. If CI not finished, report pending, don't label PASS.
- Update table statuses and compact progress log after meaningful work, with commits, CI links, delivered use cases and blockers. Don't generate documentation for every tiny edit. An increment is software PASS only when functionality is wired/runnable, relevant tests pass and full required CI is verified. Hardware/field acceptance NOT RUN/DEFERRED.
- Pause at core M6 completion for owner review; M6.6 optional only if explicitly approved. Stop and report if architectural change/credentials/physical data is necessary. Do not restart other automations or modify their branches.

## Acceptance boundary

No hardware or field-validation claim from CI. Validate real robot map alignment, acoustic observation precision and change detection with owner later. M6 cannot prove a person/obstacle/hazard exists from sound, or authorize movement. M1–M5 field tests can continue independently.
