# M6 — Acoustic memory and application reasoning

Status: owner-approved architecture; M6.1 software PASS, M6.2 local implementation; real spatial graph acceptance pending.
Baseline: main @ 752c0de; ROS 2 Humble, existing M0–M5 contracts. Branch: feat/m6-acoustic-memory.
See [M6 roadmap](M6_ROADMAP.md) and [ADR](M6_ADR.md). Interface names below are proposed until implemented; do not claim field readiness.

## Goal and boundaries

Record what was heard, when, from which source incarnation, and where the robot observed it; query history, aggregate by place, detect changes, and offer revisits and planning facts. M6 is optional and must work with mono/M2, without M4 metric localization, Nav2, PlanSys2 or the separate acoustic simulator. Keep libaudition and existing M0–M5 runtime behavior intact. No new DSP, direct motion commands, occupancy inference, or audio-only Nav2 costs.

```mermaid
flowchart LR
    E["M2 canonical event stream"] --> I["Memory ingestion"]
    S["Canonical sources / scene"] --> I
    T["Exact-time TF2 / optional verified metric provider"] --> I
    I --> W["Bounded writer + SQLite WAL"]
    W --> Q["Query service / CLI"]
    W --> P["Place summaries / patterns"]
    P --> C["Change detection"]
    C --> R["Revisit advisory"]
    P --> G["Explicit fact policy"]
    G --> B["Optional PlanSys2 adapter"]
    G -. optional .-> F["Fleet event export"]
```

## Packages and runtime

- audition_memory: rclpy node, pure Python domain/store/query modules, SQLite (stdlib), launch/config; no dependency on audio models or motion planner. One writer thread owns its SQLite connection; bounded ingress queue; transactional batches, explicit overload counters; read-only snapshot transactions through separate connections or serialized requests. No database I/O in subscription callbacks. Start/stop cleanly, no silent success on write failure. Read queries bounded/paginated; no arbitrary SQL from ROS clients.
- audition_msgs: additive typed contracts only when needed. Preserve old event/sources/scene topics and consumers. Proposed memory topics/services relative to audition namespace, e.g. memory/events, memory/query_events, memory/status, memory/place_summary, memory/revisit_proposals. Implement only those needed by each increment.
- audition_bringup: opt-in launch, independent config path, explicit DB file, robot_id, map_id/revision and mode; no automatic enable in M1–M5 profiles.
- Optional audition_plansys2 adapter: separate integration/build, no required PlanSys2 dependency for standard Humble CI/build. ProblemExpertClient or equivalent supported API after checking Humble; allow-listed fact mapping only, ownership and expiry/retraction. No new task or motion generated directly by memory.
- OpenRMF export is a late optional adapter; do not couple to core storage or install a fleet stack for base CI.

## Admission and identity

Existing canonical sources carry scene_session_id and sequence_number; AcousticEvent and AcousticScene currently do NOT carry that session ID. Do not infer session solely from the latest source snapshot or source_generation (separate DDS ordering and restart races). Preferred minimal additive interface: canonical session-tagged event envelope at acoustic_scene publication boundary with event payload, scene session, stream order and robot/namespace context; cover all normal/cancellation paths, including old-session cancellation before scene restart. Keep legacy publications unchanged. Review exact schema/sequence semantics at M6.1. If legacy ingestion is supported, persist ambiguous events as unassociated and exclude from spatial joins and planning facts. Never fabricate session membership.

Event identity includes robot_id, scene_session_id, event_id and source incarnation (source_id, source_generation); namespace/instance disambiguation as needed. Source identity is not speaker or physical object identity. Maintain idempotent transitions and independent ordered stream cursor; duplicate/reordered input must not resurrect a terminal event or overwrite newer evidence. If STARTED is missed, allow explicitly incomplete history, not a fabricated start. Record ENDED/CANCELLED with reasons; a crash/restart cannot silently turn open events into completed events. Process/replay/time-reset epochs must be distinct; replay must not silently populate live facts or mix with real observations.

Preserve original observation start/end, header stamp, ingestion timestamp and clock domain/epoch. ROS/sim/monotonic/wall time are not interchangeable. Validate bounds, strings, finite numbers, score_kind and taxonomy/model IDs; uncalibrated scores are not probabilities. Reject malformed records without altering valid history. Report accepted/rejected/unassociated/duplicate/dropped/write errors.

## Data model

Proposed logical tables (exact SQL migration at M6.1):
- sessions: robot/instance, scene session, time domain/epoch, first/last timestamps.
- events: event and source incarnation key, taxonomy, class, model, score kind/value, observed interval, state, termination, provenance.
- observations: event reference, observation stamp, observer pose/frame and bearing with optional uncertainty, nullable spatial fields, map identity/revision, link status.
- localization_evidence: observation/source reference, independent provider identity, method, timestamp, covariance, frame, validation tier (diagnostic vs trusted metric).
- places: operator-provided zone polygons, stable IDs scoped by map revision.
- patterns: derived bounded time buckets, baseline/version and sample count; rebuildable from history where retained.

SQLite schema version and migrations, foreign keys, parameterized SQL, unique constraints, indexes for time/class/source/place. Persist metadata only; no audio or transcript text by default, no speaker biometric data. Retention configured by max age/rows and storage quota, bounded housekeeping, WAL checkpointing; expose physical size and failure state. A quota breach must stop or prune safely, not discard silently. History and derived data deletion respect retention. Crash recovery and DB reopen must preserve committed events.

## Spatial semantics

Observer pose (map -> base_link) at observation time, microphone bearing/origin in its actual frame, and source position are separate nullable quantities. Use exact-time TF2, bounded wait/retry for delayed transforms; never substitute current or latest TF for unavailable historical pose. Without valid pose, store the event without spatial attribution. Missing covariance/range is unknown, not zero. For durable global coordinates require explicit map_id and revision/epoch; do not merge different revisions without an explicitly authorized transform/migration. Map change or ROS time rollback invalidates live caches and derived current facts, but retains historical records partitioned by context.

M4 bearing intersections, AV pairs and radar candidates remain diagnostic; may be stored with provenance, never silently promote to metric positions or entities. Metric enrichment is optional and disabled without an explicitly configured independently verified provider and an unambiguous source/session/time association, finite covariance and correct frame. Existing LocalizedSource messages do not contain full session identity; ambiguous joins remain unassociated. M5 trusted-metric path is not assumed to be a verified producer. No historical observation is forwarded to Nav2 costmap.

Places come from configured polygons/zone IDs, not inferred room segmentation. Distinguish "heard in room" (observer pose) from "source localized in room" (verified source position). Unknown/outside/overlapping zones explicitly ambiguous; no forced nearest-room assignment.

## Reasoning and consumers

Initial patterns: counts/durations of distinct events per class/place/time bucket with observation exposure where available, minimum sample count, configurable baseline window; absence of observations is not absence of sound. No comparison across incompatible taxonomy/model versions or map revisions by default. Changes are advisory hypotheses with evidence IDs, baseline/current counts, threshold and uncertainty; no claim of machine fault or danger. No ML training before deterministic baseline demonstrates usefulness.

RevisitAdvisor emits bounded, expiring proposals to revisit an observation location or separately verified source location. Include reason, evidence references, frame/map revision, timestamp, expiry, pose kind. Use explicit acceptance by caller; no cmd_vel, NavigateToPose goal or occupancy marking. Current map, reachability and safety belong to external navigation.

PlanSys2 adapter uses configured predicates such as heard_sound_at and acoustic_change_observed with stable application-supplied symbols and TTL. Add/retract only bridge-owned facts; never assert dog/person/obstacle existence from a sound label or infer permission to move. Default read-only/no writes until explicitly enabled; validate domain predicate arity and symbols, handle service failures/reconciliation after restart. Historic facts do not imply current presence. No PDDL domain rewrite unless needed in a small example.

## Quality and release

Functional vertical slices first; test real invariants, not internal implementation details. Use temp on-disk SQLite, deterministic time inputs and one bounded ROS graph smoke per meaningful integration boundary. Existing Humble and native-backend CI must remain green; add M6 checks to existing CI without disabling earlier checks. Report software PASS separately from calibration/HIL/field accuracy (NOT RUN / DEFERRED). See detailed roadmap.
