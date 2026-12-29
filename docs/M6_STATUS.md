# M6 development status

2026-11-27: Owner approved architecture and functional-first implementation approach.
Branch feat/m6-acoustic-memory based on main 752c0de (M4+M5 merged).
Architecture, ADR and implementation roadmap prepared. No M6 runtime code yet.

Current: M6.1 TODO. Next: inspect canonical event publication and implement session-scoped event ingestion with persistent store and real query path, followed by targeted CI.
M6.2–M6.6 TODO. Hardware / field acceptance NOT RUN.

For each substantive increment append: date, delivered functionality, commit SHA, CI link/status, remaining blocker and next action. Keep this log short. Do not mark queued CI as PASS.

2026-11-27: Added canonical_events envelope and publication at all three event paths, including old-session cancellation. SQLite consumer and graph test remain pending. CI not yet verified for this change.

2026-12-29: M6.1 vertical slice implemented locally: explicit context-scoped
SQLite WAL metadata store, one bounded writer queue, durable session cursor
and event lifecycle, incomplete history marking, query and status services,
opt-in launch, age/row/session limits and physical file budget checks.
Eight standalone SQLite tests pass, including real lock contention/drop
and write-error accounting, reopen, retention cursor and context isolation.
Added Humble CI actual canonical C++ scene -> DDS -> memory query/restart
smoke; not run locally (no ROS installed). CI must pass before M6.1 Software
PASS. No physical calibration/HIL, localization, speech retention or planning
facts. See M6_MEMORY_USAGE.md. Next gate: actual Humble graph and CI.

Humble CI run 52473037584 (commit bd3ed4e): all prior graph smoke tests
passed, and the new M6 smoke exposed a startup AttributeError: the memory
partition attribute shadowed the read-only rclpy.Node.context property.
Use a distinct _memory_context attribute; leave the ROS lifecycle context
untouched. Existing real-graph smoke remains the regression gate; the
re-run is pending.
