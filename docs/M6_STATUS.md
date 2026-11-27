# M6 development status

2026-11-27: Owner approved architecture and functional-first implementation approach.
Branch feat/m6-acoustic-memory based on main 752c0de (M4+M5 merged).
Architecture, ADR and implementation roadmap prepared. No M6 runtime code yet.

Current: M6.1 TODO. Next: inspect canonical event publication and implement session-scoped event ingestion with persistent store and real query path, followed by targeted CI.
M6.2–M6.6 TODO. Hardware / field acceptance NOT RUN.

For each substantive increment append: date, delivered functionality, commit SHA, CI link/status, remaining blocker and next action. Keep this log short. Do not mark queued CI as PASS.

2026-11-27: Added canonical_events envelope and publication at all three event paths, including old-session cancellation. SQLite consumer and graph test remain pending. CI not yet verified for this change.
