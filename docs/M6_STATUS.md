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

2026-12-29: M6.1 SOFTWARE PASS at 8055e181f8f5d0f7eb53a582fdfc6ede5ba10de8.
PR Humble CI 52481494995 and push CI 52481488011 both green;
Humble job 162356915976 ran 654 tests, zero errors/failures/skips,
and the actual canonical C++ scene -> DDS -> SQLite -> query/restart
smoke printed PASS. All three native ODAS/YAMNet/Sherpa+Whisper
integration workflows passed. Hardware/field acceptance remains NOT RUN.

M6.2 local implementation: version-2 migration, exact observed-start
TF2 pose with bounded ordered pending queue and no latest fallback,
revision-scoped polygons and separate optional exact-identity evidence
contract for operator-configured independent bearing/metric providers.
History keeps immutable first valid evidence per kind, independent
heard-in/source-in search and place counts; covariance/two-sigma boundary
checks, clock rollback disables admission until explicit new epoch.
Eleven local SQLite/geometry tests passed including migration and
retention cascade; actual Humble TF/DDS spatial smoke added, pending CI.
No physical localized source provider or calibration/HIL verified.

2026-12-29: M6.2 SOFTWARE PASS at bc132d3647b5fdbf759074b93826d9f23d914573.
PR Humble CI 52491360462, push 52491354322 and native ODAS/YAMNet/speech
runs 52491360483/52491360432/52491360383 green. Humble job
162390071205: 658 tests, zero errors/failures/skips, exact-time
TF/DDS spatial smoke passed delayed/missing pose, distinct independent
source and bearing, room summaries, clock epoch fence, map partition
and restart. No physical calibration or HIL claim.

M6.3 implementation pending actual Humble CI: read-only typed pattern
query with bounded disjoint windows, exact context/class/taxonomy/model,
independent heard/source place filters, distinct counts and clipped
event-duration sums, caller-reported exposure (merged intervals) and
conditional rate-ratio advice with minimum counts and bounded evidence
IDs. Unknown exposure, incomplete/known lost history and insufficient
evidence do not generate a change advisory. No persistence schema
change, automatic source/motion/PDDL facts or statistical confidence
claim. 19/19 standalone memory tests, including eight new pattern
tests; 263/263 independent M4 regression tests. Actual DDS/query smoke wired in Humble workflow, not locally
run because ROS is unavailable. See M6_MEMORY_USAGE.md.


2026-12-29: M6.3 pattern query verified in same-commit push Humble CI
52501263482 (9cb62142211fcfb49d9470880108f04c1f7e80a9, job 162423518595):
667 tests, zero errors/failures/skips, actual DDS M6.3 smoke PASS including
distinct events, clipped durations, exposure normalization and incompatible
contexts/models. Native ODAS/YAMNet/speech integrations also passed.
However PR Humble CI 52501270576, job 162423543155, failed on the prior
M3 TrackSound graph's stale replay assertion (unexpected SUCCEEDED).
This blocks the full PR gate, not the verified M6.3 functionality.

Deterministic reproduction in TrackSound callback logic: a recent pre-goal
observation delivered after goal admission advances the ingress sequence
and incorrectly succeeds within the freshness window. A same-stamp
observation also incorrectly succeeds. Fence the ROS observation timestamp
strictly after goal admission as well as the sequence; take a coherent
state/clock snapshot and fail closed on uninitialized or observed backwards
ROS time. Before the fix both replay tests failed (unexpected SUCCEEDED);
afterward all 11 policy tests passed locally with ROS message/action
container stand-ins and controlled clocks, plus 19 standalone memory
tests and 263 independent M4 tests. The real DDS smoke now includes a
recent pre-goal observation deliberately published after acceptance.
Actual generated ROS messages and DDS acceptance still require Humble CI;
do not mark the PR gate green until verified. No HIL.


2026-12-29: M6.3 and TrackSound regression gate SOFTWARE PASS at
2a1bfe409b0181f5197fedcc82dd35389acefc52. Actual PR Humble CI
52510545018 (job 162454926108) and push 52510534303 passed. Humble
logged 672 tests, zero errors/failures/skips, TrackSound live DDS
source filter/replay/revocation/feedback/timeout/cancellation PASS,
M6.2 exact-time graph PASS and M6.3 pattern query PASS. Native
ODAS/YAMNet/speech 52510545047/52510545172/52510545042 all green.

M6.4 local implementation: opt-in typed revisit query and one-shot
acknowledgement, exactly scoped retained evidence IDs and completed
events, independent observer/source evidence with map/frame/provider
and age checks, deterministic rank/dedup using actual stored locations,
bounded ephemeral cache and dual-clock expiry, post-query clock and
retained-evidence revalidation. No command, PDDL fact, automatic goals,
authorization or inferred current source. Nine new real SQLite tests
passed (28 memory tests overall); 263 independent M4 regressions pass.
Extended actual Humble spatial graph with old-map/epoch/restart,
observer vs source, bearing rejection, one-shot and expiry checks;
actual M6.4 Humble CI pending. Hardware/field/HIL remain NOT RUN.
