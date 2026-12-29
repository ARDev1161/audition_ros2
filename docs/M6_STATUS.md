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

2026-12-29: M6.4 actual PR Humble 52512184165 (commit
b3a4b18d6b4cbba4517f3d8e0841847cbef03dc6, job 162460433114)
passed 683 tests (zero errors/failures/skips) and explicitly reported
M6.4 retained evidence, observer/source distinction, one-shot
acknowledgement, expiry, map/epoch fence and restart PASS. Native
ODAS/YAMNet/speech 52512184019/52512184095/52512184027 all green.
However the independent same-commit push Humble 52512175927
(job 162460403780) intermittently failed an existing M3 LookAtSound
cadence smoke with "window bridged", after 683 unit tests passed.
No M6.4 failure in the PR run.

The documented cadence is based on accepted ingress arrival, not the
sender's sleep or artificial observation timestamps. A deterministic
policy regression confirms that a sender schedule spanning 1.30 s can
legitimately form an arrival window of 0.85 s when the first callback
is delayed, whereas actual measured arrivals spanning 1.20 s reset the
run. The failing CI did not record callback arrival times; this is a
reproduced plausible fixture failure mechanism, not a proven production
violation. Synchronize the negative gap/window graph probes to
goal-specific confirmation feedback, verify the second count and then
the reset, with unique source filters per case. Preserve all numerical
thresholds, negative result assertions and the arrival-clock contract;
no production behavior change. All 31 LookAtSound policy tests pass
locally with ROS message stand-ins; real graph recheck pending.

2026-12-29: M6.4 full software gate PASS at
e49aeb0a056bd24b68ae9672a26b95593cab7405. Actual PR Humble
52513762738 (job 162465693045) and independent push 52513754483
(job 162465664990) both logged 684 tests, zero errors/failures/skips,
and PASS strict ROS replay/bounded confirmation/generation reset,
TrackSound, M6.2, M6.3 and M6.4. Native ODAS/YAMNet/speech runs
52513762736/52513762717/52513762730 all green. The synchronized
LookAtSound fixture changes preserve production thresholds.

M6.5 optional adapter implemented, local policy/SQLite contract PASS
(15 tests; 28 memory regression tests), actual Humble PlanSys2 CI
pending. Separate ignored-by-default package with explicit typed apply
service and diagnostic status, historical observer-only fact,
typed domain and instance checks, bounded durable intent/leases,
explicit ownership convention, dual-clock expiry, timeout tombstones,
restart retraction and preexisting-fact preservation. No direct
goal/actuation or inferred current source. See M6_PLANSYS2.md.
The actual graph fixture uses the official pinned PlanSys2 4.0.0
Humble packages plus real memory TF/DDS; no hardware claim.

2026-12-29: optional CI 52518436436 (job 162481458745) installed
exact PlanSys2 packages, confirmed base excludes adapter, built both
packages and reported 48 tests, zero errors/failures/skips. Real DDS
startup failed because the adapter's `_clients` attribute shadowed
rclpy.Node's internal client list; actual traceback from create_client
confirmed this. Rename the adapter callback-group field only; the
existing untouched graph test remains the acceptance regression.

2026-12-29: M6.5 and core M6 SOFTWARE PASS at
8e6608dca3db572f66f4960184aee699d3ee7135. Optional actual Humble
CI 52519196712 (job 162484036823) installed exact PlanSys2 4.0.0
packages, confirmed base discovery excludes optional package, built
three selected packages, reported 48 tests (0 errors/failures/skips),
and actual memory DDS + PlanSys2 graph PASS: read-only, explicit
one-shot, exact scope, observer not source, typed predicate, dual-clock
expiry, owned restart retraction, preexisting/unrelated facts preserved.
PR and push Humble 52519196668/52519187035 both logged 684 tests
(0 errors/failures/skips) and all existing M6/TrackSound/LookAtSound
live DDS regressions PASS. Native ODAS/YAMNet/speech
52519196638/52519196775/52519196625 all green. Core M6 awaits owner
review in draft PR #4. M6.6 optional remains unstarted; no main merge,
physical HIL or field calibration acceptance.
